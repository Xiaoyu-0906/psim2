// Staged footway, crossing and pedestrian-plan migration. Both topology
// replacement and in-place permission updates use the same acceptance rules.
#include "net_update.hpp"

#include <algorithm>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <tuple>
#include <unordered_map>
#include <unordered_set>

namespace ps::updates {
namespace {
void require(bool ok, const char* reason) {
    if (!ok) throw std::runtime_error(reason);
}
void require(bool ok, const char* reason, const std::string& id) {
    if (!ok) throw std::runtime_error(reason + id);
}

// Check an occupied footway independently from the motor movements at
// either end. A projection onto a new lane (even one with the same name)
// would move a walker without through-lane or crossing clearance.
int walkingLane(const RoadBinding& m, int id) {
    if (id < 0) return id;
    const int to = m.lane(id);
    const auto& a = m.old.lanes.at(id);
    const auto& b = m.net.lanes.at(to);
    require(a.id == b.id && m.edge(a.edge) == b.edge && a.crossing == b.crossing &&
            a.walkingArea == b.walkingArea && a.internal == b.internal && sameGeometry(a, b) &&
            a.allows(VC_PEDESTRIAN) == b.allows(VC_PEDESTRIAN), "changed occupied footway ", a.id);
    if (a.crossing) {
        // The striping model records and withdraws priority approaches
        // at the first inbound link. Changing this rule mid-crossing
        // would leave a stale reservation or omit an existing one.
        require(!a.incoming.empty() && !b.incoming.empty() &&
                (m.old.links.at(a.incoming.front().link).offState == LS_MAJOR) ==
                (m.net.links.at(b.incoming.front().link).offState == LS_MAJOR),
                "changed occupied crossing priority ", a.id);
    }
    return to;
}

// Vehicle request indices and TLS groups can move when a different turn
// is banned. An approach belongs to the actual directed pedestrian link.
int walkingLink(const RoadBinding& m, int id) {
    if (id < 0) return id;
    const auto& old = m.old.links.at(id);
    const int before = walkingLane(m, old.laneBefore);
    const int after = walkingLane(m, old.lane), via = walkingLane(m, old.via);
    int match = -1;
    for (int to : m.net.lanes.at(before).links) {
        const auto& link = m.net.links.at(to);
        if (link.lane != after || link.via != via || link.dir != old.dir) continue;
        require(match < 0, "ambiguous pedestrian approach");
        match = to;
    }
    require(match >= 0, "lost pedestrian approach");
    return match;
}

// A final walk may outlive its target road. The live road dictionary
// already checked endpoint identity for a reintroduced ID. Boarding
// stops and intermediate destinations remain mandatory.
void bindGoal(Prepared& plan, const RoadBinding& m, int pi, PStage& leg) {
    auto& retired = plan.traffic.missingWalkGoals;
    if (leg.destination < 0) {
        const auto missing = retired.find(pi);
        require(leg.waitingForPath() && missing != retired.end(), "missing walking goal");
        const auto found = m.net.edgeIdx.find(missing->second);
        if (found == m.net.edgeIdx.end()) return;
        leg.destination = found->second;
        retired.erase(missing);
        return;
    }
    const int old = leg.destination;
    leg.destination = m.edges.at(old);
    if (leg.destination < 0) {
        require(m.old.edges.at(old).isNormal(), "lost special walking endpoint");
        retired.emplace(pi, m.old.edges[old].id);
    }
}

struct WalkRequest {
    int person, stage;
    PedRouter::Trip trip;
    int result = -1;  // no search needed if a target is absent or separated
};

struct WalkPath {
    int request;
    std::vector<int> edges;
    bool forward = true;
};

// Publish in the original person and stage order after every search has
// finished. Each owner keeps its own progress, orientation and stop.
void installWalk(const Sim& live, Prepared& plan, const WalkRequest& request, const WalkPath& answer) {
    const int pi = request.person, si = request.stage;
    const auto& trip = request.trip;
    auto& s = plan.next;
    auto& p = s.persons[pi];
    auto& stage = p.plan[si];
    auto* state = stage.pstate < 0 ? nullptr : &s.pstates.at(stage.pstate);
    const size_t first = stage.routeStep;
    const auto& path = answer.edges;
    const int from = trip.from;
    bool forward = answer.forward;
    stage.route.resize(first + 1);
    if (path.empty()) {
        if (!stage.waitingForPath()) {
            // A future departure has no PState yet. Its destination
            // position is on a different road and cannot determine
            // which way to face while waiting at the origin.
            const auto& intact = live.persons[pi].plan[si].route;
            stage.heldDirection = state ? state->dir :
                live.pedRouter.follows(live.net, intact, first, PED_FORWARD) ? PED_FORWARD : PED_BACKWARD;
        }
        ++plan.walkHolds;
    } else {
        require(path.front() == from && path.back() == stage.destination, "invalid walk repair for ", p.id);
        stage.route.insert(stage.route.end(), path.begin() + 1, path.end());
        if (stage.waitingForPath()) ++plan.walkResumed;
        else ++plan.walkDetours;
        stage.heldDirection = PED_UNDEFINED;
        if (path.size() == 1) forward = trip.arrivalPos >= trip.departPos;
    }
    if (state) {
        const int dir = forward ? PED_FORWARD : PED_BACKWARD;
        if (stage.waitingForPath() || state->dir != dir) {
            state->speed = state->speedLat = 0;
            state->angle = std::numeric_limits<double>::max();
            state->jammed = false;
            if (!stage.waitingForPath()) state->dir = dir;
        }
    }
    if (state) state->nli = stage.waitingForPath() ? PedNextLane{} : s.getNextLane(*state, state->lane, -1);
}

void solveWalks(const Sim& live, Prepared& plan, std::vector<WalkRequest>& requests, ThreadPool& workers) {
    if (requests.empty()) return;
    const auto& s = plan.next;
    // This graph is immutable until all workers join. A single failed
    // search may visit a whole component, so rule out disjoint pairs once.
    constexpr size_t bulk = 16;
    const auto parts = requests.size() >= bulk ? s.pedRouter.components() : std::vector<int>{};
    using Key = std::tuple<int, int, double, double, double>;
    std::map<Key, int> common;
    std::vector<WalkPath> answers;
    for (int i = 0; i < int(requests.size()); ++i) {
        auto& item = requests[i];
        const auto& q = item.trip;
        if (q.to < 0) continue;
        if (!parts.empty() && parts.at(q.from) != parts.at(q.to)) {
            ++plan.walkSeparated;
            continue;
        }
        // This transaction uses the deterministic foot router. The type
        // contributes its effective walking speed. Per-type preferences
        // are excluded during live publication.
        if (requests.size() >= bulk) {
            const Key key{q.from, q.to, q.departPos, q.arrivalPos, q.speed};
            const auto [at, added] = common.try_emplace(key, int(answers.size()));
            if (!added) {
                item.result = at->second;
                ++plan.walkShared;
                continue;
            }
        }
        item.result = int(answers.size());
        answers.push_back({i, {}, true});
    }
    plan.walkSearches += answers.size();
    {
        ThreadPool::Batch batch(workers, answers.size(), s.opt.parallelMinVehicles, ThreadPool::T_ROUTE);
        workers.parallel_for(int(answers.size()), [&](int i) {
            auto& a = answers[i];
            a.edges = s.pedRouter.compute(s.net, requests[a.request].trip, &a.forward);
        }, 4);
    }
    const WalkPath absent{-1, {}, true};
    for (const auto& item : requests)
        installWalk(live, plan, item, item.result < 0 ? absent : answers.at(item.result));
}

// Keep a valid explicit itinerary, including its elapsed prefix. Only
// search a damaged suffix or a previously disconnected OD. No unrelated
// edit may choose a faster route or consume a pedestrian random draw.
void updateWalk(const Sim& live, Prepared& plan, const RoadBinding& m, int pi, int si,
                std::vector<WalkRequest>& requests) {
    Sim& s = plan.next;
    auto& p = s.persons[pi];
    auto& stage = p.plan[si];
    const bool active = si == p.step;
    PState* state = stage.pstate < 0 ? nullptr : &s.pstates.at(stage.pstate);
    const size_t first = stage.routeStep;
    require(first < stage.route.size(), "invalid walking plan for ", p.id);
    bool check = stage.waitingForPath(), lost = false;
    for (size_t i = 0; i < stage.route.size(); ++i) {
        int& e = stage.route[i];
        const int target = m.edges.at(e);
        if (i <= first) require(target >= 0, "removed occupied or traversed sidewalk for ", p.id);
        if (i >= first) {
            check |= !m.stable.at(e);
            lost |= target < 0;
        }
        e = target;
    }
    if (state) {
        require(active && !state->dead && state->person == pi, "inconsistent walking stage for ", p.id);
        state->lane = walkingLane(m, state->lane);
    }
    const int from = stage.route[first];
    // Connectivity alone does not prove that the original door is still
    // on a shortened edge. Never move it to the new end implicitly.
    if (!state && first == 0)
        require(stage.departPos >= 0 && stage.departPos <= s.net.edges.at(from).length,
                "walking origin outside road for ", p.id);
    if (stage.destination >= 0)
        require(stage.arrivalPos >= 0 && stage.arrivalPos <= s.net.edges.at(stage.destination).length,
                "walking destination outside road for ", p.id);
    if (!active && stage.departLane >= 0) {
        const auto& before = m.old.edges.at(live.persons[pi].plan[si].route.front()).lanes;
        require(size_t(stage.departLane) < before.size(), "invalid sidewalk departure for ", p.id);
        const int lane = walkingLane(m, before[stage.departLane]);
        const auto& after = s.net.edges.at(from).lanes;
        const auto found = std::find(after.begin(), after.end(), lane);
        require(found != after.end(), "lost sidewalk departure for ", p.id);
        stage.departLane = int(found - after.begin());
    }
    const int direction = state && s.net.lanes.at(state->lane).isNormal() ? state->dir : PED_UNDEFINED;
    const bool missing = stage.destination < 0;
    const bool reroute = missing || lost || stage.waitingForPath() ||
                         (check && !s.pedRouter.follows(s.net, stage.route, first, direction));
    if (reroute) {
        // Neither reorient a pedestrian inside an intersection nor turn
        // a timed or non-interacting walk into an unbounded wait.
        require(!s.pedNonInteracting && stage.walkingTime < 0 && stage.currentInternalEdge < 0 &&
                (!active || (state && state->wap < 0 && s.net.lanes.at(state->lane).edge == from)) &&
                s.net.edges.at(from).isNormal() && getSidewalk(s.net, from) >= 0 &&
                (missing || s.net.edges.at(stage.destination).isNormal()),
                "cannot safely replan walk for ", p.id);
        PedRouter::Trip trip;
        trip.from = from;
        trip.to = stage.destination;
        trip.departPos = state ? state->edgePos : stage.departPos;
        trip.arrivalPos = stage.arrivalPos;
        trip.speed = s.walkMaxSpeed(pi, stage);
        require(trip.speed > 0 && std::isfinite(trip.speed) && std::isfinite(trip.departPos) &&
                std::isfinite(trip.arrivalPos), "invalid walking query for ", p.id);
        requests.push_back({pi, si, trip});
        return;
    }
    if (!state) return;
    if (check && s.net.lanes.at(state->lane).isNormal())
        state->nli = s.getNextLane(*state, state->lane, -1);
    else {
        state->nli.lane = walkingLane(m, state->nli.lane);
        state->nli.link = walkingLink(m, state->nli.link);
    }
}
}  // namespace

// The striping model keeps edge, lane and link slots in different tables.
// Rebind all of them on the isolated candidate before swapping any state.
void preservePeople(const Sim& live, Prepared& plan, const RoadBinding& m, ThreadPool& workers) {
    Sim& next = plan.next;
    next.pedNonInteracting = live.pedNonInteracting;
    bool internal = false, walking = false;
    for (const auto& e : next.net.edges) {
        internal |= e.internal;
        walking |= e.isWalkingArea();
    }
    next.pedUsingInternalLanes = internal && walking && !next.pedNonInteracting;
    if (live.persons.empty()) return;
    require(!live.nWalking || live.pedUsingInternalLanes == next.pedUsingInternalLanes,
            "walking model changes during an active walk");
    next.persons = live.persons;
    next.pstates = live.pstates;
    next.striping = live.striping;
    next.preparePersonStorage();
    std::vector<WalkRequest> requests;
    auto rebind = [&](int& e, const Person& p, bool fixedAccess) {
        if (e < 0) return;
        require(size_t(e) < m.edges.size(), "zone-based trip for ", p.id);
        const int target = m.edges[e];
        if (!p.terminated)
            require(target >= 0 && (!fixedAccess || m.stable[e]), "changed pedestrian itinerary for ", p.id);
        e = target;
    };
    for (int pi = 0; pi < int(next.persons.size()); ++pi) {
        auto& p = next.persons[pi];
        require(!p.container && !p.triggered, "container or triggered rider ", p.id);
        rebind(p.onEdge, p, false);
        for (int si = 0; si < int(p.plan.size()); ++si) {
            auto& step = p.plan[si];
            const bool access = step.kind == PStage::ACCESS;
            const bool walk = step.kind == PStage::WALKING && !p.terminated && si >= p.step;
            if (walk && plan.liveRoads && si + 1 == int(p.plan.size()) && step.destinationStop < 0)
                bindGoal(plan, m, pi, step);
            else rebind(step.destination, p, access);
            rebind(step.currentInternalEdge, p, access);
            rebind(step.origin, p, false);
            rebind(step.waitingEdge, p, false);
            rebind(step.tripFrom, p, false);
            if (walk)
                updateWalk(live, plan, m, pi, si, requests);
            else for (int& e : step.route) rebind(e, p, access);
        }
    }
    solveWalks(live, plan, requests, workers);
    for (auto& p : next.pstates) {
        if (p.dead) {
            p.lane = p.nli.lane = p.nli.link = -1;
            continue;
        }
        if (p.wap >= 0) {
            const auto& previous = live.waPaths.at(p.wap);
            const auto key = std::make_pair(walkingLane(m, previous.from), walkingLane(m, previous.to));
            const auto path = next.waPathIdx.find(key);
            require(path != next.waPathIdx.end(), "lost walking area path");
            const auto& current = next.waPaths.at(path->second);
            require(current.lane == m.lane(previous.lane) && current.shape == previous.shape &&
                    current.length == previous.length && current.dir == previous.dir &&
                    current.angleOverride == previous.angleOverride,
                    "changed occupied walking area");
            p.wap = path->second;
        }
    }
    for (size_t i = 0; i < live.pedsOnLane.size(); ++i) if (!live.pedsOnLane[i].empty()) {
        const int lane = m.lane(int(i));
        next.pedsOnLane[lane] = live.pedsOnLane[i];
        next.pedActiveLanes.insert(lane);
    }
    for (size_t i = 0; i < live.approachingPersons.size(); ++i) if (!live.approachingPersons[i].empty()) {
        const int link = walkingLink(m, int(i));
        require(next.approachingPersons[link].empty(), "ambiguous pedestrian crossing");
        next.approachingPersons[link] = live.approachingPersons[i];
    }
    for (size_t i = 0; i < live.edgePersons.size(); ++i)
        if (live.edgePersons[i]) next.edgePersons[m.edge(int(i))] = live.edgePersons[i];
    for (const auto& [edge, ids] : live.waiting4Vehicle)
        if (!ids.empty()) next.waiting4Vehicle.emplace(m.edge(edge), ids);
}

// Ordinary vehicle-only mask edits remain sparse. When a sidewalk is
// opened/closed, rebuild the foot graph and stage the complete plan and
// occupancy change before the owner publishes any lane permissions.
Preview stageWalkingPermissions(Sim& live, const std::vector<std::pair<int, SVCPermissions>>& changes) {
    if (!live.netUpdates || !live.netUpdates->live.enabled || changes.empty()) return {};
    // Check the actual platform lane even if an adjacent through lane
    // keeps the road connected. A mandatory stop cannot move sideways.
    if (!live.busStops.empty()) {
        std::unordered_map<int, SVCPermissions> masks;
        for (const auto& row : changes) masks[row.first] = row.second;
        const bool affectsStop = std::any_of(live.busStops.begin(), live.busStops.end(),
            [&](const auto& stop) { return masks.count(stop.lane); });
        if (affectsStop) for (const auto& x : live.veh) {
            if (x.status == VehStatus::ARRIVED || x.status == VehStatus::REMOVED) continue;
            for (const auto& st : x.stops) if (st.busStop >= 0) {
                const auto it = masks.find(st.lane);
                require(it == masks.end() || (it->second & x.vclass) == x.vclass,
                        "cannot close mandatory stop lane for ", x.id);
            }
        }
    }
    auto foot = [](SVCPermissions mask) {
        return !(mask & VC_PEDESTRIAN) ? 0 : (mask & VC_ALL) == VC_PEDESTRIAN ? 1 : 2;
    };
    if (std::none_of(changes.begin(), changes.end(), [&](const auto& row) {
            return foot(live.net.lanes.at(row.first).permissions) != foot(row.second);
        })) return {};
    if (!live.busStops.empty()) {
        std::unordered_set<int> closed;
        for (const auto& [lane, mask] : changes)
            if (!(mask & VC_PEDESTRIAN)) closed.insert(lane);
        if (!closed.empty()) for (const auto& stop : live.busStops)
            for (const auto& access : stop.accesses)
                require(!closed.count(access.lane), "cannot close platform access at stop ", stop.id);
    }
    if (live.persons.empty()) {
        // The first walk creates walking-area paths lazily. Preserve
        // each required sidewalk now so that initialization cannot fail
        // later for a pedestrian submitted in a different district.
        auto area = [&](int e) { return live.net.edges.at(e).isWalkingArea(); };
        std::unordered_map<int, SVCPermissions> masks;
        for (const auto& [lane, mask] : changes) {
            const auto& l = live.net.lanes.at(lane);
            require(l.isNormal(), "cannot change internal pedestrian permissions on ", l.id);
            masks[lane] = mask;
        }
        for (const auto& [lane, mask] : masks) {
            if (mask & VC_PEDESTRIAN) continue;
            const auto& e = live.net.edges.at(live.net.lanes.at(lane).edge);
            if (std::none_of(e.predecessors.begin(), e.predecessors.end(), area) &&
                std::none_of(e.successors.begin(), e.successors.end(), area)) continue;
            require(std::any_of(e.lanes.begin(), e.lanes.end(), [&](int i) {
                auto it = masks.find(i);
                return it == masks.end() ? live.net.lanes[i].allows(VC_PEDESTRIAN) : bool(it->second & VC_PEDESTRIAN);
            }), "cannot remove walking area approach on ", e.id);
        }
        return {};
    }
    require(live.imPrefFactor.empty(), "intermodal routing preferences");
    auto staged = std::make_unique<Prepared>(live, false);
    auto& next = staged->next;
    next.net = live.net;
    next.now = live.now;
    next.step = live.step;
    next.types = live.types;
    next.edgePersons.resize(next.net.edges.size());
    RoadBinding m(live.net, next.net);
    m.edges.resize(live.net.edges.size());
    m.lanes.resize(live.net.lanes.size());
    std::iota(m.edges.begin(), m.edges.end(), 0);
    std::iota(m.lanes.begin(), m.lanes.end(), 0);
    for (const auto& [id, mask] : changes) {
        auto& lane = next.net.lanes.at(id);
        require(lane.isNormal(), "cannot change internal pedestrian permissions on ", lane.id);
        lane.permissions = lane.origPermissions = mask;
        m.stable[lane.edge] = false;
    }
    preservePeople(live, *staged, m, live.pool);
    return staged;
}

void Prepared::commitPeople(Sim& s) noexcept {
    using std::swap;
    swap(s.pedUsingInternalLanes, next.pedUsingInternalLanes);
    if (!s.persons.empty()) {
        swap(s.persons, next.persons);
        swap(s.pstates, next.pstates);
        swap(s.pedsOnLane, next.pedsOnLane);
        swap(s.pedActiveLanes, next.pedActiveLanes);
        swap(s.approachingPersons, next.approachingPersons);
        swap(s.waiting4Vehicle, next.waiting4Vehicle);
        swap(s.pedSnapOnLane, next.pedSnapOnLane);
        swap(s.pedInWave, next.pedInWave);
        swap(s.pedChanged, next.pedChanged);
        swap(s.minNextLength, next.minNextLength);
        swap(s.waFoes, next.waFoes);
        swap(s.waPaths, next.waPaths);
        swap(s.waPathIdx, next.waPathIdx);
        swap(s.pedRouter, next.pedRouter);
        swap(s.imNet, next.imNet);
    }
}
}  // namespace ps::updates
