// Owner-thread transactions for ordinary road traffic. A work-site
// relocation owns one vehicle slot until a real insertion can succeed.
#include "net_update.hpp"
#include "departure.hpp"
#include "road_batch.hpp"

#include <algorithm>
#include <exception>
#include <limits>
#include <stdexcept>
#include <string_view>

namespace ps::updates {
namespace {
void check(bool ok, const char* what, const std::string& id) {
    if (!ok) throw std::runtime_error(std::string(what) + id);
}

int edgeIndex(const Network& net, const std::string& id) {
    const auto it = net.edgeIdx.find(id);
    return it == net.edgeIdx.end() ? -1 : it->second;
}

void bindRoadKeys(const Sim& old, Sim& s, LiveTraffic& traffic, const std::vector<int>& edges) {
    if (!traffic.enabled) traffic.nextKey = int(old.net.edges.size());
    traffic.enabled = true;
    s.rtIdentity.assign(s.net.edges.size(), -1);
    for (size_t i = 0; i < edges.size(); ++i) {
        const auto& e = old.net.edges[i];
        if (edges[i] < 0) {
            traffic.retired.emplace(e.id, RetiredRoad{old.routeKey(int(i)), e.from, e.to});
        } else {
            check(s.net.edges[edges[i]].id == e.id, "cannot rename a live road: ", e.id);
            s.rtIdentity[edges[i]] = old.routeKey(int(i));
        }
    }
    for (size_t i = 0; i < s.net.edges.size(); ++i) {
        if (s.rtIdentity[i] >= 0) continue;
        const auto& e = s.net.edges[i];
        auto found = traffic.retired.find(e.id);
        if (found == traffic.retired.end()) {
            check(traffic.nextKey < std::numeric_limits<int>::max(), "exhausted road identities at ", e.id);
            s.rtIdentity[i] = traffic.nextKey++;
        } else {
            const auto& prior = found->second;
            check(e.from == prior.from && e.to == prior.to, "retired ID reused for another road: ", e.id);
            s.rtIdentity[i] = prior.key;
            traffic.retired.erase(found);
        }
    }
}

void appendNames(std::vector<std::string>& names, const Network& net, const std::vector<int>& path, size_t stop) {
    for (size_t i = 0; i < stop; ++i) names.push_back(net.edges.at(path.at(i)).id);
}
}  // namespace

const LiveTrip* liveTrip(const Sim& s, int v) {
    if (!s.netUpdates || !s.netUpdates->live.enabled) return nullptr;
    const auto& trips = s.netUpdates->live.trips;
    const auto found = trips.find(v);
    return found == trips.end() ? nullptr : &found->second;
}

// Do not erase the driver's actual waiting time, impatience or trip
// statistics. Only the gridlock timeout restarts on reconnection.
Time jamWaiting(const Sim& s, int v, bool afterMove) {
    const Time waiting = s.veh[v].waitingTime;
    if (!waiting || !s.netUpdates || !s.netUpdates->live.enabled) return waiting;
    const auto* trip = liveTrip(s, v);
    if (!trip) return waiting;
    if (!trip->reason.empty()) return 0;
    if (trip->resumed < 0) return waiting;
    const Time elapsed = std::max<Time>(0, s.now - trip->resumed);
    if (elapsed >= waiting) return waiting;
    return elapsed + (afterMove ? std::min<Time>(DELTA_T, waiting - elapsed) : 0);
}

std::string roadWorkState(const Sim& s, bool roads, bool diagnostics) {
    const auto* live = s.netUpdates ? &s.netUpdates->live : nullptr;
    std::ostringstream out;
    out.exceptions(std::ios::failbit | std::ios::badbit);
    out << "{\"timeMs\":" << s.now << ",\"revision\":" << s.net.version
        << ",\"epoch\":" << s.frameEpoch
        << ",\"active\":" << (live && live->enabled ? "true" : "false")
        << ",\"accessPending\":" << (live && live->accessChanged ? "true" : "false")
        << ",\"displaced\":" << (live ? live->displaced : 0)
        << ",\"reinserted\":" << (live ? live->reinserted : 0)
        << ",\"cancelled\":" << (live ? live->cancelled : 0)
        << ",\"relocationMeters\":" << (live ? live->relocationMeters : 0)
        << ",\"holds\":[";
    bool comma = false;
    if (live) for (const auto& [v, trip] : live->trips) {
        if (trip.reason.empty()) continue;
        const auto& x = s.veh.at(v);
        const bool circling = trip.circulating && x.status == VehStatus::RUNNING &&
                               size_t(x.routeIdx + 2) < s.routes.at(x.route).size();
        out << (comma ? "," : "") << "{\"id\":" << json(x.id)
            << ",\"slot\":" << v << ",\"reason\":" << json(trip.circulating && !circling ? "disconnected" : trip.reason)
            << ",\"sinceMs\":" << trip.since << ",\"destination\":" << json(trip.destination)
            << ",\"origin\":" << json(trip.origin) << ",\"junction\":" << json(trip.junction)
            << ",\"offRoad\":" << (trip.offRoad ? "true" : "false")
            << ",\"circulating\":" << (circling ? "true" : "false") << '}';
        comma = true;
    }
    out << ']';
    if (diagnostics) {
        out << ",\"lastAccess\":";
        if (!s.netUpdates || s.netUpdates->lastAccess.time < 0) out << "null";
        else {
            const auto& a = s.netUpdates->lastAccess;
            out << "{\"timeMs\":" << a.time << ",\"slots\":" << a.slots << ",\"inspected\":" << a.inspected
                << ",\"repairs\":" << a.repairs << ",\"deferred\":" << a.deferred
                << ",\"indexed\":" << (a.indexed ? "true" : "false")
                << ",\"verified\":" << (a.verified ? "true" : "false");
            if (a.separated) out << ",\"separated\":" << a.separated;
            if (a.bounded) out << ",\"bounded\":" << a.bounded;
            out << '}';
        }
    }
    if (roads) {
        out << ",\"roadKeys\":{";
        comma = false;
        for (size_t i = 0; i < s.net.edges.size(); ++i) {
            const auto& edge = s.net.edges[i];
            if (!edge.isNormal()) continue;
            out << (comma ? "," : "") << json(edge.id) << ':' << s.routeKey(int(i));
            comma = true;
        }
        out << '}';
    }
    out << '}';
    return out.str();
}

namespace {
void rememberRoutes(const Sim& old, int v, LiveTrip& trip, Veh& x) {
    if (x.exr().replacedRoutes.empty()) return;
    for (const auto& previous : x.exr().replacedRoutes) {
        auto& copy = trip.history.emplace_back();
        copy.edges = trip.prefix;
        appendNames(copy.edges, old.net, previous.edges, previous.edges.size());
        copy.position = previous.position < 0 ? -1 : int(trip.prefix.size()) + previous.position;
        copy.reason = previous.reason;
        copy.time = previous.time;
    }
    x.ex().replacedRoutes.clear();
}

// A named template can be used by several future departures. Reserve
// its slot until all its original edges exist again. Never rewrite a
// template on behalf of just one vehicle.
struct RouteSlots {
    Sim& s;
    std::vector<int> owners;
    std::vector<char> named, reduced;

    RouteSlots(const Sim& old, Prepared& plan, const std::vector<int>& edges,
               const std::vector<char>& stable)
        : s(plan.next), owners(old.routes.size()), named(old.routes.size()), reduced(old.routes.size()) {
        s.routeIdx = old.routeIdx;
        s.routes = old.routes;
        s.client.routeNames = old.client.routeNames;
        for (const auto& x : old.veh) ++owners.at(x.route);
        auto& dormant = plan.traffic.dormant;
        for (const auto& [slot, stops] : old.routeStops) {
            for (const auto& fields : stops)
                check(fields.at(2) != "unsupported", "unsupported stop template on route ", fields.at(1));
            for (int edge : old.routes.at(slot))
                check(stable.at(edge), "changed stop template route at ", old.net.edges.at(edge).id);
        }
        for (size_t r = 0; r < s.routes.size(); ++r) {
            auto& route = s.routes[r];
            size_t n = 0;
            for (int e : route) if (edges.at(e) >= 0) route[n++] = edges[e];
            reduced[r] = n != route.size();
            route.resize(n);
        }
        for (const auto& [name, r] : old.routeIdx) {
            named.at(r) = true;
            if (!reduced[r]) continue;
            auto& record = dormant[r];
            record.first = name;
            appendNames(record.second, old.net, old.routes.at(r), old.routes.at(r).size());
            s.routeIdx.erase(name);
            s.routes[r].clear();
        }
        for (auto it = dormant.begin(); it != dormant.end();) {
            const int r = it->first;
            const auto& [name, ids] = it->second;
            named.at(r) = true;
            std::vector<int> path;
            for (const auto& id : ids) {
                const int e = edgeIndex(s.net, id);
                if (e < 0) break;
                path.push_back(e);
            }
            if (path.size() == ids.size()) {
                check(s.routeIdx.emplace(name, r).second, "reserved route name reused: ", name);
                s.routes.at(r) = std::move(path);
                it = dormant.erase(it);
            } else ++it;
        }
    }

    void assign(Veh& x, std::vector<int> path) {
        const int slot = x.route;
        if (owners.at(slot) == 1 && !named.at(slot)) {
            s.routes[slot] = std::move(path);
        } else {
            x.route = int(s.routes.size());
            s.routes.push_back(std::move(path));
            if (s.opt.interactive()) {
                s.client.routeNames.resize(s.routes.size());
                s.client.routeNames.back() = "!" + x.id;
            }
        }
    }
};

// A bus between platforms may be held with its riders. Occupied bays,
// unscheduled stops and joins have additional ownership constraints.
bool transferableService(const Veh& x) {
    return x.vclass == VC_BUS && !x.exr().line.empty() && !x.stops.empty() &&
        std::all_of(x.stops.begin(), x.stops.end(), [](const Stop& st) {
            return st.busStop >= 0 && !st.reached && !st.parking && !st.triggered && !st.containerTriggered &&
                   st.speed == 0 && !st.onDemand && st.jump < 0 && !st.collision && st.join.empty() && st.split.empty();
        });
}

void evacuate(const Sim& old, Prepared& p, int v, LiveTrip& trip) {
    auto& s = p.next;
    auto& x = s.veh[v];
    auto& k = s.kin[v];
    const auto& lane = old.net.lanes.at(k.lane);
    constexpr int safety = IC_COLLISION | IC_LEADER_GAP | IC_FOLLOWER_GAP | IC_JUNCTION;
    check((old.insertionChecksOf(v) & safety) == safety, "disabled reentry gap checks for ", x.id);
    check((x.stops.empty() || transferableService(x)) && x.exr().via.empty() && x.aliasLane < 0 &&
          x.aliasLoopLane < 0 && x.noRem.empty() && (p.automaticLoops || old.laneLoops.at(k.lane).empty()),
          "cannot relocate a stop, via or detector reminder for ", x.id);
    trip.lane = lane.id;
    trip.position = k.pos;
    trip.lastPosition = old.vehPosition(v);
    trip.since = old.now;
    trip.offRoad = true;
    x.status = VehStatus::TELEPORTING;
    x.transferTime = old.now;
    x.proceedTime = x.teleportLoopLane = -1;
    x.haveStoppedFor = x.actionHaveStoppedFor = -1;
    x.routeLength += k.pos;
    k.lane = -1;
    k.further.clear();
    k.pos = k.posLat = k.backPos = k.speed = k.accel = 0;
    x.lastStepDist = x.prevSpeed = 0;
    x.lc = LCState();
    x.bestLanes.clear();
    x.lf.clear();
    x.nextDriveItem = 0;
    x.junctionEntryTime = x.junctionConflictEntryTime = x.junctionEntryTimeNeverYield = TIME_MAX;
    s.transfer.push_back(v);
    if (!s.frameSegments.empty()) s.breakVehicleFrame(v);
    ++p.traffic.displaced;
}

// Evacuate a removed head, a lost rear footprint and a vehicle whose
// driver already committed to a retired internal movement. An otherwise
// legal head on an unchanged lane stays exactly where it is.
bool needsRelocation(const Sim& old, const Sim& s, int v, const std::vector<int>& lanes) {
    const auto& k = old.kin[v];
    auto changed = [&](int l) {
        const int j = lanes.at(l);
        if (j < 0) return true;
        const auto& before = old.net.lanes[l];
        const auto& after = s.net.lanes[j];
        return before.id != after.id || !sameGeometry(before, after) || !after.allows(old.veh[v].vclass);
    };
    return changed(k.lane) || std::any_of(k.further.begin(), k.further.end(), changed);
}

// A held route can consist of two disconnected anchors. Do not mistake
// its destination for a turn that the occupied lane can actually enter.
bool servesExit(const Network& net, int lane, int exit, SVCPermissions vc) {
    if (exit < 0) return false;
    const auto& origin = net.lanes.at(lane);
    if (origin.internal) {
        const auto& to = net.lanes.at(net.normalSuccessorLane(lane));
        return to.edge == exit && to.allows(vc);
    }
    for (int link : origin.links) {
        const auto& turn = net.links[link];
        const auto& to = net.lanes[turn.lane];
        if (to.edge == exit && to.allows(vc) && (turn.via < 0 || net.lanes[turn.via].allows(vc))) return true;
    }
    return false;
}

bool onCommittedTurn(const Sim& s, int v) {
    const auto& x = s.veh[v];
    if (x.status != VehStatus::RUNNING || s.rerouteOriginIdx(v) == x.routeIdx) return false;
    if (!x.stops.empty() && x.stops.front().routeIdx == x.routeIdx) return false;
    return s.isInternal(s.kin[v].lane) || servesExit(s.net, s.kin[v].lane, s.routeEdge(v, 1), x.vclass);
}

// The first visit to the destination can be the already chosen exit.
// Both publication paths must preserve a later return to that road.
bool needsReturn(const std::vector<int>& route, int current, bool committed) {
    const size_t origin = size_t(current) + size_t(committed);
    return origin + 1 < route.size() && route[origin] == route.back();
}
}  // namespace

void stageLiveRoads(const Sim& old, Prepared& p, const std::vector<int>& edges,
                    const std::vector<int>& lanes, const std::vector<char>& stable) {
    auto& s = p.next;
    auto& traffic = p.traffic;
    bindRoadKeys(old, s, traffic, edges);
    RouteSlots slots(old, p, edges, stable);
    s.transfer = old.transfer;
    bool detached = true;
    for (size_t i = 0; i < edges.size(); ++i)
        if (edges[i] >= 0 && !stable[i]) detached = false;
    for (int v = 0; v < int(s.veh.size()); ++v) {
        auto& x = s.veh[v];
        const bool active = x.status == VehStatus::RUNNING;
        const bool pending = x.status == VehStatus::PENDING;
        const auto* last = liveTrip(old, v);
        const bool off = last && last->offRoad;
        const bool virtualRoad = isRoadTransfer(old, v);
        const bool held = last && !last->reason.empty();
        const bool legacyHold = old.netUpdates && !old.netUpdates->live.enabled && old.netUpdates->waiting.count(v);
        if (!active && !pending && !off && !virtualRoad) {
            if (!x.exr().replacedRoutes.empty()) rememberRoutes(old, v, traffic.trips[v], x);
            check(x.status != VehStatus::TELEPORTING || !slots.reduced.at(x.route),
                  "cannot change an ordinary transfer in progress: ", x.id);
            continue;
        }
        const auto& path = old.routes.at(x.route);
        const int at = x.routeIdx;
        const bool internal = active && old.isInternal(old.kin[v].lane);
        const auto& first = off || (held && pending) ? last->origin : old.net.edges.at(path.at(at)).id;
        const auto& goal = held ? last->destination : old.net.edges.at(path.back()).id;
        const int source = edgeIndex(s.net, first), target = edgeIndex(s.net, goal);
        // An ordinary transfer owns detector reminders on its virtual
        // lane. Repair its future path but do not discard that lane.
        check(!virtualRoad || source >= 0, "removed active transfer road for ", x.id);
        const bool reduced = slots.reduced.at(x.route);
        const bool missing = source < 0 || target < 0;
        if (active && (missing || needsRelocation(old, s, v, lanes))) p.evacuate.insert(v);
        // Only the original device can choose the initial path for a trip
        // that has not yet reached its insertion event.
        const bool unrouted = pending && x.forceReroute && x.rerouteLast < 0 && !held;
        bool broken = false;
        if (!detached && !missing && !reduced && !unrouted) {
            const auto& mapped = s.routes[x.route];
            broken = !s.net.edgeAllows(source, x.vclass);
            for (int i = at; !broken && i + 1 < int(mapped.size()); ++i)
                broken = !s.net.allowedLanes(mapped[i], mapped[i + 1], x.vclass);
        }
        // Unrelated edits must not redraw a route, restart a circuit or
        // reset a hold. A restored anchor or entry junction can still wake it.
        if (detached && held && !reduced && last->junction.empty() &&
                old.net.edgeIdx.count(first) == s.net.edgeIdx.count(first) &&
                old.net.edgeIdx.count(goal) == s.net.edgeIdx.count(goal) &&
                old.netUpdates->live.roam == traffic.roam && !p.evacuate.count(v)) {
            if (old.netUpdates->waiting.count(v)) p.waiting.emplace(v, old.netUpdates->waiting.at(v));
            if (last->circulating) ++p.roaming;
            ++p.blocked;
            continue;
        }
        bool displaced = p.evacuate.count(v);
        if (!reduced && !held && !legacyHold && !missing && !broken && !displaced) {
            if (!x.exr().replacedRoutes.empty()) rememberRoutes(old, v, traffic.trips[v], x);
            continue;
        }
        check(x.exr().via.empty() && x.exr().fullRoute < 0 &&
              x.exr().arrivalIdx < 0 && !x.departTriggered, "cannot change mandatory itinerary for ", x.id);
        auto& trip = traffic.trips[v];
        rememberRoutes(old, v, trip, x);
        if ((active || virtualRoad) && reduced && !held && !displaced &&
                std::all_of(path.begin() + at, path.end(), [&](int e) { return edges[e] >= 0; })) {
            std::vector<int> suffix;
            for (size_t j = at; j < path.size(); ++j) suffix.push_back(edges[path[j]]);
            bool valid = true;
            for (size_t j = 1; j < suffix.size(); ++j)
                if (!s.net.allowedLanes(suffix[j-1], suffix[j], x.vclass)) valid = false;
            if (valid) {
                // The affected edge has already been driven. Freeze the
                // prefix without charging a reroute or choosing a new suffix.
                appendNames(trip.prefix, old.net, path, at);
                for (auto& stop : x.stops) {
                    check(stop.routeIdx >= at, "stale stop occurrence for ", x.id);
                    stop.routeIdx -= at;
                }
                x.routeIdx = 0;
                slots.assign(x, std::move(suffix));
                continue;
            }
        }
        // Freeze a valid suffix above before considering relocation. For
        // a downstream edit keep the physical exit both on the turn and
        // inside the same braking boundary used by ordinary rerouting.
        int committedExit = -1;
        if (active && !displaced && onCommittedTurn(old, v)) {
            const int exit = edges.at(path.at(at + 1));
            if (servesExit(s.net, lanes.at(old.kin[v].lane), exit, x.vclass)) committedExit = exit;
        }
        if (internal && !displaced && committedExit < 0) {
            p.evacuate.insert(v);
            displaced = true;
        }
        const bool serviceTransfer = (off || displaced) && target >= 0 && transferableService(x);
        check(x.stops.empty() || (!missing && !off && !displaced) || serviceTransfer,
              "cannot change mandatory itinerary for ", x.id);
        if (!off && !(pending && held)) {
            trip.origin = first;
            trip.junction.clear();
        }
        trip.destination = goal;
        if (!held) trip.requireReturn = needsReturn(path, at, committedExit >= 0);
        if (displaced) {
            evacuate(old, p, v, trip);
            trip.downstream = old.net.edges.at(path.at(at)).to;
            if (internal || source < 0 || !s.net.edgeAllows(source, x.vclass)) {
                const auto& edge = old.net.edges[path.at(at)];
                trip.junction = internal ? edge.to : edge.from;
                if (!internal) trip.interrupted = edge.id;
                if (internal) {
                    trip.origin = at + 1 < int(path.size()) ? old.net.edges[path[at + 1]].id : std::string();
                    trip.position = 0;
                }
            }
        }
        if (active || virtualRoad) {
            const size_t past = at + (displaced && internal ? 1 : 0);
            appendNames(trip.prefix, old.net, path, past);
        }
        // When a junction itself is bulldozed, rewind only as far as
        // the nearest surviving upstream node on the driven itinerary.
        // Never pick an arbitrary nearby road on the other side of a gap.
        if (trip.offRoad && !trip.junction.empty() && !s.net.junctionIdx.count(trip.junction)) {
            for (auto prev = trip.prefix.rbegin(); prev != trip.prefix.rend(); ++prev) {
                const int i = edgeIndex(s.net, *prev);
                const auto& from = i >= 0 ? s.net.edges[i].from : traffic.retired.at(*prev).from;
                if (s.net.junctionIdx.count(from)) {
                    trip.junction = from;
                    break;
                }
            }
        }
        x.routeIdx = 0;
        x.routeChecked = false;
        x.bestLanes.clear();
        x.lastBestLanesEdge = x.lastBestLanesInternalLane = -1;
        const int from = edgeIndex(s.net, trip.origin);
        std::vector<int> anchors;
        if (from >= 0) anchors.push_back(from);
        if (committedExit >= 0) anchors.push_back(committedExit);
        int lastVisit = at + int(committedExit >= 0 || (displaced && internal));
        for (auto& stop : x.stops) {
            check(stop.routeIdx >= lastVisit, "out-of-order stop for ", x.id);
            const int mapped = edges.at(path.at(stop.routeIdx));
            check(mapped >= 0, "removed mandatory stop for ", x.id);
            // A displaced service without an origin retains a list that
            // starts at its first stop. On another edit the origin may
            // reappear before that stop. Preserve both occurrences.
            if (anchors.empty() || stop.routeIdx != lastVisit || mapped != anchors.back()) anchors.push_back(mapped);
            lastVisit = stop.routeIdx;
            stop.routeIdx = int(anchors.size()) - 1;
        }
        if (target >= 0 && (x.stops.empty() ? target != from : size_t(lastVisit + 1) < path.size()))
            anchors.push_back(target);
        slots.assign(x, std::move(anchors));
        p.changedJourneys.push_back(v);
    }
    if (!p.evacuate.empty()) {
        s.running.erase(std::remove_if(s.running.begin(), s.running.end(),
                        [&](int v) { return p.evacuate.count(v); }), s.running.end());
    }
}

namespace {
struct Search {
    int vehicle, source, destination;
    bool mayCircle;
    bool requireReturn, invalidLane;
    std::vector<int> alternatives;
    std::vector<int> result;
    std::vector<int> stopOccurrences;
    bool circulating = false;
    std::exception_ptr error;
};

// Reject permanent geometric barriers before choosing the cheapest
// replacement. Queue occupancy is checked later, on the owner thread.
bool canFit(const Sim& s, int v, int lane) {
    const auto& l = s.net.lanes[lane];
    const auto& type = s.vt(v);
    return l.isNormal() && l.allows(s.veh[v].vclass) && l.speed > 0 &&
        type.width <= l.width + NUMERICAL_EPS && l.length >= type.length + 2 * POSITION_EPS &&
        (s.laneLoops.at(lane).empty() ||
         (s.net.signalLoops.empty() && s.signalAreas.empty() && s.arrivalLoops.empty()));
}

bool hasEntrance(const Sim& s, int v, const std::vector<int>& path) {
    const auto& x = s.veh[v];
    const auto* lanes = path.size() == 1 ? &s.net.edges[path.front()].lanes :
        s.net.allowedLanes(path.front(), path[1], x.vclass);
    return lanes && std::any_of(lanes->begin(), lanes->end(), [&](int lane) {
        if (path.size() == 1 && x.arrivalLaneMode == AL_GIVEN && s.net.lanes[lane].index != x.arrivalLane)
            return false;
        return canFit(s, v, lane);
    });
}

// For a service, each stop denotes an occurrence. Reaching the same road
// twice on different legs requires a real circuit. Never skip a stop to
// turn a failed search into an apparent success.
void routeService(const Sim& s, Search& job, Sim::RouteWS& ws) {
    const auto& x = s.veh[job.vehicle];
    const auto& road = s.routes.at(x.route);
    double best = std::numeric_limits<double>::infinity();
    auto search = [&](int start) {
        if (start < 0 || !s.net.edgeAllows(start, x.vclass)) return;
        // A replacement road preceding the first unserved stop does not
        // have an occurrence in the retained stop list.
        const int origin = x.routeIdx + int(onCommittedTurn(s, job.vehicle));
        int last = start == job.source && road.at(origin) == start ? origin : -1;
        std::vector<int> path{start}, leg, occurrences;
        auto advance = [&](int occurrence) {
            if (last == occurrence) return true;
            const int from = path.back(), to = road.at(occurrence);
            if (last < 0 && from == to) {
                last = occurrence;
                return true;
            }
            leg.clear();
            if (!s.routeComputePos(from, s.net.edges[from].length, to, 0, job.vehicle, leg, ws)
                    || leg.size() < 2) return false;
            path.insert(path.end(), leg.begin() + 1, leg.end());
            last = occurrence;
            return true;
        };
        for (const auto& stop : x.stops) {
            if (!advance(stop.routeIdx)) return;
            occurrences.push_back(int(path.size()) - 1);
        }
        if (!advance(int(road.size()) - 1)) return;
        if (!job.alternatives.empty() && !hasEntrance(s, job.vehicle, path)) return;
        const double cost = s.routeCosts(path, job.vehicle, ws);
        if (cost < best) {
            best = cost;
            job.result = std::move(path);
            job.stopOccurrences = std::move(occurrences);
        }
    };
    search(job.source);
    if (job.result.empty()) for (int start : job.alternatives) search(start);
}

// The owner builds immutable jobs, including the only fallback entrances
// permitted for a removed current road. No worker touches vehicle state.
void findPath(const Sim& s, Search& job) {
    if (job.destination < 0 || job.invalidLane) return;
    const int v = job.vehicle;
    auto& ws = Sim::routingScratch();
    ws.staticEffort = !s.veh[v].routingDevice;
    ws.prohibited = nullptr;
    ws.queryTime = STEPS2TIME(s.now);
    ws.timeOverflow = false;
    if (!s.veh[v].stops.empty()) {
        routeService(s, job, ws);
        return;
    }
    if (job.source >= 0) {
        if (job.requireReturn && job.source == job.destination) {
            if (s.routeComputePos(job.source, s.net.edges[job.source].length, job.destination,
                                  0., v, job.result, ws)) return;
        } else if (s.routeCompute(job.source, job.destination, v, job.result, ws)) {
            if (job.alternatives.empty() || hasEntrance(s, v, job.result)) return;
            job.result.clear();
        }
    }
    double best = std::numeric_limits<double>::max();
    std::vector<int> path;
    for (int start : job.alternatives) {
        path.clear();
        if (!s.routeCompute(start, job.destination, v, path, ws)) continue;
        if (!hasEntrance(s, v, path)) continue;
        const double cost = s.routeCosts(path, v, ws);
        if (cost < best) {
            best = cost;
            job.result = path;
        }
    }
    if (!job.result.empty() || !job.mayCircle || job.source < 0) return;
    // A legal loop back to the same road. Keep the unreachable destination
    // as the final, broken leg so the loop can never count as arrival.
    constexpr size_t maxCircuitEdges = 32;
    path.clear();
    if (s.routeComputePos(job.source, s.net.edges[job.source].length, job.source, 0., v, path, ws)
            && path.size() > 1 && path.size() <= maxCircuitEdges + 1) {
        job.result = std::move(path);
        job.result.push_back(job.destination);
        job.circulating = true;
    }
}

// A split can leave the car beyond the first new segment. Only trim the
// route when its replacement actually spans the two old endpoints and
// both the world point and the travelled distance agree. A bridge, ramp,
// distant detour or mandatory service leg stays on its normal entry path.
void projectSplit(const Sim& s, const LiveTrip& trip, int v, std::vector<int>& path) {
    if (!trip.offRoad || trip.interrupted.empty() || path.size() < 2 ||
            !s.veh[v].stops.empty() || s.net.edges[path.front()].from != trip.junction ||
            s.net.edges[path.front()].id == trip.interrupted) return;
    const auto& type = s.vt(v);
    double start = 0.;
    size_t best = 0;
    double bestDistance = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < path.size(); ++i) {
        const auto& edge = s.net.edges[path[i]];
        if (!edge.isNormal()) return;
        const auto* choices = i + 1 == path.size() ? &edge.lanes :
            s.net.allowedLanes(path[i], path[i + 1], s.veh[v].vclass);
        if (!choices) return;
        for (int l : *choices) {
            const auto& lane = s.net.lanes[l];
            if (!lane.z.empty() || !lane.allows(s.veh[v].vclass) || lane.lengthGeometryFactor <= 0 ||
                    type.width > lane.width + NUMERICAL_EPS) continue;
            const double offset = geom::nearestOffsetToPoint2D(lane.shape, trip.lastPosition, false);
            if (offset < 0) continue;
            const double pos = lane.interpolateGeometryPosToLanePos(offset);
            // Tolerate lane-centre shifts and XML rounding, not shortcuts.
            if (pos < type.length + POSITION_EPS || std::abs(start + pos - trip.position) > lane.width * .5) continue;
            const double delta = geom::positionAtOffset2D(lane.shape, offset).distanceTo2D(trip.lastPosition);
            if (delta <= lane.width * .5 && delta < bestDistance) {
                best = i;
                bestDistance = delta;
            }
        }
        if (edge.to == trip.downstream) {
            if (best) path.erase(path.begin(), path.begin() + best);
            return;
        }
        start += edge.length;
    }
}

// A closure can isolate a few destination streets from the rest of a
// large city. Thousands of different drivers may then exhaust the same
// city-wide forward search. Prove a negative only if a bounded reverse
// walk has exhausted ALL possible incoming roads. A truncated walk is
// inconclusive and always uses the ordinary weighted router.
class IncomingRoads {
    static constexpr size_t maxEdges = 64;
    static constexpr size_t maxTargets = 256;
    using Key = std::tuple<int, SVCPermissions, bool>;
    std::map<Key, std::vector<int>> byTarget;

    static std::vector<int> collect(const Sim& s, int to, const Sim::RouteProfile& driver) {
        const bool ignore = driver.ignoreTransient();
        const auto& permissions = ignore ? s.rtPermOrig : s.rtPerm;
        const auto vc = driver.vclass;
        std::vector<int> edges{to};
        for (size_t i = 0; i < edges.size(); ++i) {
            const int e = edges[i];
            // Network::finish records every direct predecessor used by
            // buildRoutingGraph, plus via edges. Check the same lane
            // permissions as roadTree. Costs cannot make a missing turn legal.
            for (int prev : s.net.edges[e].predecessors) {
                if ((permissions[prev] & vc) != vc || !s.net.allowedLanes(prev, e, vc, ignore) ||
                        std::find(edges.begin(), edges.end(), prev) != edges.end()) continue;
                if (edges.size() == maxEdges) return {};
                edges.push_back(prev);
            }
        }
        std::sort(edges.begin(), edges.end());
        return edges;
    }

public:
    bool separated(const Sim& s, int from, int to, const Sim::RouteProfile& driver) {
        // This cache lives for one immutable repair batch. The zone
        // connector graph has additional predecessors outside Network.
        if (from == to || !s.tazs.empty() || !s.net.edges[from].isNormal() || !s.net.edges[to].isNormal())
            return false;
        const Key key{to, driver.vclass, driver.ignoreTransient()};
        auto it = byTarget.find(key);
        if (it == byTarget.end()) {
            if (byTarget.size() == maxTargets) return false;
            it = byTarget.emplace(key, collect(s, to, driver)).first;
        }
        const auto& edges = it->second;
        return !edges.empty() && !std::binary_search(edges.begin(), edges.end(), from);
    }
};

void solve(Sim& s, LiveTraffic& traffic, std::map<int, Time>& waiting,
           const std::vector<int>& vehicles, ThreadPool& workers, Prepared* plan) {
    if (vehicles.empty()) return;
    ThreadPool::Batch batch(workers, vehicles.size(), s.opt.parallelMinVehicles, ThreadPool::T_ROUTE);
    // Only inputs that can affect routeCompute for these simple trips.
    // An interrupted road may use alternative outgoing edges from its
    // specific entrance. Group only identical entrance sets. Position
    // projection, body and gap checks still run separately for each car.
    using Key = std::tuple<int, int, int, double, SVCPermissions, int, bool, bool, bool, std::string_view>;
    std::map<Key, size_t> common;
    std::vector<Search> jobs;
    std::vector<size_t> choice;
    std::map<std::string, std::vector<int>> exits;
    for (int v : vehicles) {
        const auto& trip = traffic.trips.at(v);
        if (!trip.junction.empty()) exits.try_emplace(trip.junction);
    }
    if (!exits.empty()) {
        for (int i = 0; i < int(s.net.edges.size()); ++i) {
            const auto& e = s.net.edges[i];
            const auto found = exits.find(e.from);
            if (found != exits.end() && e.isNormal()) found->second.push_back(i);
        }
    }
    for (int v : vehicles) {
        const auto& x = s.veh[v];
        const auto& trip = traffic.trips.at(v);
        // The new suffix can be shared by cars entering from different
        // roads. Their own approach is reattached only after the barrier.
        const int from = onCommittedTurn(s, v) ? s.routeEdge(v, 1) : edgeIndex(s.net, trip.origin);
        const int to = edgeIndex(s.net, trip.destination);
        const bool circle = traffic.roam && x.status == VehStatus::RUNNING && !trip.circulating;
        const bool invalidLane =
            (x.status == VehStatus::PENDING && from >= 0 && !mayDepartFrom(s.net, x, from)) ||
            (to >= 0 && x.arrivalLaneMode == AL_GIVEN &&
             (size_t(x.arrivalLane) >= s.net.edges[to].lanes.size() ||
              !s.net.lanes[s.net.edges[to].lanes[x.arrivalLane]].allows(x.vclass)));
        if (!invalidLane && x.stops.empty() && x.arrivalLaneMode != AL_GIVEN &&
                vehicles.size() >= 8 && s.opt.weightsRandomFactor == 1.) {
            const Key key{from, to, s.kin[v].type, x.speedFactor, x.vclass, x.routingMode,
                          x.routingDevice, circle, trip.requireReturn, trip.junction};
            const auto [it, inserted] = common.try_emplace(key, jobs.size());
            choice.push_back(it->second);
            if (!inserted) continue;
        } else choice.push_back(jobs.size());
        jobs.push_back({v, from, to, circle, trip.requireReturn, invalidLane, {}, {}, {}, false, {}});
        if (!trip.junction.empty()) jobs.back().alternatives = exits.at(trip.junction);
    }
    if (plan) plan->searches += jobs.size();
    // Share the search only for a simple, surviving start. Relocation
    // candidates, circular fallback and service stops have separate rules.
    RoadBatch trees;
    std::vector<int> individual;
    const bool group = jobs.size() >= 8 && s.opt.weightsRandomFactor == 1.;
    if (group) {
        IncomingRoads incoming;
        size_t separated = 0;
        for (int i = 0; i < int(jobs.size()); ++i) {
            auto& job = jobs[i];
            const auto& x = s.veh[job.vehicle];
            if (job.source < 0 || job.destination < 0 || job.invalidLane || job.mayCircle || job.requireReturn ||
                    !job.alternatives.empty() || !x.stops.empty()) {
                individual.push_back(i);
                continue;
            }
            const auto driver = s.routingProfile(job.vehicle);
            if (incoming.separated(s, job.source, job.destination, driver)) {
                ++separated;
                continue;  // the same empty result and hold as an exhausted roadTree
            }
            trees.add(s, job.source, job.destination, driver, !x.routingDevice, job.result);
        }
        const auto bounded = trees.runRepairs(s, workers);
        if (plan) plan->sharedSearches += jobs.size() - individual.size() - separated - trees.size();
        else {
            s.netUpdates->lastAccess.separated = separated;
            s.netUpdates->lastAccess.bounded = bounded;
        }
    }
    workers.parallel_for(int(group ? individual.size() : jobs.size()), [&](int slot) {
        const int i = group ? individual[slot] : slot;
        try {
            findPath(s, jobs[i]);
        } catch (const std::exception&) {
            jobs[i].error = std::current_exception();
        }
    }, 4);
    for (const auto& job : jobs) if (job.error) std::rethrow_exception(job.error);

    for (size_t i = 0; i < vehicles.size(); ++i) {
        const int v = vehicles[i];
        auto& x = s.veh[v];
        auto& trip = traffic.trips.at(v);
        const auto& job = jobs[choice[i]];
        const bool blocked = job.result.empty() || job.circulating;
        const int approach = onCommittedTurn(s, v) ? s.curEdge(v) : -1;
        auto& route = s.routes.at(x.route);
        // A permission-only wakeup can occur after part of a circuit.
        // Preserve every visited occurrence even if the name repeats.
        if (x.routeIdx > 0) {
            rememberRoutes(s, v, trip, x);
            appendNames(trip.prefix, s.net, route, x.routeIdx);
            for (auto& stop : x.stops) stop.routeIdx -= x.routeIdx;
            route.erase(route.begin(), route.begin() + x.routeIdx);
            x.routeIdx = 0;
        }
        if (!job.result.empty()) {
            route = job.result;
            if (trip.offRoad) projectSplit(s, trip, v, route);
            for (size_t j = 0; j < x.stops.size(); ++j)
                x.stops[j].routeIdx = job.stopOccurrences.at(j) + int(approach >= 0);
            if (!trip.offRoad && approach < 0) trip.origin = s.net.edges.at(route.front()).id;
            ++x.nReroutes;
            x.initReplaced = false;
        } else if (x.stops.empty()) {
            route.clear();
            if (job.source >= 0) route.push_back(job.source);
            if (job.destination >= 0 && (job.source != job.destination || job.requireReturn))
                route.push_back(job.destination);
        }
        // A failed service search retains the original stop itinerary,
        // which still includes its incoming road.
        if (approach >= 0 && (!job.result.empty() || x.stops.empty())) route.insert(route.begin(), approach);
        trip.circulating = job.circulating;
        if (blocked) {
            // Do not apply time spent waiting for a road to a virtual
            // traversal. Try the current edge first when it reopens.
            if (isRoadTransfer(s, v)) x.proceedTime = -1;
            if (trip.since < 0) trip.since = s.now;
            trip.reason = job.destination < 0 ? "missing-destination" :
                          job.source < 0 && trip.junction.empty() ? "missing-origin" :
                          job.invalidLane ? "unavailable-lane" :
                          job.circulating ? "circulating" : "disconnected";
            waiting[v] = TIME_MAX;  // reachability changes wake this request
        } else {
            waiting.erase(v);
            if (x.status == VehStatus::RUNNING && !trip.reason.empty()) trip.resumed = s.now;
            trip.reason = trip.offRoad ? "waiting-space" : "";
            if (!trip.offRoad) trip.since = -1;
        }
        x.routeChecked = false;
        x.bestLanes.clear();
        x.lastBestLanesEdge = x.lastBestLanesInternalLane = -1;
        if (!route.empty() && job.destination >= 0 && !job.invalidLane) s.resolveArrival(v);
        if (!plan) {
            if (x.status == VehStatus::RUNNING) s.updateBestLanes(v, true);
            continue;
        }
        if (blocked) ++plan->blocked;
        if (job.circulating) ++plan->roaming;
        if (!plan->listJourneys) continue;
        auto& receipt = plan->repairs;
        if (receipt.tellp() > 0) receipt << ',';
        receipt << "{\"id\":" << json(x.id) << ",\"slot\":" << v
                << ",\"departed\":" << (x.departTime >= 0 ? "true" : "false")
                << ",\"offRoad\":" << (trip.offRoad ? "true" : "false")
                << ",\"historyEdges\":" << trip.prefix.size()
                << ",\"result\":" << json(trip.reason.empty() ? "repaired" : trip.reason)
                << ",\"detoured\":" << (!blocked ? "true" : "false")
                << ",\"arrivalTo\":" << json(trip.destination) << ",\"edges\":[";
        for (size_t j = 0; j < route.size(); ++j)
            receipt << (j ? "," : "") << json(s.net.edges.at(route[j]).id);
        receipt << "]}";
    }
}
}  // namespace

void routeLiveTraffic(Prepared& p, ThreadPool& workers) {
    solve(p.next, p.traffic, p.waiting, p.changedJourneys, workers, &p);
}

void waitForRoute(Sim& s, int v) {
    auto& state = *s.netUpdates;
    auto& trip = state.live.trips[v];
    const auto& route = s.routes.at(s.veh[v].route);
    trip.origin = s.net.edges.at(route.front()).id;
    trip.destination = s.net.edges.at(route.back()).id;
    const auto& x = s.veh[v];
    const double start = x.departPosMode == DP_GIVEN ? x.departPos : basePosition(s, route.front(), s.vt(v));
    trip.requireReturn = route.front() == route.back() && (route.size() > 1 || start > x.arrivalPos);
    trip.reason = "disconnected";
    trip.since = s.now;
    state.waiting[v] = TIME_MAX;
}

void resumeLiveTraffic(Sim& s) {
    auto& state = *s.netUpdates;
    auto& traffic = state.live;
    if (!traffic.accessChanged) return;
    const auto work = checkAccess(s);
    const auto& jobs = work.vehicles;
    for (size_t i = 0; i < jobs.size(); ++i) {
        const int v = jobs[i];
        noteRoute(s, v);
        auto& x = s.veh[v];
        auto& trip = traffic.trips[v];
        // During construction the chosen replacement is provisional.
        // Replan from the original entrance, not the now-closed candidate.
        if (!trip.offRoad && (x.status == VehStatus::RUNNING || !state.waiting.count(v)))
            trip.origin = s.net.edges.at(s.curEdge(v)).id;
        if (!trip.offRoad && !state.waiting.count(v)) {
            const auto& route = s.routes.at(x.route);
            trip.destination = s.net.edges.at(route.back()).id;
            trip.requireReturn = needsReturn(route, x.routeIdx, onCommittedTurn(s, v));
        }
        if (work.shared[i]) {
            s.routes.push_back(s.routes.at(x.route));
            x.route = int(s.routes.size()) - 1;
            if (s.opt.interactive()) {
                s.client.routeNames.resize(s.routes.size());
                s.client.routeNames.back() = "!" + x.id;
            }
        }
    }
    solve(s, traffic, state.waiting, jobs, s.pool, nullptr);
}

namespace {
// A transient spatial index lives for one owner-thread admission pass.
// Query all cells touched by the actual outline. Large or out-of-range
// shapes always take the exact fallback, never a truncated cell range.
struct BodyIndex {
    std::unordered_multimap<uint64_t, int> cells;
    std::vector<Shape> outlines;
    std::vector<int> oversized;

    template<class F>
    static bool visit(const Shape& shape, F f) {
        constexpr double cell = 16.;
        constexpr double bound = double(std::numeric_limits<int32_t>::max() - 1);
        if (shape.empty()) return false;
        double x0 = shape.front().x, x1 = x0, y0 = shape.front().y, y1 = y0;
        for (const auto& p : shape) {
            if (!std::isfinite(p.x) || !std::isfinite(p.y)) return false;
            x0 = std::min(x0, p.x);
            x1 = std::max(x1, p.x);
            y0 = std::min(y0, p.y);
            y1 = std::max(y1, p.y);
        }
        x0 = std::floor((x0 - POSITION_EPS) / cell);
        x1 = std::floor((x1 + POSITION_EPS) / cell);
        y0 = std::floor((y0 - POSITION_EPS) / cell);
        y1 = std::floor((y1 + POSITION_EPS) / cell);
        if (x0 < -bound || x1 > bound || y0 < -bound || y1 > bound ||
                (x1-x0+1) * (y1-y0+1) > 64) return false;
        for (int x = int(x0); x <= int(x1); ++x)
            for (int y = int(y0); y <= int(y1); ++y) f((uint64_t(uint32_t(x)) << 32) | uint32_t(y));
        return true;
    }

    void index(int i) {
        if (!visit(outlines[i], [&](uint64_t key) { cells.emplace(key, i); })) oversized.push_back(i);
    }
    void build(Sim& s, size_t requests) {
        cells.reserve((s.running.size() + requests) * 2);
        outlines.reserve(s.running.size() + requests);
        outlines.resize(s.running.size());
        s.pool.parallel_for(int(s.running.size()), [&](int i) {
            outlines[i] = s.vehBoundingPoly(s.running[i], 0);
        }, 128);
        for (int i = 0; i < int(outlines.size()); ++i) index(i);
    }
    bool clear(const Shape& body) const {
        auto overlaps = [&](int i) { return Sim::bodiesOverlap(body, outlines[i]); };
        bool found = false;
        if (!visit(body, [&](uint64_t key) {
                const auto range = cells.equal_range(key);
                for (auto it = range.first; !found && it != range.second; ++it) found = overlaps(it->second);
            })) {
            return std::none_of(outlines.begin(), outlines.end(),
                    [&](const Shape& other) { return Sim::bodiesOverlap(body, other); });
        }
        return !found && std::none_of(oversized.begin(), oversized.end(), overlaps);
    }
};

// The insertion model checks longitudinal and braking gaps. Also test
// the pose against bodies in other lanes or crossing the same junction.
bool clearPose(Sim& s, int v, int lane, double pos, const BodyIndex* index) {
    auto& k = s.kin[v];
    const auto& t = s.vt(v);
    k.lane = lane;
    k.pos = pos;
    k.backPos = pos - t.length;
    const auto front = s.vehPosition(v);
    const auto outline = s.vehBoundingPoly(v, 0);
    k.lane = -1;
    k.pos = k.backPos = 0;
    if (outline.empty() || !std::isfinite(front.x) || !std::isfinite(front.y)) return false;
    if (index) return index->clear(outline);
    for (int u : s.running) {
        if (Sim::bodiesOverlap(outline, s.vehBoundingPoly(u, 0))) return false;
    }
    return true;
}

bool reenterRoad(Sim& s, int v, LiveTrip& trip, const BodyIndex* index, Sim::ReentryRun& run) {
    auto& x = s.veh[v];
    const int from = s.curEdge(v), next = s.routeEdge(v, 1);
    const auto* lanes = next < 0 ? &s.net.edges[from].lanes : s.net.allowedLanes(from, next, x.vclass);
    if (!lanes) return false;
    const auto& t = s.vt(v);
    for (int lane : *lanes) {
        const auto& l = s.net.lanes[lane];
        if (!canFit(s, v, lane)) continue;
        if (next < 0 && x.arrivalLaneMode == AL_GIVEN && l.index != x.arrivalLane) continue;
        const double lo = t.length + POSITION_EPS;
        double hi = std::min(l.length - POSITION_EPS, next < 0 ? x.arrivalPos - POSITION_EPS : l.length);
        if (!x.stops.empty() && x.stops.front().routeIdx == 0) {
            const auto& stop = x.stops.front();
            if (lane != stop.lane) continue;
            hi = std::min(hi, stop.endPos - POSITION_EPS);
        }
        if (hi < lo) continue;
        double position = trip.position;
        if (l.z.empty() && l.lengthGeometryFactor > 0) {
            const double projected = geom::nearestOffsetToPoint2D(l.shape, trip.lastPosition, false);
            if (projected >= 0) position = l.interpolateGeometryPosToLanePos(projected);
        }
        const double preferred = std::clamp(position, lo, hi);
        for (int attempt = 0; attempt < 2; ++attempt) {
            if (attempt && preferred == lo) break;
            const double pos = attempt ? lo : preferred;
            if (!clearPose(s, v, lane, pos, index)) continue;
            x.bestLanes.clear();
            x.lastBestLanesEdge = x.lastBestLanesInternalLane = -1;
            if (!s.isInsertionSuccess(v, lane, 0, pos, false, false, &run)) continue;
            // The generic teleport path already registered its virtual
            // lane. A construction transfer had no lane until this point.
            for (int detector : s.laneLoops.at(lane)) occupyEditedLoop(s, detector, v);
            // Neither the construction jump nor a second departure belongs
            // in trip distance, demand counters or the device event heaps.
            x.routeLength -= pos;
            s.breakVehicleFrame(v);
            const auto& id = s.net.edges[from].id;
            if (!trip.interrupted.empty() && trip.interrupted != id) {
                trip.prefix.push_back(trip.interrupted);
                if (s.opt.routeExits) x.ex().exitTimes.push_back(trip.since);
            }
            trip.interrupted.clear();
            trip.downstream.clear();
            trip.origin = id;
            trip.offRoad = false;
            trip.reason.clear();
            trip.since = -1;
            trip.resumed = s.now;
            trip.junction.clear();
            if (s.opt.fcdEditEvents) s.writeTransferEvent(v, "reinserted", "road-work");
            else s.observeTransfer(v, "reinserted", "road-work");
            return true;
        }
    }
    return false;
}
}  // namespace

// A work-site placement can begin halfway along an extended detector.
// There is no preceding movement over its entry point. Use the whole
// footprint here, without changing ordinary SUMO movement notifications.
void occupyEditedLoop(Sim& s, int detector, int v) {
    auto& loop = s.loops.at(detector);
    const auto& ignored = s.veh[v].noRem;
    if (!s.detects(loop, v) || std::find(ignored.begin(), ignored.end(), loop.lane) != ignored.end() ||
            s.positionOnLane(v, loop.lane) < loop.pos || s.backPositionOnLane(v, loop.lane) > loop.endPos) return;
    if (std::none_of(loop.onDet.begin(), loop.onDet.end(), [v](const auto& r) { return r.first == v; }))
        loop.onDet.emplace_back(v, STEPS2TIME(s.now));
}

void reenterRoads(Sim& s, const std::vector<int>& arrivals, std::vector<int>& keep) {
    auto& state = *s.netUpdates;
    const size_t ready = std::count_if(arrivals.begin(), arrivals.end(),
                                      [&](int v) { return !state.waiting.count(v); });
    ThreadPool::Batch batch(s.pool, ready, s.opt.parallelMinVehicles, ThreadPool::T_OTHER);
    std::optional<BodyIndex> index;
    if (ready >= 8) index.emplace().build(s, ready);
    Sim::ReentryRun run;
    for (int v : arrivals) {
        auto& x = s.veh[v];
        auto& trip = state.live.trips.at(v);
        check(trip.offRoad, "missing road work hold for ", x.id);
        if (!state.waiting.count(v) && reenterRoad(s, v, trip, index ? &*index : nullptr, run)) {
            ++state.live.reinserted;
            state.live.relocationMeters += trip.lastPosition.distanceTo2D(s.vehPosition(v));
            s.running.push_back(v);
            if (index) {
                index->outlines.push_back(s.vehBoundingPoly(v, 0));
                index->index(int(index->outlines.size()) - 1);
            }
        } else {
            keep.push_back(v);
            x.waitingTime += DELTA_T;
            x.tripWaiting += TS;
            x.timeLoss += TS;
            if (!x.tripAmWaiting) { ++x.waitingCount; x.tripAmWaiting = true; }
            if (s.trackAccumulatedWaiting) s.passWaitingTime(x, true);
        }
    }
}

void validateLiveTraffic(const Sim& s) {
    if (!s.netUpdates || !s.netUpdates->live.enabled) {
        if (!s.rtIdentity.empty()) throw std::runtime_error("unexpected routing identities");
        return;
    }
    const auto& h = *s.netUpdates;
    const auto& live = h.live;
    if (live.programs.size() != s.net.tls.size()) throw std::runtime_error("invalid live signal definitions");
    if (!std::isfinite(live.relocationMeters) || live.relocationMeters < 0)
        throw std::runtime_error("invalid road work displacement");
    for (const auto& [id, stream] : live.retiredStreams)
        check(!s.net.laneIdx.count(id) && stream < OrderedRandom::streamCount, "invalid retired stream for ", id);
    if (s.rtIdentity.size() != s.net.edges.size() ||
        live.nextKey < 0 || size_t(live.nextKey) != s.rtIdentity.size() + live.retired.size())
        throw std::runtime_error("invalid number of routing identities");
    std::vector<char> seen(live.nextKey);
    auto mark = [&](int id) {
        if (size_t(id) >= seen.size() || seen[id]) throw std::runtime_error("invalid stable road identity");
        seen[id] = 1;
    };
    for (int key : s.rtIdentity) mark(key);
    for (const auto& [id, entry] : live.retired) {
        check(!s.net.edgeIdx.count(id), "retired road still present: ", id);
        mark(entry.key);
    }
    for (const auto& [slot, definition] : live.dormant) {
        check(size_t(slot) < s.routes.size() && s.routes[slot].empty() && !definition.second.empty() &&
              !s.routeIdx.count(definition.first), "bad reserved route ", definition.first);
    }
    std::set<int> away;
    for (int v : s.transfer) {
        if (size_t(v) >= s.veh.size()) throw std::runtime_error("invalid transfer slot");
        if (s.kin[v].lane < 0 && !away.insert(v).second) throw std::runtime_error("duplicate road work transfer");
    }
    long long held = 0;
    for (const auto& [v, trip] : live.trips) {
        if (size_t(v) >= s.veh.size()) throw std::runtime_error("invalid road work slot");
        const auto& x = s.veh[v];
        const bool waiting = h.waiting.count(v);
        check(trip.offRoad == bool(away.erase(v)) && (!trip.offRoad || x.status == VehStatus::TELEPORTING) &&
              std::isfinite(trip.position) && std::isfinite(trip.lastPosition.x) && std::isfinite(trip.lastPosition.y) &&
              (trip.reason.empty() == (!trip.offRoad && !waiting)) && trip.resumed >= -1 && trip.resumed <= s.now &&
              (trip.reason.empty() || (!trip.destination.empty() && trip.since >= 0 && trip.since <= s.now)),
              "bad road work hold for ", x.id);
        if (trip.offRoad) ++held;
        if (trip.offRoad && !waiting)
            check(!s.routes.at(x.route).empty() && x.routeIdx == 0, "missing reentry path for ", x.id);
        for (const auto& old : trip.history)
            check(old.position == -1 || size_t(old.position) < old.edges.size(), "invalid route occurrence for ", x.id);
    }
    for (const auto& [v, due] : h.waiting)
        if (due == TIME_MAX && !live.trips.count(v)) throw std::runtime_error("missing road work task");
    if (!away.empty() || live.reinserted < 0 || live.cancelled < 0 || live.displaced < held ||
            live.reinserted > live.displaced - held || live.displaced - held - live.reinserted != live.cancelled)
        throw std::runtime_error("inconsistent road work counts");
}
}  // namespace ps::updates
