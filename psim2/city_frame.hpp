// Optional activity snapshot. The binary vehicle frame remains the
// compact position stream. This view adds route and person semantics.
#pragma once
#include "net_update.hpp"
#include "traci.hpp"
#include <iomanip>
#include <numeric>
#include <unordered_map>
#include <unordered_set>

namespace ps::city {
using updates::json;
inline void pose(std::ostream& out, const Sim& s, int edge, const Pos& xy, double angle,
                 double speed, double position, int lane = -1) {
    const auto& l = s.net.lanes.at(lane >= 0 ? lane : s.net.edges.at(edge).lanes.front());
    double z = 0, along = 0;
    l.elevationAtOffset(l.interpolateLanePosToGeometryPos(position), z, along);
    if (!std::isfinite(xy.x) || !std::isfinite(xy.y) || !std::isfinite(angle) ||
        !std::isfinite(position) || !std::isfinite(speed) || !std::isfinite(z))
        throw std::runtime_error("invalid mobility sample");
    out << ",\"pose\":{\"edge\":" << json(s.net.edges.at(edge).id)
        << ",\"x\":" << xy.x << ",\"y\":" << xy.y << ",\"z\":" << z << ",\"angle\":" << angle
        << ",\"speed\":" << speed << ",\"position\":" << position << '}';
}
inline void path(std::ostream& out, const Sim& s, const std::vector<int>& edges, int cursor) {
    out << ",\"routeIndex\":" << cursor << ",\"route\":[";
    for (size_t i = 0; i < edges.size(); ++i)
        out << (i ? "," : "") << json(s.net.edges.at(edges[i]).id);
    out << ']';
}
// These are observable turn and braking cues, not commands to a vehicle.
// Based on SUMO 1.28 MSVehicle::setBlinkerInformation and its brake-light
// criterion (DLR and contributors, EPL-2.0). Keep lane change priority.
struct Neighbours { int front = -1, rear = -1; };

inline void driving(std::ostream& out, const Sim& s, int v, Neighbours adjacent) {
    const auto& x = s.veh[v];
    const auto& k = s.kin[v];
    const auto& lane = s.net.lanes[k.lane];
    const auto& road = s.net.edges[lane.edge];
    const double distance = std::max(0., lane.length - k.pos);
    const int link = s.succLinkSec(v, 1, k.lane, s.bestContinuation(v));
    const double limit = s.laneVehMaxSpeed(k.lane, v);
    // An inserted car has a speed and route, but has not executed a
    // driving decision yet. SUMO publishes the first lamp state on move.
    const bool hasMoved = s.now - DELTA_T > TIME2STEPS(x.departTime);
    const int state = x.lc.ownState;
    const bool manoeuvre = !(state & LCA_SUBLANE) && (!(state & LCA_KEEPRIGHT) || !(state & LCA_BLOCKED));
    int direction = 0;
    if (manoeuvre && (state & LCA_WANTS_LANECHANGE)) direction = state & LCA_LEFT ? 1 : -1;
    else if (x.lc.isChangingLanes()) direction = x.lc.lcDirection;
    if (s.net.lefthand) direction = -direction;
    const char* cause = direction ? "lane-change" : "none";
    if (!direction && link >= 0 && distance < limit * 7.) {
        switch (s.net.links[link].dir) {
            case 'l': case 'L': case 't': direction = 1; break;
            case 'r': case 'R': case 'T': direction = -1; break;
            default: break;
        }
        if (direction) cause = "turn";
    }
    if (!hasMoved) {
        direction = 0;
        cause = "none";
    }
    const bool braking = !s.isStopped(v) && hasMoved &&
        (k.speed <= HALTING_SPEED || k.speed < x.prevSpeed - ACCEL2SPEED((.05 + .005 * x.prevSpeed) * x.prevSpeed));
    const Time timeout = TIME2STEPS(s.vt(v).timeToTeleport == -DMAX ?
                                    s.opt.timeToTeleport : s.vt(v).timeToTeleport);
    out << ",\"driving\":{\"previousSpeed\":" << x.prevSpeed << ",\"acceleration\":" << k.accel
        << ",\"speedLimit\":" << limit << ",\"lastStepDistance\":" << x.lastStepDist
        << ",\"waitingMs\":" << x.waitingTime << ",\"jamWaitingMs\":" << updates::jamWaiting(s, v)
        << ",\"timeLoss\":" << x.timeLoss
        << ",\"jamTimeoutMs\":" << timeout << ",\"teleports\":" << x.nTeleports
        << ",\"lampHints\":{\"left\":" << (direction > 0 ? "true" : "false")
        << ",\"right\":" << (direction < 0 ? "true" : "false")
        << ",\"brake\":" << (braking ? "true" : "false") << ",\"source\":" << json(cause) << '}';
    auto neighbour = [&](int u, bool ahead) {
        out << (ahead ? ",\"leader\":" : ",\"follower\":");
        if (u < 0) { out << "null"; return; }
        const int front = ahead ? u : v, rear = ahead ? v : u;
        const double gap = s.backPositionOnLane(front, k.lane) - s.kin[rear].pos;
        out << "{\"id\":" << json(s.veh[u].id) << ",\"speed\":" << s.kin[u].speed
            << ",\"gap\":" << gap << ",\"gapAfterMin\":" << gap - s.vt(rear).minGap << '}';
    };
    neighbour(adjacent.front, true);
    neighbour(adjacent.rear, false);
    out << ",\"junction\":{\"id\":" << json(road.to) << ",\"distance\":" << distance
        << ",\"inside\":" << (lane.internal ? "true" : "false");
    if (link >= 0) {
        const auto& l = s.net.links[link];
        out << ",\"toLane\":" << json(s.net.lanes.at(l.lane).id)
            << ",\"turn\":" << json(std::string(1, l.dir)) << ",\"state\":" << json(std::string(1, l.state))
            << ",\"priority\":" << (l.havePriority() ? "true" : "false")
            << ",\"hasFoes\":" << (l.hasFoes ? "true" : "false")
            << ",\"crossingFoe\":" << (l.havePedestrianCrossingFoe ? "true" : "false");
        if (l.via >= 0) out << ",\"viaLane\":" << json(s.net.lanes.at(l.via).id);
        if (l.tls >= 0)
            out << ",\"signal\":" << json(s.net.tls.at(l.tls).id) << ",\"group\":" << l.tlIndex;
        if (const auto* a = s.approachOf(link, v))
            out << ",\"request\":{\"willPass\":" << (a->willPass ? "true" : "false")
                << ",\"arrivalMs\":" << a->arrivalTime << ",\"arrivalSpeed\":" << a->arrivalSpeed << '}';
    }
    out << "}}";
}

inline void infrastructure(std::ostream& out, const Sim& s) {
    out << ",\"signals\":[";
    for (size_t i = 0; i < s.net.tls.size(); ++i) {
        const auto& def = s.net.tls[i];
        const auto& runtime = s.tlsRT.at(i);
        out << (i ? "," : "") << "{\"id\":" << json(def.id) << ",\"type\":" << json(def.type)
            << ",\"program\":" << json(def.programID);
        if (!def.phases.empty()) {
            out << ",\"phase\":" << runtime.step << ",\"nextSwitchMs\":" << runtime.reportedSwitch()
                << ",\"state\":" << json(def.phases.at(runtime.step).state);
        }
        out << ",\"movements\":[";
        bool comma = false;
        for (size_t g = 0; g < def.links.size(); ++g) for (int link : def.links[g]) {
            const auto& l = s.net.links.at(link);
            const auto& before = s.net.lanes.at(l.laneBefore);
            const auto& after = s.net.lanes.at(l.lane);
            out << (comma ? "," : "") << "{\"group\":" << g << ",\"from\":" << json(before.id)
                << ",\"to\":" << json(after.id) << ",\"state\":" << json(std::string(1, l.state))
                << ",\"turn\":" << json(std::string(1, l.dir))
                << ",\"crossing\":" << (before.crossing || after.crossing ? "true" : "false") << '}';
            comma = true;
        }
        out << "]}";
    }
    out << "],\"stops\":[";
    for (size_t i = 0; i < s.busStops.size(); ++i) {
        const auto& stop = s.busStops[i];
        out << (i ? "," : "") << "{\"id\":" << json(stop.id)
            << ",\"lane\":" << json(s.net.lanes.at(stop.lane).id)
            << ",\"start\":" << stop.startPos << ",\"end\":" << stop.endPos
            << ",\"waiting\":" << stop.numWaitingPersons << '}';
    }
    out << "],\"railSignals\":[";
    for (size_t i = 0; i < s.railSignals.size(); ++i) {
        const auto& signal = s.railSignals[i];
        out << (i ? "," : "") << "{\"id\":" << json(signal.id) << ",\"state\":" << json(signal.state)
            << ",\"movingBlock\":" << (signal.movingBlock ? "true" : "false") << '}';
    }
    out << "],\"occupiedRailRoutes\":[";
    bool comma = false;
    for (const auto& dw : s.driveWays) {
        if (!dw || dw->trains.empty()) continue;
        out << (comma ? "," : "") << "{\"id\":" << json(dw->id) << ",\"trains\":[";
        bool more = false;
        for (int v : dw->trains) {
            out << (more ? "," : "") << json(s.veh.at(v).id);
            more = true;
        }
        out << "],\"edges\":[";
        for (size_t j = 0; j < dw->route.size(); ++j)
            out << (j ? "," : "") << json(s.net.edges.at(dw->route[j]).id);
        out << "]}";
        comma = true;
    }
    out << ']';
}

inline std::string transfers(const Sim& s, uint64_t after) {
    std::ostringstream out;
    out.exceptions(std::ios::failbit | std::ios::badbit);
    const uint64_t first = s.transferSequence - std::min<uint64_t>(s.transferSequence, s.transferLog.size());
    const uint64_t start = std::max(after, first);
    out << "{\"epoch\":" << s.frameEpoch << ",\"latest\":" << s.transferSequence
        << ",\"missed\":" << start - after << ",\"events\":[";
    for (uint64_t i = start; i < s.transferSequence; ++i) {
        const auto& e = s.transferLog.at(i % s.transferLog.size());
        const char* limit = e.limit == 'r' ? "rail-deadlock" : e.limit == 'b' ? "bidirectional" :
                            e.limit == 'd' ? "disconnected" : "";
        out << (i == start ? "" : ",") << "{\"sequence\":" << i + 1 << ",\"timeMs\":" << e.at
            << ",\"revision\":" << e.revision << ",\"slot\":" << e.vehicle
            << ",\"id\":" << json(s.veh.at(e.vehicle).id) << ",\"event\":" << json(e.event)
            << ",\"reason\":" << json(e.reason) << ",\"timeoutKind\":" << json(limit)
            << ",\"waitingMs\":" << e.waiting << ",\"jump\":" << (e.jumping ? "true" : "false") << '}';
    }
    out << "]}";
    return out.str();
}

inline void vehicleRow(std::ostream& out, const Sim& s, int v, bool routes, const Neighbours* adjacent) {
    const auto& x = s.veh.at(v);
    const auto& k = s.kin.at(v);
    const auto* work = updates::liveTrip(s, v);
    const bool off = work && work->offRoad;
    const bool waiting = s.netUpdates && s.netUpdates->waiting.count(v);
    const bool running = x.status == VehStatus::RUNNING;
    const bool parking = x.status == VehStatus::PARKING;
    const bool pending = x.status == VehStatus::PENDING;
    const bool circling = running && work && work->circulating &&
                          size_t(x.routeIdx + 2) < s.routes.at(x.route).size();
    const char* state =
        x.status == VehStatus::ARRIVED ? "arrived" : x.status == VehStatus::REMOVED ? "removed" :
        off ? "relocating" : parking ? "parked" : x.status == VehStatus::TELEPORTING ? "teleporting" :
        circling ? "circulating" : waiting ? "waiting-road" :
        pending ? (x.depart <= s.now ? "queued" : "scheduled") :
        s.isStopped(v) ? "stopped" : k.speed < 0.1 ? "standing" : "driving";
    out << "{\"id\":" << json(x.id) << ",\"slot\":" << v << ",\"type\":" << json(s.vt(v).id)
        << ",\"state\":" << json(state) << ",\"segment\":" << s.frameSegments.at(v)
        << ",\"line\":" << json(x.exr().line) << ",\"passengers\":" << x.exr().riders.size()
        << ",\"reroutes\":" << x.nReroutes << ",\"requestedMs\":" << x.depart;
    if (x.departTime >= 0) out << ",\"departedMs\":" << TIME2STEPS(x.departTime);
    if (x.status == VehStatus::ARRIVED) out << ",\"arrivedMs\":" << TIME2STEPS(x.arrivalTime);
    if (work && !work->reason.empty())
        out << ",\"reason\":" << json(work->circulating && !circling ? "disconnected" : work->reason);
    if (running || parking) {
        const auto& lane = s.net.lanes.at(k.lane);
        const auto xy = s.visiblePosition(v);
        out << ",\"lane\":" << json(lane.id);
        pose(out, s, lane.edge, xy, traciVehicleAngle(s, v, &xy), k.speed, k.pos, k.lane);
        if (running && adjacent) driving(out, s, v, *adjacent);
    } else out << ",\"pose\":null";
    if (!x.stops.empty() && x.stops.front().busStop >= 0)
        out << ",\"nextStop\":" << json(s.busStops.at(x.stops.front().busStop).id);
    const auto& edges = s.routes.at(x.route);
    if (work && !work->reason.empty()) out << ",\"destination\":" << json(work->destination);
    else if (!edges.empty()) out << ",\"destination\":" << json(s.net.edges.at(edges.back()).id);
    if (routes) {
        path(out, s, edges, running || parking ? x.routeIdx : -1);
        out << ",\"history\":[";
        if (work) for (size_t i = 0; i < work->prefix.size(); ++i)
            out << (i ? "," : "") << json(work->prefix[i]);
        out << ']';
    }
    out << '}';
}

inline void personRow(std::ostream& out, const Sim& s, int pi, bool routes) {
    const auto& p = s.persons.at(pi);
    out << "{\"id\":" << json(p.id) << ",\"slot\":" << pi << ",\"type\":" << json(s.types.at(p.type).id)
        << ",\"stage\":" << p.step << ",\"requestedMs\":" << p.depart;
    if (!p.plan.empty() && size_t(p.plan.back().destination) < s.net.edges.size())
        out << ",\"finalDestination\":" << json(s.net.edges[p.plan.back().destination].id);
    else if (!p.plan.empty() && p.plan.back().waitingForPath() && s.netUpdates)
        out << ",\"finalDestination\":" << json(s.netUpdates->live.missingWalkGoals.at(pi));
    if (p.terminated || p.arrived) {
        out << ",\"state\":" << json(p.arrived ? "arrived" : "terminated") << ",\"pose\":null";
        if (p.arrivalTime >= 0) out << ",\"arrivedMs\":" << TIME2STEPS(p.arrivalTime);
        out << '}';
        return;
    }
    const auto& stage = p.plan.at(p.step);
    const bool ride = stage.kind == PStage::DRIVING;
    const bool riding = ride && stage.vehicle >= 0;
    const char* activity = !p.departed ? "scheduled" : riding ? "riding" : ride ? "waiting-transit" :
        stage.waitingForPath() ? "waiting-path" : stage.kind == PStage::WALKING ? "walking" :
        stage.kind == PStage::ACCESS ? "transferring" :
        stage.kind == PStage::TRIP ? "routing" : "waiting";
    out << ",\"state\":" << json(activity) << ",\"activity\":" << json(stage.actType);
    if (stage.destination >= 0 && size_t(stage.destination) < s.net.edges.size())
        out << ",\"destination\":" << json(s.net.edges[stage.destination].id);
    if (stage.waitingForPath()) {
        if (stage.destination >= 0) out << ",\"reason\":\"disconnected\"";
        else out << ",\"reason\":\"missing-destination\",\"destination\":"
                 << json(s.netUpdates->live.missingWalkGoals.at(pi));
    }
    if (stage.destinationStop >= 0) out << ",\"toStop\":" << json(s.busStops.at(stage.destinationStop).id);
    if (stage.originStop >= 0) out << ",\"fromStop\":" << json(s.busStops.at(stage.originStop).id);
    bool visible = p.departed && stage.kind != PStage::TRIP;
    if (ride) {
        out << ",\"lines\":[";
        for (size_t j = 0; j < stage.lines.size(); ++j) out << (j ? "," : "") << json(stage.lines[j]);
        out << ']';
    }
    if (riding) {
        const auto& x = s.veh.at(stage.vehicle);
        out << ",\"vehicle\":" << json(x.id) << ",\"line\":" << json(x.exr().line);
        visible = x.status == VehStatus::RUNNING || x.status == VehStatus::PARKING;
    }
    if (visible) {
        const auto pos = s.personPoint(pi);
        const int lane = riding ? s.kin.at(stage.vehicle).lane :
            stage.pstate >= 0 ? s.pstates.at(stage.pstate).lane :
            ride && stage.originStop >= 0 ? s.busStops.at(stage.originStop).lane : -1;
        if (lane >= 0) out << ",\"lane\":" << json(s.net.lanes.at(lane).id);
        pose(out, s, pos.edge, pos.xy, geom::naviDegree(pos.angle), pos.speed, pos.pos, lane);
    } else out << ",\"pose\":null";
    if (routes) {
        if (riding) {
            const auto& x = s.veh.at(stage.vehicle);
            path(out, s, s.routes.at(x.route), visible ? x.routeIdx : -1);
        } else path(out, s, stage.route, stage.route.empty() ? -1 : stage.routeStep);
    }
    out << '}';
}

struct Selection {
    const int* vehicles;
    size_t vehicleCount;
    const int* people;
    size_t personCount;
};

inline void checkSlots(const int* slots, size_t count, size_t limit) {
    std::unordered_set<int> unique;
    for (size_t i = 0; i < count; ++i)
        if (size_t(slots[i]) >= limit || !unique.insert(slots[i]).second)
            throw std::runtime_error("invalid or repeated activity slot");
}

inline std::vector<Neighbours> findNeighbours(const Sim& s, const std::vector<int>& cars, bool selected) {
    std::vector<Neighbours> neighbours(selected ? cars.size() : s.veh.size());
    auto visit = [](const LaneRT& lane, auto lookup) {
        const auto& members = lane.vehs;
        if (members.size() < 2) return;
        for (size_t i = 0; i < members.size(); ++i) {
            if (auto* pair = lookup(members[i])) {
                if (i) pair->rear = members[i - 1];
                if (i + 1 < members.size()) pair->front = members[i + 1];
            }
        }
    };
    if (!selected) {
        for (const auto& lane : s.lanes) visit(lane, [&](int v) { return &neighbours.at(v); });
    } else {
        // Visit each selected lane once. A leader can be outside the
        // camera window, so do not discard it when filtering the result.
        std::unordered_map<int, size_t> rows;
        std::unordered_set<int> lanes;
        for (size_t i = 0; i < cars.size(); ++i) {
            if (s.veh[cars[i]].status != VehStatus::RUNNING) continue;
            rows.emplace(cars[i], i);
            lanes.insert(s.kin[cars[i]].lane);
        }
        for (int l : lanes) visit(s.lanes.at(l), [&](int v) -> Neighbours* {
            const auto row = rows.find(v);
            return row == rows.end() ? nullptr : &neighbours[row->second];
        });
    }
    return neighbours;
}

inline std::string frame(const Sim& s, int flags, const Selection* select = nullptr) {
    std::ostringstream out;
    out.exceptions(std::ios::failbit | std::ios::badbit);
    out << std::setprecision(17) << "{\"timeMs\":" << s.now << ",\"revision\":" << s.net.version
        << ",\"epoch\":" << s.frameEpoch << ",\"vehicles\":[";
    const bool pending = select || (flags & 2), finished = select || (flags & 4);
    std::vector<int> cars;
    if (select) {
        checkSlots(select->vehicles, select->vehicleCount, s.veh.size());
        checkSlots(select->people, select->personCount, s.persons.size());
        if (select->vehicleCount) cars.assign(select->vehicles, select->vehicles + select->vehicleCount);
    } else if (finished) {
        cars.resize(s.veh.size());
        std::iota(cars.begin(), cars.end(), 0);
    } else {
        cars = s.running;
        cars.insert(cars.end(), s.transfer.begin(), s.transfer.end());
        if (pending) for (const auto& item : s.loadedVehicles)
            if (s.veh.at(item.second).status == VehStatus::PENDING) cars.push_back(item.second);
        std::sort(cars.begin(), cars.end());
    }
    std::vector<Neighbours> neighbours;
    if (flags & 8) neighbours = findNeighbours(s, cars, select != nullptr);
    bool comma = false;
    for (size_t i = 0; i < cars.size(); ++i) {
        const int v = cars[i];
        if (!pending && s.veh.at(v).status == VehStatus::PENDING) continue;
        if (comma) out << ',';
        vehicleRow(out, s, v, flags & 1, neighbours.empty() ? nullptr : &neighbours.at(select ? i : size_t(v)));
        comma = true;
    }
    out << "],\"people\":[";
    comma = false;
    const size_t count = select ? select->personCount : s.persons.size();
    for (size_t i = 0; i < count; ++i) {
        const int pi = select ? select->people[i] : int(i);
        const auto& p = s.persons[pi];
        if (select && p.container) throw std::runtime_error("expected a person slot");
        if (p.container || (!pending && !p.departed) || (!finished && (p.arrived || p.terminated))) continue;
        if (comma) out << ',';
        personRow(out, s, pi, flags & 1);
        comma = true;
    }
    out << ']';
    if (flags & 16) infrastructure(out, s);
    out << '}';
    return out.str();
}
}  // namespace ps::city
