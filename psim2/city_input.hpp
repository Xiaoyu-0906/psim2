// Batch demand for the in-process owner. Input is in simulation time.
// Each row is validated before admission. Routing, driving, waiting and
// passenger handling continue in the same Sim as file-based demand.
#pragma once
#include "../experimental/inprocess/psim2.h"
#include "departure.hpp"
#include "net_update.hpp"
#include <cmath>
#include <unordered_set>

namespace ps::city {
struct Catalog {
    uint64_t epoch = 0;
    size_t cars = 0, people = 0;
    std::unordered_set<std::string> ids;

    void sync(const Sim& s) {
        if (epoch != s.frameEpoch || cars > s.veh.size() || people > s.persons.size()) {
            ids.clear();
            epoch = s.frameEpoch;
            cars = people = 0;
        }
        while (cars < s.veh.size()) ids.insert(s.veh[cars++].id);
        while (people < s.persons.size()) ids.insert(s.persons[people++].id);
    }
};

struct InvalidTrip : std::runtime_error { using std::runtime_error::runtime_error; };

inline void demand(bool valid, const char* why) {
    if (!valid) throw InvalidTrip(why);
}
inline bool label(const char* id) {
    if (!id || !*id) return false;
    for (const unsigned char* c = reinterpret_cast<const unsigned char*>(id); *c; ++c)
        if (*c <= ' ' || *c == 127) return false;
    return true;
}

inline int resolve(const std::unordered_map<std::string, int>& ids, const char* name, const char* why) {
    demand(label(name), why);
    const auto found = ids.find(name);
    demand(found != ids.end(), why);
    return found->second;
}

inline int road(const Sim& s, const char* id) {
    const int edge = resolve(s.net.edgeIdx, id, "unknown-road");
    demand(s.net.edges.at(edge).isNormal(), "ordinary-road-required");
    return edge;
}

inline int platform(const Sim& s, const char* name) {
    const int i = resolve(s.busStopIdx, name, "unknown-stop");
    const auto& stop = s.busStops.at(i);
    demand(stop.category == 'B' && s.net.lanes.at(stop.lane).isNormal(), "passenger-stop-required");
    return i;
}

inline void position(const Sim& s, int edge, double value) {
    demand(value == -1 || (std::isfinite(value) && value >= 0 && value <= s.net.edges.at(edge).length),
           "position-outside-road");
}

// A service has a fixed sequence of roads and real stop occurrences.
// An ordinary road trip uses a private pair of endpoints, even if they
// also happen to be directly connected at the time of submission.
inline int vehicle(Sim& s, const psim2_trip& r, int type, Time depart) {
    const auto& t = s.types.at(type);
    const bool bus = r.kind == PSIM2_BUS;
    const bool train = r.kind == PSIM2_TRAIN;
    demand(!s.sublane && !s.hasRerouters() && t.vclass != VC_PEDESTRIAN && t.actionStepLength <= DELTA_T,
           "unsupported-vehicle");
    demand(train == isRailway(t.vclass), "wrong-rail-type");
    if (train) demand(!(s.netUpdates && s.netUpdates->live.enabled) && !s.haveJoinSplit, "fixed-rail-required");
    demand(!s.opt.weightsSeparateTurns, "separate-turn-weights");
    Veh x;
    x.id = r.id;
    x.vclass = t.vclass;
    x.depart = depart;
    // Reuse the file/TraCI parser. Forcing zero here changes the entire
    // departure wave, including a waiting passenger's boarding time.
    const char* lane = r.depart_lane ? r.depart_lane : "best";
    const char* speed = r.depart_speed ? r.depart_speed : "avg";
    demand(label(lane) && label(speed) && *lane != '-' && *speed != '-', "invalid-departure-mode");
    try {
        parseVehicleDefinitions(x, lane, speed, "base", "max", "current", "current");
    } catch (const std::runtime_error&) {
        throw InvalidTrip("invalid-departure-mode");
    }
    demand(x.departSpeed >= 0 && x.departSpeed <= t.maxSpeed, "invalid-departure-speed");
    x.speedFactor = s.opt.deterministicSpeedFactor ? t.speedFactorMean :
        sampleSpeedFactor(t, s.opt.seed, int(s.veh.size()), RP_SPEEDFACTOR);
    std::vector<int> path;
    if (bus || train) {
        demand((train || (t.vclass == VC_BUS && r.stop_count >= 2)) && label(r.line) && r.edge_count &&
               r.dwell_ms > 0 && r.dwell_ms <= TIME_MAX - depart,
               train ? "invalid-train-service" : "invalid-bus-service");
        demand(!r.origin && !r.destination, "service-uses-route");
        x.ex().line = r.line;
        for (size_t j = 0; j < r.edge_count; ++j) {
            const int e = road(s, r.edges[j]);
            if (train) demand(isRailway(s.rtPermOf(e)) && s.net.edges[e].bidi < 0, "dedicated-track-required");
            demand(s.net.edgeAllows(e, x.vclass) &&
                   (path.empty() || s.net.allowedLanes(path.back(), e, x.vclass)), "disconnected-service");
            path.push_back(e);
        }
        size_t index = 0;
        for (size_t j = 0; j < r.stop_count; ++j) {
            const int i = platform(s, r.stops[j]);
            const auto& b = s.busStops.at(i);
            const auto& lane = s.net.lanes.at(b.lane);
            demand(lane.allows(x.vclass), "service-cannot-use-stop");
            // The first visit may already be past the platform. Match
            // a later visit on a real loop, just as the route query did.
            const bool passed = index == 0 && path.front() == lane.edge &&
                b.endPos <= (r.origin_pos < 0 ? basePosition(s, path.front(), t) : r.origin_pos);
            if (passed) ++index;
            while (index < path.size() && (path[index] != lane.edge ||
                    (!x.stops.empty() && int(index) == x.stops.back().routeIdx &&
                     b.endPos <= x.stops.back().endPos))) ++index;
            demand(index < path.size(), passed ? "stop-before-departure" : "stop-outside-service");
            demand(index + 1 != path.size() || r.destination_pos < 0 || b.endPos <= r.destination_pos,
                   "stop-after-arrival");
            auto& stop = x.stops.emplace_back();
            stop.lane = b.lane;
            stop.busStop = i;
            stop.startPos = b.startPos;
            stop.endPos = b.endPos;
            stop.routeIdx = int(index);
            stop.duration = r.dwell_ms;
        }
    } else {
        demand(!r.edge_count && !r.stop_count && !r.line, "drive-uses-endpoints");
        path = {road(s, r.origin), road(s, r.destination)};
        demand(s.netUpdates && s.netUpdates->live.enabled, "activate-live-roads-first");
        x.forceReroute = x.routingDevice = true;
        x.reroutePeriod = TIME2STEPS(s.opt.reroutePeriod);
    }
    position(s, path.front(), r.origin_pos);
    position(s, path.back(), r.destination_pos);
    demand(x.departLane < int(s.net.edges.at(path.front()).lanes.size()), "invalid-departure-lane");
    // A fixed itinerary cannot wait for a departure repair like an OD.
    // Reject only this row, before reserving a route or a vehicle slot.
    if (bus || train) demand(mayDepartFrom(s.net, x, path.front()), "invalid-departure-lane");
    if (x.departSpeedMode == DS_GIVEN && x.departSpeed > 0) {
        double maximum = 0;
        const double top = std::min(t.maxSpeed, t.desiredMaxSpeed * x.speedFactor);
        for (int l : s.net.edges.at(path.front()).lanes) {
            if (x.departLane >= 0 && s.net.lanes[l].index != x.departLane) continue;
            maximum = std::max(maximum, s.laneSpeedFor(l, x.vclass, x.speedFactor, top));
        }
        demand(x.departSpeed <= maximum + SPEED_EPS, "departure-above-limit");
    }
    if (r.origin_pos >= 0) {
        x.departPosMode = DP_GIVEN;
        x.departPos = r.origin_pos;
    }
    if (r.destination_pos >= 0) {
        x.arrivalPosMode = AP_GIVEN;
        x.arrivalPosGiven = r.destination_pos;
    }
    if (!bus && !train) {
        s.enableClientRouting();
        s.rtActive = true;
        if (path.front() == path.back() && (r.destination_pos < 0 ||
                (r.origin_pos < 0 ? basePosition(s, path.front(), t) : r.origin_pos) <= r.destination_pos)) path.resize(1);
    }
    x.route = int(s.routes.size());
    s.routes.push_back(std::move(path));
    s.client.routeNames.resize(s.routes.size());
    const int v = s.addRuntimeVehicle(std::move(x), type);
    // initRailSignals already ran at network load. The first runtime
    // train must take the same BUILT path as a train read from a file.
    if (train) s.railActive = true;
    s.vehicleBuilt(v);
    if (!s.xmlLoads.empty()) ++s.xmlFlowLoaded;
    s.clientDepartures.push_back(v);
    return v;
}

// Pre-plan every foot leg before installing any actor. A failed exit
// walk must not leave a real passenger waiting for an incomplete trip.
inline PStage footLeg(const Sim& s, const Person& p, int from, double start, int to, double end, int stop = -1) {
    position(s, from, start);
    position(s, to, end);
    demand(getSidewalk(s.net, from) >= 0 && getSidewalk(s.net, to) >= 0, "missing-sidewalk");
    PStage walk;
    walk.kind = PStage::WALKING;
    walk.destination = to;
    walk.destinationStop = stop;
    walk.departPos = std::max(0., start);
    walk.arrivalPos = end < 0 ? .5 * s.net.edges[to].length : end;
    walk.hasArrivalPos = end >= 0 && stop < 0;
    const auto& type = s.types.at(p.type);
    PedRouter::Trip trip;
    trip.from = from;
    trip.to = to;
    trip.departPos = walk.departPos;
    trip.arrivalPos = walk.arrivalPos;
    trip.speed = std::min(type.maxSpeed, type.desiredMaxSpeed * p.speedFactor);
    demand(trip.speed > 0 && std::isfinite(trip.speed), "invalid-walking-speed");
    walk.route = s.pedRouter.compute(s.net, trip);
    demand(!walk.route.empty() && walk.route.front() == from && walk.route.back() == to, "no-walking-route");
    return walk;
}

// Prefer an entrance on the requested road, then a sidewalk on the
// platform road. A remote access must be unambiguous. Never infer a
// connection through the nearest track, carriageway or building wall.
inline int walkAccess(const Sim& s, int stop, int requested) {
    const auto& point = s.busStops.at(stop);
    int fallback = -1;
    bool several = false;
    for (const auto& access : point.accesses) {
        const int edge = s.net.lanes.at(access.lane).edge;
        if (getSidewalk(s.net, edge) < 0) continue;
        if (edge == requested) return edge;
        if (fallback >= 0 && edge != fallback) several = true;
        fallback = edge;
    }
    const int station = s.net.lanes.at(point.lane).edge;
    if (getSidewalk(s.net, station) >= 0) return station;
    demand(fallback >= 0, "missing-platform-access");
    demand(!several, "ambiguous-platform-access");
    return fallback;
}

inline int person(Sim& s, const psim2_trip& r, int type, Time depart) {
    const auto& t = s.types.at(type);
    demand(t.vclass == VC_PEDESTRIAN && s.preferenceLines.empty(), "pedestrian-type-required");
    demand(!r.edge_count && !r.depart_lane && !r.depart_speed, "person-uses-endpoints");
    Person p;
    const int pi = int(s.persons.size());
    p.id = r.id;
    p.type = type;
    p.depart = depart;
    p.speedFactor = s.opt.deterministicSpeedFactor ? t.speedFactorMean :
        sampleSpeedFactor(t, s.opt.seed, pi, RP_PERSON_SPEEDFACTOR);
    p.plan.reserve(4);
    auto& initial = p.plan.emplace_back();
    initial.kind = PStage::WAITING_FOR_DEPART;
    initial.until = depart;
    if (s.persons.empty()) s.preparePersonStorage();
    if (r.kind == PSIM2_RIDE) {
        demand(r.stop_count == 2 && label(r.line) && (r.origin || r.origin_pos == -1) &&
               (r.destination || r.destination_pos == -1), "ride-needs-line-and-two-stops");
        const int a = platform(s, r.stops[0]), b = platform(s, r.stops[1]);
        demand(a != b, "identical-stops");
        const auto& boarding = s.busStops.at(a);
        const auto& alighting = s.busStops.at(b);
        const int start = s.net.lanes.at(boarding.lane).edge;
        const int end = s.net.lanes.at(alighting.lane).edge;
        if (r.origin) {
            initial.destination = road(s, r.origin);
            initial.arrivalPos = std::max(0., r.origin_pos);
            const int entry = walkAccess(s, a, initial.destination);
            p.plan.push_back(footLeg(s, p, initial.destination, r.origin_pos, entry, s.stopAccessPos(a, entry), a));
        } else {
            // A zero-duration wait obtains an actual platform spot.
            initial.destination = start;
            initial.destinationStop = a;
            initial.arrivalPos = (boarding.startPos + boarding.endPos) * .5;
            auto& wait = p.plan.emplace_back();
            wait.kind = PStage::WAITING;
            wait.destination = start;
            wait.destinationStop = a;
            wait.arrivalPos = initial.arrivalPos;
            wait.duration = 0;
        }
        auto& ride = p.plan.emplace_back();
        ride.kind = PStage::DRIVING;
        ride.origin = start;
        ride.destination = end;
        ride.destinationStop = b;
        ride.arrivalPos = alighting.endPos;
        ride.lines.emplace_back(r.line);
        if (r.destination) {
            const int destination = road(s, r.destination);
            const int exit = walkAccess(s, b, destination);
            p.plan.push_back(footLeg(s, p, exit, s.stopAccessPos(b, exit), destination, r.destination_pos));
        }
    } else {
        demand(!r.stop_count && !r.line, "walk-uses-endpoints");
        initial.destination = road(s, r.origin);
        initial.arrivalPos = std::max(0., r.origin_pos);
        p.plan.push_back(footLeg(s, p, initial.destination, r.origin_pos, road(s, r.destination), r.destination_pos));
    }
    s.persons.push_back(std::move(p));
    s.personDepartPos.emplace_back("-");
    s.pedChanged.push_back(0);
    s.waiting4Departure[personDeadline(s.now, depart)].push_back(pi);
    if (s.xmlPersonSummary.file || s.xmlStatistics.file) ++s.personsLoaded;
    return pi;
}

inline std::string submit(Sim& s, Catalog& catalog, size_t count, const psim2_trip* input) {
    using updates::json;
    std::ostringstream out;
    out.exceptions(std::ios::failbit | std::ios::badbit);
    catalog.sync(s);
    const auto before = s.clientDepartures.size();
    out << "{\"revision\":" << s.net.version << ",\"timeMs\":" << s.now << ",\"epoch\":" << s.frameEpoch << ",\"rows\":[";
    for (size_t i = 0; i < count; ++i) {
        const auto& r = input[i];
        out << (i ? "," : "") << "{\"id\":" << json(r.id ? r.id : "");
        try {
            demand(label(r.id), "invalid-id");
            demand(!catalog.ids.count(r.id), "duplicate-id");
            demand(r.kind >= PSIM2_DRIVE && r.kind <= PSIM2_TRAIN, "unknown-kind");
            demand(r.depart_ms >= -1 && r.depart_ms <= TIME_MAX - DELTA_T, "invalid-departure");
            demand((r.edges || !r.edge_count) && (r.stops || !r.stop_count) &&
                    r.edge_count <= 65536 && r.stop_count <= 65536, "invalid-service-size");
            const int type = resolve(s.typeIdx, r.type, "unknown-type");
            const Time depart = std::max<Time>(s.now, r.depart_ms);
            const bool car = r.kind == PSIM2_DRIVE || r.kind == PSIM2_BUS || r.kind == PSIM2_TRAIN;
            const int slot = car ? vehicle(s, r, type, depart) : person(s, r, type, depart);
            catalog.ids.emplace(r.id);
            out << ",\"status\":\"accepted\",\"slot\":" << slot << ",\"departMs\":" << depart;
        } catch (const InvalidTrip& error) {
            out << ",\"status\":\"rejected\",\"reason\":" << json(error.what());
        }
        out << '}';
    }
    // Stable sort the new arrivals and merge once. Existing clients at
    // the same time keep precedence regardless of the size of this batch.
    auto& queue = s.clientDepartures;
    auto earlier = [&](int a, int b) { return s.veh[a].depart < s.veh[b].depart; };
    std::stable_sort(queue.begin() + before, queue.end(), earlier);
    std::inplace_merge(queue.begin(), queue.begin() + before, queue.end(), earlier);
    catalog.cars = s.veh.size();
    catalog.people = s.persons.size();
    out << "]}";
    return out.str();
}
}  // namespace ps::city
