// Timed vehicle stops. Adapted from Eclipse SUMO 1.28.0 libsumo/Vehicle.cpp,
// Helper.cpp, MSBaseVehicle::insertStop/replaceStop/setSkips and TraCIServer::wrapNextStopDataVector (EPL-2.0).
#include "traci.hpp"
#include "scene.hpp"
#include <iomanip>
#include <sstream>

namespace ps {
using wire::Error;
using wire::Reader;
using wire::Writer;

namespace {
void requireTimed(const Sim& s, const Stop& st) {
    if (st.parking || (st.busStop >= 0 && s.busStops[st.busStop].category != 'B') || st.parkingArea >= 0 || st.triggered || st.containerTriggered ||
        st.onDemand || st.jump >= 0 || st.speed != 0 || !st.split.empty() || !st.join.empty())
        throw Error("Only ordinary timed on-road stops are supported");
}

Time stopTime(double t) {
    if (t < 0 || t > 9e15) throw Error("Stop time outside the supported range");
    return TIME2STEPS(t);
}

int byteArgument(Reader& in) {
    in.type(tc::TYPE_BYTE);
    return in.byte();
}

void checkIndex(const Sim& s, const Veh& x, int i) {
    if (i < 0 || i >= (int)x.stops.size()) throw Error("Expected an upcoming stop index");
    requireTimed(s, x.stops[i]);
    if (x.stops[i].reached) throw Error("Stop has already been reached");
}

std::string formatTime(Time t) {
    if (t < 0) return "-1";
    std::ostringstream os;
    os << std::fixed << std::setprecision(t % 10 ? 3 : 2) << STEPS2TIME(t);
    return os.str();
}
// Flow members share input metadata. Copy it only for the vehicle whose
// schedule changed. Keep the original duration even as the timer counts down.
RouteFields& stopFields(Sim& s, Veh& x, Stop& st) {
    auto& index = x.ex().routeMetadata;
    auto& control = x.editControl();
    if (!control.privateStopFields) {
        auto fields = index < 0 ? RouteMetadata{} : s.routeMetadata.at(index);
        index = static_cast<int>(s.routeMetadata.size());
        s.routeMetadata.push_back(std::move(fields));
        control.privateStopFields = true;
    }
    auto& stops = s.routeMetadata.at(index).stops;
    if (st.sourceIndex < 0 || static_cast<size_t>(st.sourceIndex) >= stops.size()) {
        st.sourceIndex = static_cast<int>(stops.size());
        stops.emplace_back();
    }
    return stops.at(st.sourceIndex);
}

std::string positionText(double pos) {
    std::ostringstream out;
    out << std::setprecision(std::numeric_limits<double>::max_digits10) << pos;
    return out.str();
}

// MSBaseVehicle::setSkips disambiguates stops on repeated edges. A stop
// behind the preceding position already implies a later visit to that edge.
int outputIndex(const Sim& s, const Veh& x, int i) {
    const Stop& st = x.stops.at(i);
    if (x.status != VehStatus::RUNNING || st.routeIdx <= 0) return -1;
    const auto& history = x.exr().stopLog;
    const auto& route = s.routes[x.route];
    int first = x.departEdge;
    double pos = x.departPosActual;
    if (i > 0) {
        first = x.stops[i - 1].routeIdx;
        pos = x.stops[i - 1].endPos;
    } else if (!history.empty()) {
        first = history.back().routeIdx;
        pos = history.back().endPos;
    }
    if (first < 0 || first >= st.routeIdx) return -1;
    const int edge = route.at(st.routeIdx);
    if (route[first] == edge && pos > st.endPos) ++first;
    const int skips = std::count(route.begin() + first, route.begin() + st.routeIdx, edge);
    return skips ? static_cast<int>(history.size()) + i + skips : -1;
}

void recordStop(Sim& s, int v, int i) {
    if (!s.recordRoute(v)) return;
    Stop& st = s.veh[v].stops.at(i);
    auto& fields = stopFields(s, s.veh[v], st);
    fields.clear();
    if (st.busStop >= 0) {
        fields.emplace_back("busStop", s.busStops[st.busStop].id);
    } else {
        fields.emplace_back("lane", s.net.lanes[st.lane].id);
        fields.emplace_back("startPos", positionText(st.startPos));
        fields.emplace_back("endPos", positionText(st.endPos));
    }
    const int index = outputIndex(s, s.veh[v], i);
    if (index > 0) fields.emplace_back("index", std::to_string(index));
    if (st.arrival >= 0) fields.emplace_back("arrival", formatTime(st.arrival));
    fields.emplace_back("duration", formatTime(st.duration));
    if (st.until >= 0) fields.emplace_back("until", formatTime(st.until));
}

Error stopFailure(const Veh& x, bool replace, const std::string& why) {
    return Error(std::string(replace ? "Stop replacement" : "Stop insertion") +
                 " failed for vehicle '" + x.id + "' (" + why + ").");
}

Stop location(const Sim& s, const std::string& id, int flags, int lane, double pos, double start) {
    Stop st;
    if (flags == tc::STOP_BUS_STOP) {
        const auto found = s.busStopIdx.find(id);
        if (found == s.busStopIdx.end() || s.busStops[found->second].category != 'B')
            throw Error("The busStop '" + id + "' is not known");
        st.busStop = found->second;
        const auto& station = s.busStops[st.busStop];
        st.lane = station.lane;
        st.startPos = station.startPos;
        st.endPos = station.endPos;
    } else {
        if (flags) throw Error("Only timed lane and bus stops are supported");
        st.startPos = start == tc::INVALID_DOUBLE_VALUE ? std::max(0., pos - POSITION_EPS) : start;
        st.endPos = pos;
        if (st.startPos < 0) throw Error("Position on lane must not be negative.");
        if (pos < st.startPos) throw Error("End position on lane must be after start position.");
        const auto e = s.net.edgeIdx.find(id);
        if (e == s.net.edgeIdx.end()) throw Error("Edge '" + id + "' is not known.");
        const auto& lanes = s.net.edges[e->second].lanes;
        if (lane < 0 || lane >= static_cast<int>(lanes.size()))
            throw Error("No lane with index '" + std::to_string(lane) + "' on edge '" + id + "'.");
        st.lane = lanes[lane];
    }
    if (s.isInternal(st.lane) || st.endPos > s.net.lanes[st.lane].length)
        throw Error("Expected a position on a normal lane");
    return st;
}
// MSBaseVehicle::insertStop / replaceStop. Compute both legs before
// touching the vehicle. The next stop bounds the part that may change.
struct StopPlan {
    std::vector<int> edges;
    std::vector<Stop> stops;
};

StopPlan planStop(Sim& s, int v, int i, bool replace, bool teleport, Stop st, Sim::RouteWS& query) {
    const Veh& x = s.veh[v];
    const auto& route = s.routes[x.route];
    const bool pending = x.status == VehStatus::PENDING;
    const int next = i + (replace ? 1 : 0);
    const bool last = next == static_cast<int>(x.stops.size());
    const int target = s.net.lanes[st.lane].edge;
    const int current = x.routeIdx;
    const int origin = replace && !pending ? current + int(s.isInternal(s.kin[v].lane)) : s.rerouteOriginIdx(v);
    const int first = i ? x.stops[i-1].routeIdx : origin;
    const int end = last ? static_cast<int>(route.size()) - 1 : x.stops[next].routeIdx;
    if (first < current || end < first || end >= static_cast<int>(route.size()) ||
        x.departEdge || x.exr().fullRoute >= 0 || x.departTriggered)
        throw Error("Stop conflicts with the remaining route");
    const int from = route[first], to = route[end];
    const double startPos = i ? x.stops[i-1].endPos : (pending ? 0. : s.kin[v].pos);
    const double endPos = last ? x.arrivalPos : x.stops[next].endPos;
    const bool repeat = !replace && i && from == target && startPos == st.endPos;
    const bool destination = last && replace && x.stops[i].routeIdx == end;
    std::vector<int> before, after;
    if (teleport) before = {from, target};
    else if (!s.routeComputePos(from, startPos + (repeat ? POSITION_EPS : 0.), target, st.endPos, v, before, query))
        throw stopFailure(x, replace, "no route found from edge '" + s.net.edges[from].id +
                          "' to stop edge '" + s.net.edges[target].id + "'");
    if (!destination && !s.routeComputePos(target, st.endPos, to, endPos, v, after, query))
        throw stopFailure(x, replace, "no route found from stop edge '" + s.net.edges[target].id +
                          "' to edge '" + s.net.edges[to].id + "'");
    if (destination && x.arrivalLane >= static_cast<int>(s.net.edges[target].lanes.size()))
        throw Error("Invalid arrival lane for the new stop destination");
    StopPlan plan;
    plan.edges.assign(route.begin() + current, route.begin() + first);
    plan.edges.insert(plan.edges.end(), before.begin(), before.end());
    st.routeIdx = current + static_cast<int>(plan.edges.size()) - 1;
    if (!destination) {
        plan.edges.insert(plan.edges.end(), after.begin() + 1, after.end());
        plan.edges.insert(plan.edges.end(), route.begin() + end + 1, route.end());
    }
    const int shift = current + static_cast<int>(plan.edges.size()) - static_cast<int>(route.size());
    plan.stops.assign(x.stops.begin(), x.stops.begin() + i);
    // MSBaseVehicle::insertJump is used by replacement only. Insertion
    // leaves an ordinary route gap, subject to the disconnected timeout.
    if (replace && teleport) {
        Stop jump;
        for (int lane : s.net.edges[from].lanes) {
            if (s.net.lanes[lane].allows(x.vclass)) {
                jump.lane = lane;
                break;
            }
        }
        if (jump.lane < 0) throw stopFailure(x, true, "unable to replace stop with teleporting");
        jump.routeIdx = first;
        jump.jumpWaypoint = true;
        jump.endPos = s.net.lanes[jump.lane].length;
        jump.duration = -1;
        jump.speed = 1000;
        jump.jump = 0;
        plan.stops.push_back(std::move(jump));
    }
    plan.stops.push_back(std::move(st));
    for (auto it = x.stops.begin() + next; it != x.stops.end(); ++it) {
        plan.stops.push_back(*it);
        plan.stops.back().routeIdx += shift;
    }
    return plan;
}
}  // namespace

// @traci vehicle getStops getNextStops
Writer TraciSession::getStops(int v, bool full, int limit) const {
    if (limit < 0) throw Error("Past stops are unavailable");
    const auto& stops = s.veh[v].stops;
    int n = static_cast<int>(stops.size());
    if (limit) n = std::min(n, limit);
    Writer w;
    // The official client uses the separate stop count for both layouts.
    w.compound(1 + 4 * n);
    w.typedInt(n);
    auto time = [&](Time t) { w.typedDouble(t < 0 ? tc::INVALID_DOUBLE_VALUE : STEPS2TIME(t)); };
    for (int i = 0; i < n; ++i) {
        const Stop& st = stops[i];
        if (!st.jumpWaypoint) requireTimed(s, st);
        w.typedString(st.jumpWaypoint ? "" : s.net.lanes[st.lane].id);
        w.typedDouble(st.endPos);
        const int flags = st.busStop < 0 ? 0 : tc::STOP_BUS_STOP;
        w.typedString(st.busStop < 0 ? "" : s.busStops[st.busStop].id);
        w.typedInt(full ? flags : 2 * flags + (st.started >= 0));
        w.typedDouble(STEPS2TIME(st.duration));
        time(st.until);
        if (full) {
            w.typedDouble(st.startPos);
            time(st.arrival);
            time(st.started);
            time(-1);
            w.typedString(st.split);
            w.typedString(st.join);
            w.typedString("");
            w.typedString(st.tripId);
            w.typedString("");
            w.typedDouble(st.speed);
        }
    }
    return w;
}

// @traci vehicle getStopParameter
Writer TraciSession::getStopParameter(int v, Reader& in) const {
    in.compound(3);
    const int i = in.typedInt();
    const auto key = in.typedString();
    if (byteArgument(in)) throw Error("Custom stop parameters are unavailable");
    checkIndex(s, s.veh[v], i);
    const Stop& st = s.veh[v].stops[i];
    Writer w;
    if (key == "duration") w.typedString(formatTime(st.duration));
    else if (key == "until") w.typedString(formatTime(st.until));
    else if (key == "arrival") w.typedString(formatTime(st.arrival));
    else if (key == "edge") w.typedString(s.net.edges[s.net.lanes[st.lane].edge].id);
    else if (key == "lane") w.typedString(std::to_string(s.net.lanes[st.lane].index));
    else if (key == "busStop" || key == "trainStop") w.typedString(st.busStop < 0 ? "" : s.busStops[st.busStop].id);
    else if (key == "startPos" || key == "endPos") {
        std::ostringstream os;
        os << std::fixed << std::setprecision(sumoPrecision()) << (key == "startPos" ? st.startPos : st.endPos);
        w.typedString(os.str());
    }
    else throw Error("Unsupported stop parameter '" + key + "'");
    return w;
}

// @traci vehicle setStopParameter
void TraciSession::setStopParameter(int v, Reader& in) {
    in.compound(4);
    const int i = in.typedInt();
    const auto key = in.typedString(), value = in.typedString();
    if (byteArgument(in)) throw Error("Custom stop parameters are unavailable");
    in.end();
    checkIndex(s, s.veh[v], i);
    Stop& st = s.veh[v].stops[i];
    double sec;
    try {
        sec = sceneNumber(value);
    } catch (const std::runtime_error& e) {
        throw Error(e.what());
    }
    if (key == "startPos" && st.busStop < 0 && sec >= 0 && sec <= st.endPos) st.startPos = sec;
    else if (key == "duration") st.duration = stopTime(sec);
    else if (key == "until") st.until = stopTime(sec);
    else if (key == "arrival") st.arrival = stopTime(sec);
    else throw Error("Unsupported stop parameter '" + key + "'");
    if (s.recordRoute(v)) {
        auto& fields = stopFields(s, s.veh[v], st);
        if (fields.empty()) {
            recordStop(s, v, i);
            return;
        }
        auto attr = std::find_if(fields.begin(), fields.end(), [&](const auto& kv) { return kv.first == key; });
        if (attr != fields.end()) attr->second = value;
        else fields.emplace_back(key, value);
    }
}

// @traci vehicle insertStop replaceStop
void TraciSession::setStop(int v, int var, Reader& in) {
    const bool indexed = var != tc::CMD_STOP;
    const bool replace = var == tc::CMD_REPLACE_STOP;
    in.compound(indexed ? 9 : 7);
    const auto id = in.typedString();
    const double pos = in.typedDouble();
    const int lane = byteArgument(in);
    const double duration = in.typedDouble();
    const int flags = indexed ? in.typedInt() : byteArgument(in);
    const double start = in.typedDouble(), until = in.typedDouble();
    const int i = indexed ? in.typedInt() : 0;
    const int teleport = indexed ? byteArgument(in) : 0;
    in.end();

    Veh& x = s.veh[v];
    const bool remove = replace && id.empty();
    Stop st;
    if (!remove) st = location(s, id, flags, lane, pos, start);
    const int n = static_cast<int>(x.stops.size());
    if (i < 0 || i > n || (replace && i == n)) {
        const auto reason = remove ? "invalid nextStopIndex" : "invalid nextStopIndex " +
            std::to_string(i) + " for " + std::to_string(n) + " remaining stops";
        throw stopFailure(x, replace, reason);
    }
    if (indexed && !remove && i == 0 && s.isStopped(v))
        throw stopFailure(x, replace, replace ? "cannot replace reached stop" :
                                                "cannot insert stop before the currently reached stop");
    if (isRailway(x.vclass) && (x.status != VehStatus::RUNNING || teleport != 1 || st.busStop < 0))
        throw Error("Rail stop edits require a running train, a named station and teleport=1");
    if (teleport > 1 || (remove && teleport) || s.sublane)
        throw Error("Expected a timed road stop or a simple stop removal");
    for (const Stop& other : x.stops) {
        requireTimed(s, other);
        if (other.reached && (!indexed || i == 0 || &other != &x.stops.front()))
            throw Error("Cannot edit the currently reached stop");
    }
    if (remove) {
        x.stops.erase(x.stops.begin() + i);
    } else {
        const auto& l = s.net.lanes[st.lane];
        if (!l.allows(x.vclass)) throw stopFailure(x, replace, "disallowed stop lane '" + l.id + "'");
        if (replace) st.sourceIndex = x.stops[i].sourceIndex;
        st.duration = duration == tc::INVALID_DOUBLE_VALUE ? TIME_MAX : stopTime(duration);
        if (until != tc::INVALID_DOUBLE_VALUE) st.until = stopTime(until);
        if (!indexed && n) {
            // MSBaseVehicle::addTraciStop updates the live timer. The route
            // output keeps the duration recorded when the stop was created.
            auto it = std::find_if(x.stops.begin(), x.stops.end(), [&](const Stop& other) {
                return other.lane == st.lane && std::abs(other.endPos - st.endPos) < POSITION_EPS;
            });
            if (it == x.stops.end()) throw Error("Use insertStop to add another stop");
            if (st.duration == 0 && st.until < 0) {
                x.stops.erase(it);
                if (x.status == VehStatus::RUNNING) s.updateBestLanes(v, true);
            } else {
                if (it->until != st.until) throw Error("Use setStopParameter to change until");
                it->duration = st.duration;
            }
            return;
        }
        st.routeIdx = s.stopRouteIndex(x, s.kin[v].type, s.routes[x.route], st, i ? &x.stops[i-1] : nullptr);
        const bool same = replace && x.stops[i].lane == st.lane && x.stops[i].endPos == st.endPos;
        if (i && !replace && x.stops[i-1].routeIdx == st.routeIdx && x.stops[i-1].endPos == st.endPos) {
            const auto& route = s.routes[x.route];
            auto again = std::find(route.begin() + st.routeIdx + 1, route.end(), l.edge);
            st.routeIdx = again == route.end() ? -1 : static_cast<int>(again - route.begin());
        }
        const int origin = i ? x.stops[i-1].routeIdx : indexed ? s.rerouteOriginIdx(v) : x.routeIdx;
        const std::string context = "stop for vehicle '" + x.id + "' on lane '" + l.id + "'";
        if (!replace && !i && st.routeIdx == x.routeIdx && x.status == VehStatus::RUNNING) {
            const auto& k = s.kin[v];
            const bool instant = x.control() && !(x.control()->speedMode & VehicleControl::MAX_DECEL);
            const double gap = instant ? 0. : s.cfBrakeGap(v, k.speed, s.vt(v).decel, 0.);
            const bool passed = s.isInternal(k.lane) || k.pos > st.endPos + POSITION_EPS;
            if (passed || k.pos + gap > st.endPos + POSITION_EPS) {
                const auto& route = s.routes[x.route];
                const auto later = std::find(route.begin() + x.routeIdx + 1, route.end(), l.edge);
                if (later != route.end()) st.routeIdx = static_cast<int>(later - route.begin());
                else if (!indexed || origin == x.routeIdx)
                    throw Error(context + (passed ? " is not downstream the current route." : " is too close to brake."));
            }
        }
        const bool beyond = i < n && (x.stops[i].routeIdx < st.routeIdx ||
            (x.stops[i].routeIdx == st.routeIdx && x.stops[i].endPos < st.endPos));
        if (same && !teleport) {
            st.routeIdx = x.stops[i].routeIdx;
            x.stops[i] = std::move(st);
        } else if (!replace && !beyond && st.routeIdx >= origin) {
            x.stops.insert(x.stops.begin() + i, std::move(st));
        } else {
            if (!indexed) throw Error(context + " is not downstream the current route.");
            Sim::RouteWS query;
            prepareRouter(s, v, query);
            auto plan = planStop(s, v, i, replace, teleport, std::move(st), query);
            const int old = x.route;
            const bool pending = x.status == VehStatus::PENDING;
            makePrivateRoute(v);
            const size_t records = x.exr().replacedRoutes.size();
            if (!s.replaceRouteEdges(v, plan.edges, pending, x.routeIdx, true, -1, &plan.stops)) {
                if (old != x.route) { s.routes.pop_back(); routeNames.pop_back(); x.route = old; }
                throw Error("Unable to update stop route");
            }
            x.editControl().privateRoute = true;
            if (x.exr().replacedRoutes.size() > records)
                x.ex().replacedRoutes.back().reason = replace ? "traci:replaceStop" : "traci:insertStop";
            routeNames[x.route] = "!" + x.id + "!var#" + std::to_string(x.nReroutes);
            if (pending) s.resolveArrival(v);
        }
        if (replace && teleport && s.recordRoute(v)) {
            auto& jump = x.stops.at(i);
            stopFields(s, x, jump) = {{"edge", s.net.edges[s.net.lanes[jump.lane].edge].id},
                                      {"speed", positionText(jump.speed)}, {"jump", formatTime(jump.jump)}};
        }
        recordStop(s, v, i + (replace && teleport));
    }
    if (x.status == VehStatus::RUNNING) s.updateBestLanes(v, true);
}
}  // namespace ps
