// On-route vehicle stops. Adapted from Eclipse SUMO 1.28.0 libsumo/Vehicle.cpp,
// Helper.cpp and TraCIServer::wrapNextStopDataVector (EPL-2.0).
#include "traci.hpp"
#include "scene.hpp"
#include <iomanip>
#include <sstream>

namespace ps {
using wire::Error;
using wire::Reader;
using wire::Writer;

namespace {
void requireOrdinary(const Stop& st) {
    if (st.parking || st.busStop >= 0 || st.parkingArea >= 0 || st.triggered || st.containerTriggered ||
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

void checkIndex(const Veh& x, int i) {
    if (i < 0 || i >= (int)x.stops.size()) throw Error("Expected an upcoming stop index");
    requireOrdinary(x.stops[i]);
    if (x.stops[i].reached) throw Error("Stop has already been reached");
}

std::string formatTime(Time t) {
    if (t < 0) return "-1";
    std::ostringstream os;
    os << std::fixed << std::setprecision(t % 10 ? 3 : 2) << STEPS2TIME(t);
    return os.str();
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
        requireOrdinary(st);
        w.typedString(s.net.lanes[st.lane].id);
        w.typedDouble(st.endPos);
        w.typedString("");
        w.typedInt(full ? 0 : (st.started >= 0));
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
    checkIndex(s.veh[v], i);
    const Stop& st = s.veh[v].stops[i];
    Writer w;
    if (key == "duration") w.typedString(formatTime(st.duration));
    else if (key == "until") w.typedString(formatTime(st.until));
    else if (key == "arrival") w.typedString(formatTime(st.arrival));
    else if (key == "edge") w.typedString(s.net.edges[s.net.lanes[st.lane].edge].id);
    else if (key == "lane") w.typedString(std::to_string(s.net.lanes[st.lane].index));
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
    checkIndex(s.veh[v], i);
    Stop& st = s.veh[v].stops[i];
    double sec;
    try {
        sec = sceneNumber(value);
    } catch (const std::runtime_error& e) {
        throw Error(e.what());
    }
    const Time t = stopTime(sec);
    if (key == "duration") st.duration = t;
    else if (key == "until") st.until = t;
    else if (key == "arrival") st.arrival = t;
    else throw Error("Unsupported stop parameter '" + key + "'");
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
    if (flags || teleport || s.sublane || isRailway(x.vclass) || (!indexed && !x.stops.empty()) ||
        i < 0 || i > (int)x.stops.size() || (replace && i == (int)x.stops.size()))
        throw Error("Expected a valid on-route stop index without flags or teleport");
    for (const Stop& other : x.stops) {
        requireOrdinary(other);
        if (other.reached) throw Error("Cannot edit stops while stopped");
    }
    if (replace && id.empty()) {
        x.stops.erase(x.stops.begin() + i);
    } else {
        const auto e = s.net.edgeIdx.find(id);
        if (e == s.net.edgeIdx.end() || s.net.edges[e->second].internal ||
            lane >= (int)s.net.edges[e->second].lanes.size() || duration == tc::INVALID_DOUBLE_VALUE)
            throw Error("Expected an explicit duration and a normal lane");
        Stop st;
        st.lane = s.net.edges[e->second].lanes[lane];
        st.endPos = pos;
        st.startPos = start == tc::INVALID_DOUBLE_VALUE ? std::max(0., pos - POSITION_EPS) : start;
        const Lane& l = s.net.lanes[st.lane];
        if (st.startPos < 0 || pos < st.startPos || pos > l.length || !l.allows(x.vclass))
            throw Error("Invalid stop location");
        st.duration = stopTime(duration);
        if (until != tc::INVALID_DOUBLE_VALUE) st.until = stopTime(until);
        st.routeIdx = s.stopRouteIndex(x, s.kin[v].type, s.routes[x.route], st, i ? &x.stops[i-1] : nullptr);
        if (st.routeIdx < x.routeIdx || (x.status == VehStatus::RUNNING && st.routeIdx == x.routeIdx &&
            (s.isInternal(s.kin[v].lane) || pos < s.kin[v].pos + s.cfBrakeGap(v, s.kin[v].speed))))
            throw Error("Stop outside the remaining route or too close to brake");
        const int next = i + (replace ? 1 : 0);
        if (next < (int)x.stops.size() && (x.stops[next].routeIdx < st.routeIdx ||
            (x.stops[next].routeIdx == st.routeIdx && x.stops[next].endPos < pos)))
            throw Error("Stop would require a detour");
        if (!replace) {
            x.stops.insert(x.stops.begin() + i, std::move(st));
        } else if (x.stops[i].lane == st.lane && x.stops[i].endPos == pos) {
            x.stops[i] = std::move(st);
        } else {
            // MSBaseVehicle::replaceStop invalidates the stop iterator even
            // on an unchanged path, generating a new private route and ID.
            if (x.stops[i].routeIdx != st.routeIdx || x.exr().fullRoute >= 0 ||
                (x.status == VehStatus::RUNNING && s.isInternal(s.kin[v].lane)))
                throw Error("A replacement must stay on the same route edge");
            const int old = x.route;
            const bool pending = x.status == VehStatus::PENDING;
            const auto& route = s.routes[old];
            std::vector<int> edges(route.begin() + (pending ? 0 : x.routeIdx), route.end());
            makePrivateRoute(v);
            const size_t records = x.exr().replacedRoutes.size();
            Stop original = std::move(x.stops[i]);
            x.stops[i] = std::move(st);
            if (!s.replaceRouteEdges(v, edges, pending, x.routeIdx, true)) {
                x.stops[i] = std::move(original);
                if (old != x.route) { s.routes.pop_back(); routeNames.pop_back(); x.route = old; }
                throw Error("Unable to update stop route");
            }
            x.editControl().privateRoute = true;
            if (x.exr().replacedRoutes.size() > records)
                x.ex().replacedRoutes.back().reason = "traci:replaceStop";
            routeNames[x.route] = "!" + x.id + "!var#" + std::to_string(x.nReroutes);
        }
    }
    if (x.status == VehStatus::RUNNING) s.updateBestLanes(v, true);
}
}  // namespace ps
