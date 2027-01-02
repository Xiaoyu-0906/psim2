// Vehicle queries and controls adapted from Eclipse SUMO 1.28.0
// libsumo/Vehicle.cpp, MSVehicle::Influencer and MSBaseVehicle::addStops (EPL-2.0).
#include "traci.hpp"
#include "net_update.hpp"
#include "scene.hpp"

namespace ps {
using wire::Error;
using wire::Reader;
using wire::Writer;
namespace {
int signedByte(Reader& in) {
    in.type(tc::TYPE_BYTE);
    const int value = in.byte();
    return value < 128 ? value : value - 256;
}

Time endTime(Time now, double duration) {
    if (duration < 0 || duration > 9e15 || now > TIME_MAX - TIME2STEPS(duration))
        throw Error("Vehicle command duration outside supported range");
    return now + TIME2STEPS(duration);
}

std::vector<std::string> edgeNames(const Sim& s, const std::vector<int>& route) {
    std::vector<std::string> ids;
    ids.reserve(route.size());
    for (int e : route) ids.push_back(s.net.edges[e].id);
    return ids;
}

int routeLink(const Sim& s, int from, int to, SVCPermissions vc) {
    if (vc == 0) {
        for (int lane : s.net.edges[from].lanes)
            for (int i : s.net.lanes[lane].links)
                if (s.net.lanes[s.net.links[i].lane].edge == to) return i;
        return -1;
    }
    const auto* allowed = s.net.allowedLanes(from, to, vc);
    if (allowed && !allowed->empty()) {
        for (int i : s.net.lanes[allowed->front()].links) {
            if (s.net.lanes[s.net.links[i].lane].edge == to) return i;
        }
    }
    return -1;
}

// Both upcoming-link and signal queries walk the same best continuation.
// Never report the exit from an internal lane as a second junction.
struct Continuation {
    int lane;
    int view;
    double seen;
};

template<class Visit>
Continuation walkContinuation(const Sim& s, int v, Visit visit) {
    const Veh& x = s.veh[v];
    const Kin& k = s.kin[v];
    if (s.routes.at(x.route).empty()) return {-1, 1, 0};
    if (x.status != VehStatus::RUNNING)
        return {-1, 1, s.net.edges[s.curEdge(v)].length - k.pos};
    int lane = k.lane, view = 1;
    double seen = s.net.lanes[lane].length - k.pos;
    const auto& cont = s.bestContinuation(v);
    while (true) {
        const int i = s.succLinkSec(v, view, lane, cont);
        if (i < 0) break;
        if (!s.isInternal(lane)) visit(i, lane, seen);
        lane = s.net.links[i].viaOrLane();
        if (!s.isInternal(lane)) ++view;
        seen += s.net.lanes[lane].length;
    }
    return {lane, view, seen};
}

void nextSignals(Writer& w, const Sim& s, int v) {
    const Veh& x = s.veh[v];
    const auto& route = s.routes[x.route];
    std::vector<std::pair<int,double>> signals;
    auto cursor = walkContinuation(s, v, [&](int i, int, double distance) {
        if (s.net.links[i].tls >= 0) signals.emplace_back(i, distance);
    });
    double seen = cursor.seen;
    for (size_t j = x.routeIdx + cursor.view; j < route.size(); ++j) {
        const int i = routeLink(s, route[j - 1], route[j], x.vclass);
        if (i < 0) break;
        if (s.net.links[i].tls >= 0) signals.emplace_back(i, seen);
        seen += s.net.edges[route[j]].length + s.net.internalLengthsAfter(i);
    }
    w.compound(1 + 4 * static_cast<int>(signals.size()));
    w.typedInt(static_cast<int>(signals.size()));
    for (const auto& item : signals) {
        const Link& l = s.net.links[item.first];
        w.typedString(s.net.tls[l.tls].id);
        w.typedInt(l.tlIndex);
        w.typedDouble(item.second);
        w.byte(tc::TYPE_BYTE);
        w.byte(l.state);
    }
}

double drivingDistance(const Sim& s, int v, Reader& in) {
    in.compound(2);
    in.type(tc::POSITION_ROADMAP);
    const std::string id = in.string();
    const double pos = in.real();
    const int lane = in.byte();
    if (in.byte() != tc::REQUEST_DRIVINGDIST) throw Error("Only road driving distances are supported");
    const auto it = s.net.edgeIdx.find(id);
    if (it == s.net.edgeIdx.end()) throw Error("Unknown edge '" + id + "'");
    const Edge& target = s.net.edges[it->second];
    if (target.internal || lane >= (int)target.lanes.size() || pos < 0 || pos > s.net.lanes[target.lanes[lane]].length)
        throw Error("Expected a position on an ordinary route edge");
    const auto& x = s.veh[v];
    const auto& k = s.kin[v];
    if (x.status != VehStatus::RUNNING) return tc::INVALID_DOUBLE_VALUE;
    const auto& route = s.routes[x.route];
    double at = -k.pos;
    size_t i = x.routeIdx;
    int current = k.lane;
    while (s.isInternal(current)) {
        at += s.net.lanes[current].length;
        if (s.net.lanes[current].links.empty()) return tc::INVALID_DOUBLE_VALUE;
        current = s.net.links[s.net.lanes[current].links.front()].viaOrLane();
        if (!s.isInternal(current)) ++i;
    }
    for (; i < route.size(); ++i) {
        if (route[i] == it->second && at + pos >= 0) return at + pos;
        if (i + 1 == route.size()) break;
        const int link = routeLink(s, route[i], route[i + 1], x.vclass);
        if (link < 0) break;
        at += s.net.edges[route[i]].length + s.net.internalLengthsAfter(link);
    }
    return tc::INVALID_DOUBLE_VALUE;
}

// TraCI follows the selected links through the junction. Only foes with
// the same downstream target qualify as leaders (MSLane::getLeaderOnConsecutive).
std::pair<int,double> clientLeader(const Sim& s, int v, double distance) {
    const Kin& k = s.kin[v];
    const auto& here = s.lanes[k.lane];
    const auto it = std::find(here.vehs.begin(), here.vehs.end(), v);
    const double minGap = s.vt(v).minGap;
    if (it != here.vehs.end() && it + 1 != here.vehs.end()) {
        const int leader = *(it + 1);
        return {leader, s.backPositionOnLane(leader, k.lane) - k.pos - minGap};
    }
    double seen = s.net.lanes[k.lane].length - k.pos;
    if (seen > distance && !s.isInternal(k.lane)) return {-1, -1};
    if (!here.partials.empty()) {
        const int leader = here.partials.front();
        const double gap = s.backPositionOnLane(leader, k.lane) - k.pos - minGap;
        if (gap > 0) return {leader, gap};
    }
    int current = k.lane, view = 1;
    const auto& cont = s.bestContinuation(v);
    const auto& x = s.veh[v];
    std::vector<Sim::LinkLeader> leaders;
    do {
        int link = s.succLinkSec(v, view, current, cont);
        if (link < 0 && x.routeIdx + view < (int)s.routes[x.route].size()) {
            const auto& next = s.net.edges[s.routeEdge(v, view)].lanes;
            if (next.size() == 1) {
                for (int i : s.net.lanes[current].links)
                    if (s.net.links[i].lane == next.front()) { link = i; break; }
            }
        }
        if (link < 0) break;
        s.leaderInfo(link, v, seen, leaders, false);
        double closest = DMAX;
        std::pair<int,double> result{-1,-1};
        for (const auto& entry : leaders) {
            const int u = entry.veh;
            if (u < 0 || !(entry.flags & Sim::LL_SAME_TARGET) || !s.isLeader(v, link, u, entry.gap)) continue;
            const double score = entry.gap + s.cfBrakeGap(u, s.kin[u].speed, s.vt(u).decel, 0.);
            if (score < closest) {
                closest = score;
                result = {u, entry.gap < 0 ? std::max(seen - s.net.lanes[current].length, entry.distToCrossing) : entry.gap};
            }
        }
        if (result.first >= 0) return result;
        current = s.net.links[link].viaOrLane();
        const int leader = s.lastAnyVehicle(current);
        if (leader >= 0) return {leader, seen + s.backPositionOnLane(leader, current) - minGap};
        const double limit = s.laneVehMaxSpeed(current, v);
        if (limit < k.speed) distance = s.cfBrakeGap(v, limit);
        seen += s.net.lanes[current].length;
        if (!s.isInternal(current)) ++view;
    } while (seen <= distance || s.isInternal(current));
    return {-1, -1};
}

void checkParameter(const std::string& key) {
    for (const char* prefix : {"device.", "has.", "laneChangeModel.", "carFollowModel.", "junctionModel.", "parking."}) {
        if (key.rfind(prefix, 0) == 0) throw Error("Unsupported vehicle parameter '" + key + "'");
    }
}

void changeType(Sim& s, int v, int type) {
    const auto& t = s.types[type];
    const auto& previous = s.vt(v);
    if (s.sublane || t.vclass != previous.vclass || t.cfm != previous.cfm ||
        s.cfNeedsVars(t) || s.cfNeedsVars(previous) || t.length != previous.length ||
        t.minGap != previous.minGap || t.width != previous.width ||
        t.actionStepLength != previous.actionStepLength || t.startupDelay != previous.startupDelay)
        throw Error("Type change requires compatible vehicle geometry, class and car-following state");
    s.kin[v].type = type;
    if (s.veh[v].status == VehStatus::RUNNING) s.updateBestLanes(v, true);
    if (s.veh[v].status == VehStatus::RUNNING) s.vehicleDeparted(v);
}
}  // namespace

// libsumo Lane::getLinks, Vehicle::getNextLinks and TraCIServer::wrapConnectionVector.
// The read is step-local. A later graph publication can renumber links, so
// never cache indices across calls.
Writer TraciSession::getLinks(int lane, int vehicle) const {
    std::vector<std::pair<int,int>> links;  // link and speed reference lane
    if (vehicle < 0) {
        for (int i : s.net.lanes[lane].links) links.emplace_back(i, lane);
    } else if (s.veh[vehicle].status == VehStatus::RUNNING) {
        const auto end = walkContinuation(s, vehicle, [&](int i, int from, double) {
            links.emplace_back(i, from);
        });
        const auto& x = s.veh[vehicle];
        const auto& route = s.routes[x.route];
        // Beyond the best-lane horizon SUMO uses the first allowed source
        // lane and tests every matching turn at the last tracked lane speed.
        for (size_t j = x.routeIdx + end.view; j < route.size(); ++j) {
            const auto* allowed = s.net.allowedLanes(route[j-1], route[j], x.vclass);
            if (!allowed || allowed->empty()) break;
            for (int i : s.net.lanes[allowed->front()].links)
                if (s.net.lanes[s.net.links[i].lane].edge == route[j]) links.emplace_back(i, end.lane);
        }
    }
    static const VType defaults;
    const auto& type = vehicle < 0 ? defaults : s.vt(vehicle);
    const double impatience = vehicle < 0 ? defaults.impatience : s.impatience(vehicle);
    const Time waited = vehicle < 0 ? 0 : s.veh[vehicle].waitingTime;
    Writer result;
    auto flag = [&](bool value) { result.byte(tc::TYPE_UBYTE); result.byte(value); };
    result.compound(1 + 8 * int(links.size()));
    result.typedInt(int(links.size()));
    for (const auto& [i, from] : links) {
        const auto& link = s.net.links[i];
        const auto& to = s.net.lanes[link.lane];
        const double speed = std::min(s.net.lanes[from].speed, to.speed);
        result.typedString(to.id);
        result.typedString(link.via < 0 ? "" : s.net.lanes[link.via].id);
        flag(link.havePriority());
        flag(s.opened(i, s.now, speed, speed, type.length, impatience, type.decel, waited, vehicle));
        flag(s.hasApproachingFoe(i, s.now, s.now, 0, defaults.decel));
        result.typedString(std::string(1, link.state));
        result.typedString(std::string(1, link.dir));
        result.typedDouble(link.length);
    }
    return result;
}

// @traci vehicle getAcceleration getSpeedMode getLaneChangeMode getMaxSpeed getSpeedFactor getAccel getDecel getEmergencyDecel getTau getWidth
// @traci vehicle getRouteID getRoutingMode getStopState isStopped getRoute getRouteIndex getDistance getDrivingDistance getNextTLS getNextLinks getLeader getColor getParameter getParameterWithKey
Writer TraciSession::getVehicle(int v, int var, Reader* args) const {
    Writer w;
    const Veh& x = s.veh[v];
    const auto& k = s.kin[v];
    const bool on = x.status == VehStatus::RUNNING;
    const auto* c = x.control();
    auto input = [&]() -> Reader& {
        if (!args) throw Error("Vehicle query requires arguments");
        return *args;
    };
    switch (var) {
        case tc::VAR_ACCELERATION: w.typedDouble(on ? k.accel : tc::INVALID_DOUBLE_VALUE); break;
        case tc::VAR_SPEEDSETMODE: w.typedInt(c ? c->speedMode : 31); break;
        case tc::VAR_LANECHANGE_MODE: w.typedInt(c ? c->laneMode : 1621); break;
        case tc::VAR_MAXSPEED: w.typedDouble(s.vt(v).maxSpeed); break;
        case tc::VAR_SPEED_FACTOR: w.typedDouble(x.speedFactor); break;
        case tc::VAR_ACCEL: w.typedDouble(s.vt(v).accel); break;
        case tc::VAR_DECEL: w.typedDouble(s.vt(v).decel); break;
        case tc::VAR_EMERGENCY_DECEL: w.typedDouble(s.vt(v).emergencyDecel); break;
        case tc::VAR_TAU: w.typedDouble(s.vt(v).tau); break;
        case tc::VAR_WIDTH: w.typedDouble(s.vt(v).width); break;
        case tc::VAR_NEXT_STOPS: return getStops(v, false, 0);
        case tc::VAR_NEXT_STOPS2: return getStops(v, true, input().typedInt());
        case tc::VAR_STOP_PARAMETER: return getStopParameter(v, input());
        case tc::VAR_STOPSTATE:
            w.typedInt(s.isStopped(v) ? 1 + (x.stops.front().parking ? 2 : 0) +
                       (x.stops.front().triggered ? 4 : 0) + (x.stops.front().containerTriggered ? 8 : 0) +
                       (x.stops.front().busStop >= 0 ? 16 : 0) + (x.stops.front().parkingArea >= 0 ? 128 : 0) : 0);
            break;
        case tc::VAR_ROUTE_ID:
            w.typedString(size_t(x.route) >= routeNames.size() || routeNames[x.route].empty() ? "!" + x.id : routeNames[x.route]);
            break;
        case tc::VAR_ROUTING_MODE: w.typedInt(x.routingMode); break;
        case tc::VAR_EDGES: {
            auto names = edgeNames(s, s.routes[x.route]);
            if (const auto* trip = updates::liveTrip(s, v)) {
                if (!trip->reason.empty() && x.status == VehStatus::PENDING &&
                        !s.net.edgeIdx.count(trip->origin)) names.insert(names.begin(), trip->origin);
                if (!trip->interrupted.empty() && (names.empty() || names.front() != trip->interrupted))
                    names.insert(names.begin(), trip->interrupted);
                if (!trip->reason.empty() && !s.net.edgeIdx.count(trip->destination))
                    names.push_back(trip->destination);
                names.insert(names.begin(), trip->prefix.begin(), trip->prefix.end());
            }
            w.strings(names);
            break;
        }
        case tc::VAR_ROUTE_INDEX: {
            const auto* trip = updates::liveTrip(s, v);
            w.typedInt(x.departTime < 0 || (trip && trip->offRoad) ? tc::INVALID_INT_VALUE :
                       x.routeIdx + (trip ? int(trip->prefix.size()) : 0));
            break;
        }
        case tc::VAR_DISTANCE: w.typedDouble(x.departTime < 0 ? tc::INVALID_DOUBLE_VALUE : x.routeLength + k.pos); break;
        case tc::DISTANCE_REQUEST: w.typedDouble(drivingDistance(s, v, input())); break;
        case tc::VAR_NEXT_TLS: nextSignals(w, s, v); break;
        case tc::VAR_NEXT_LINKS: return getLinks(-1, v);
        case tc::VAR_LEADER: {
            double dist = input().typedDouble();
            if (dist < 0) throw Error("Negative leader search distance");
            if (dist == 0 && on) dist = s.cfBrakeGap(v, k.speed) + s.vt(v).minGap;
            auto leader = on ? clientLeader(s, v, dist) : std::make_pair(-1, -1.);
            w.compound(2);
            w.typedString(leader.first < 0 ? "" : s.veh[leader.first].id);
            w.typedDouble(leader.second);
            break;
        }
        case tc::VAR_COLOR:
            w.byte(tc::TYPE_COLOR);
            for (int channel : c ? c->color : VehicleControl{}.color) w.byte(channel);
            break;
        case tc::VAR_PARAMETER:
        case tc::VAR_PARAMETER_WITH_KEY: {
            const std::string key = input().typedString();
            checkParameter(key);
            if (var == tc::VAR_PARAMETER_WITH_KEY) { w.compound(2); w.typedString(key); }
            w.typedString(c && c->parameters.count(key) ? c->parameters.at(key) : "");
            break;
        }
        default: throw Error("Vehicle variable " + std::to_string(var) + " is not implemented by psim2");
    }
    return w;
}

namespace {
int edge(const Sim& s, const std::string& id) {
    const auto it = s.net.edgeIdx.find(id);
    if (it == s.net.edgeIdx.end() || s.net.edges[it->second].internal)
        throw Error("Expected a normal edge, got '" + id + "'");
    return it->second;
}

std::vector<int> readEdges(const Sim& s, Reader& in) {
    in.type(tc::TYPE_STRINGLIST);
    const int n = in.count();
    if (!n) throw Error("An empty route is not supported");
    std::vector<int> edges;
    for (int i = 0; i < n; ++i) edges.push_back(edge(s, in.string()));
    in.end();
    return edges;
}

void checkRoute(const Sim& s, const std::vector<int>& route, SVCPermissions vc) {
    if (route.empty()) throw Error("Expected a nonempty route");
    for (size_t i = 0; i < route.size(); ++i) {
        const auto& lanes = s.net.edges[route[i]].lanes;
        if (std::none_of(lanes.begin(), lanes.end(), [&](int l) { return s.net.lanes[l].allows(vc); }))
            throw Error("Vehicle class prohibited on route");
        if (i && routeLink(s, route[i-1], route[i], vc) < 0) throw Error("Disconnected route");
    }
}

int named(const std::unordered_map<std::string,int>& ids, const std::string& id) {
    const auto it = ids.find(id);
    if (it == ids.end()) throw Error("Unknown route or type '" + id + "'");
    return it->second;
}

// Resolve the stops on the named route before publishing a vehicle or replacing
// its path. File vehicles already got their stops when the demand was converted.
std::vector<Stop> namedStops(Sim& s, int route, const Veh& x, int type, int running = -1) {
    const auto it = s.routeStops.find(route);
    if (it == s.routeStops.end()) return {};
    Veh candidate;
    candidate.id = x.id;
    candidate.route = route;
    candidate.vclass = s.types[type].vclass;
    candidate.departPosMode = running < 0 ? x.departPosMode : DP_GIVEN;
    candidate.departPos = running < 0 ? x.departPos : s.kin[running].pos + s.cfBrakeGap(running, s.kin[running].speed);
    for (const auto& fields : it->second) {
        if (fields[2] == "unsupported")
            throw Error("Named routes require ordinary timed lane or edge stops");
        try {
            endTime(0, sceneNumber(fields[3]));
            if (fields[4] != "-") endTime(x.depart, sceneNumber(fields[4].substr(1)));
            s.addStop(candidate, type, fields, x.depart);
        } catch (const std::runtime_error& e) {
            throw Error(e.what());
        }
        const Stop& st = candidate.stops.back();
        const auto& lane = s.net.lanes[st.lane];
        if (lane.internal || !lane.allows(candidate.vclass) || st.startPos < 0 ||
            st.endPos < st.startPos || st.endPos > lane.length ||
            (running >= 0 && st.routeIdx == 0 && s.isInternal(s.kin[running].lane)))
            throw Error("Invalid stop on the named route");
    }
    return std::move(candidate.stops);
}

void checkId(const std::string& id) {
    if (id.empty() || id.find_first_of(" \r\n\t|\\\"'<> &") != std::string::npos)
        throw Error("Expected a nonempty identifier without whitespace or reserved characters");
}

void removeVehicle(Sim& s, int v) {
    Veh& x = s.veh[v];
    if (const auto* trip = updates::liveTrip(s, v); trip && trip->offRoad) {
        if (!x.exr().riders.empty() || !x.exr().cargo.empty())
            throw Error("Cannot cancel a displaced vehicle carrying passengers or cargo");
        s.transfer.erase(std::remove(s.transfer.begin(), s.transfer.end(), v), s.transfer.end());
        ++s.netUpdates->live.cancelled;
        s.observeTransfer(v, "cancelled", "road-work");
        x.status = VehStatus::REMOVED;
        x.arrivalTime = STEPS2TIME(s.now);
        x.arrivalPos = 0;
        s.writeTripinfo(v);
        s.releaseVehicle(v);
        return;
    }
    if (x.departTriggered || s.sublane || s.railActive || !s.persons.empty() ||
        (x.status != VehStatus::RUNNING && x.status != VehStatus::PENDING))
        throw Error("Can only remove active or pending ordinary road vehicles");
    auto erase = [v](std::vector<int>& ids) { ids.erase(std::remove(ids.begin(), ids.end(), v), ids.end()); };
    if (x.status == VehStatus::RUNNING) {
        if (s.isStopped(v)) {
            const auto& stop = x.stops.front();
            if (stop.parking || stop.parkingArea >= 0 || stop.triggered || stop.containerTriggered ||
                stop.jump >= 0 || stop.onDemand || stop.speed != 0 || !stop.join.empty() || !stop.split.empty())
                throw Error("Removal during a stop requires a timed on-road stop");
            // MSVehicle::leaveLane aborts the stop before writing the trip.
            // Publish the bay release here, outside the movement workers.
            std::vector<StopEvent> events;
            x.stopTime += TS;  // include the arrival step, as for an unfinished stop
            s.resumeFromStopping(v, events);
            for (const StopEvent& event : events) s.busStopLeave(event.busStop, event.veh);
            if (!s.opt.noWarnings && !s.opt.embedded)
                std::fprintf(stderr, "Warning: Vehicle '%s' aborts stop.\n", x.id.c_str());
        }
        s.removeFromNet(v, DWR_TELEPORT);
        auto& lane = s.lanes[s.kin[v].lane];
        erase(lane.vehs);
        lane.brutto -= s.vt(v).lengthWithGap();
        lane.netto -= s.vt(v).length;
        erase(s.running);
        s.rebuildPartials();
        x.arrivalTime = STEPS2TIME(s.now);
        x.arrivalPos = s.kin[v].pos;
        x.routeLength += x.arrivalPos;
        x.status = VehStatus::REMOVED;
        s.writeTripinfo(v);
    } else {
        erase(s.clientDepartures);
        erase(s.pending);
    }
    x.status = VehStatus::REMOVED;
    s.releaseVehicle(v);
}

}  // namespace

// @traci route add
void TraciSession::addRoute(const std::string& id, Reader& in) {
    checkId(id);
    if (s.routeIdx.count(id)) throw Error("Route already exists");
    if (s.netUpdates) for (const auto& it : s.netUpdates->live.dormant)
        if (it.second.first == id) throw Error("Route name reserved during road work");
    auto edges = readEdges(s, in);
    if (edges.size() != 2) checkRoute(s, edges, 0);
    s.routeIdx[id] = static_cast<int>(s.routes.size());
    s.routes.push_back(std::move(edges));
    routeNames.resize(s.routes.size());
    routeNames.back() = id;
}

// @traci vehicle add addFull addLegacy
void TraciSession::addVehicle(const std::string& id, Reader& in) {
    in.compound(14);
    Veh x;
    x.id = id;
    checkId(id);
    x.route = named(s.routeIdx, in.typedString());
    const int type = named(s.typeIdx, in.typedString());
    const std::string when = in.typedString();
    const auto dl = in.typedString(), dp = in.typedString(), ds = in.typedString();
    const auto al = in.typedString(), ap = in.typedString(), as = in.typedString();
    const auto from = in.typedString(), to = in.typedString(), line = in.typedString();
    const int capacity = in.typedInt(), persons = in.typedInt();
    in.end();
    const auto& t = s.types[type];
    if (!from.empty() || !to.empty() || !line.empty() || capacity || persons || !s.persons.empty() ||
        s.sublane || s.railActive || isRailway(t.vclass) || t.actionStepLength > DELTA_T)
        throw Error("Only ordinary road vehicles with explicit routes are supported");
    if (s.loadedVehicles.count(id) || std::any_of(s.veh.begin() + s.buildCursor, s.veh.begin() + s.fileVehicles,
            [&](const Veh& other) { return other.id == id; }))
        throw Error("Vehicle already exists");
    const auto& route = s.routes[x.route];
    // SUMO treats two disconnected endpoints as a trip. Keep the requested
    // definition visible until the normal pre-insertion routing event.
    const bool trip = route.size() == 2 && routeLink(s, route.front(), route.back(), t.vclass) < 0;
    if (!trip) checkRoute(s, route, t.vclass);
    else {
        checkRoute(s, {route.front()}, t.vclass);
        checkRoute(s, {route.back()}, t.vclass);
    }
    try {
        x.depart = when == "now" ? s.now : std::max(s.now, endTime(0, sceneNumber(when)));
        parseVehicleDefinitions(x, dl, ds, dp, ap, al, as);
    } catch (const std::runtime_error& e) {
        throw Error(e.what());
    }
    if (dl.empty() || al.empty() || x.departLane >= (int)s.net.edges[route.front()].lanes.size() ||
        x.arrivalLane >= (int)s.net.edges[route.back()].lanes.size() || x.departSpeed < 0 ||
        x.departSpeed > t.maxSpeed || dp == "stop" || dp == "splitFront" || dl.front() == '-' || al.front() == '-')
        throw Error("Invalid lane, speed or position for vehicle insertion");
    if (trip && s.routeStops.count(x.route)) throw Error("Cannot route a disconnected trip with stops");
    x.stops = namedStops(s, x.route, x, type);
    x.speedFactor = s.opt.deterministicSpeedFactor ? t.speedFactorMean :
        sampleSpeedFactor(t, s.opt.seed, static_cast<int>(s.veh.size()), RP_SPEEDFACTOR);
    if (trip || s.hasRerouters()) {
        if (trip) {
            s.enableClientRouting();
            x.forceReroute = x.routingDevice = s.rtActive = true;
        }
        x.editControl().privateRoute = true;
        routeNames.resize(s.routes.size() + 1);
        routeNames.back() = routeNames[x.route];
        x.route = static_cast<int>(s.routes.size());
        s.routes.push_back(route);
    }
    const int v = s.addRuntimeVehicle(std::move(x), type);
    s.vehicleBuilt(v);
    if (!s.xmlLoads.empty()) ++s.xmlFlowLoaded;
    auto& due = s.clientDepartures;
    due.insert(std::upper_bound(due.begin(), due.end(), v, [&](int a, int b) {
        return s.veh[a].depart < s.veh[b].depart;
    }), v);
}

void TraciSession::makePrivateRoute(int v) {
    Veh& x = s.veh[v];
    if (routeNames.size() < s.routes.size()) routeNames.resize(s.routes.size());
    if (x.control() && x.control()->privateRoute) return;
    updates::noteRoute(s, v);  // rollback may restore the old slot before the next scan
    const int old = x.route;
    x.route = static_cast<int>(s.routes.size());
    s.routes.push_back(s.routes[old]);
    routeNames.resize(s.routes.size());
    routeNames.back() = routeNames[old];
}

// MSBaseVehicle::getRouterTT selects the device router only for mode 1.
// Mode 4 uses MSNet::getTravelTime with any existing aggregated weights.
// Changing a mode via TraCI alone does not start measuring traffic.
void TraciSession::prepareRouter(Sim& sim, int v, Sim::RouteWS& query) {
    query.queryTime = STEPS2TIME(sim.now);
    query.staticEffort = sim.veh[v].routingMode != 1;
    if (!query.staticEffort) {
        sim.enableClientRouting();
        sim.routingInitWeights();
    } else if (sim.rtViaSucc.empty()) {
        sim.buildRoutingGraph();
    }
}

// @traci vehicle setRoute setRouteID changeTarget rerouteTraveltime
void TraciSession::changeRoute(int v, int var, Reader& in) {
    Veh& x = s.veh[v];
    const bool pending = x.status == VehStatus::PENDING;
    const bool compute = var == tc::CMD_CHANGETARGET || var == tc::CMD_REROUTE_TRAVELTIME;
    if ((!pending && x.status != VehStatus::RUNNING) || (!x.stops.empty() && (!compute || pending)) ||
        x.departTriggered || x.departEdge || x.exr().fullRoute >= 0 || isRailway(x.vclass))
        throw Error("Unsupported stops or partial route for this vehicle");
    std::vector<int> edges;
    std::vector<Stop> stops;
    std::string name;
    int target = -1;
    Sim::RouteWS query;
    if (var == tc::VAR_ROUTE_ID) {
        name = in.typedString();
        in.end();
        const int route = named(s.routeIdx, name);
        edges = s.routes[route];
        stops = namedStops(s, route, x, s.kin[v].type, pending ? -1 : v);
    } else if (var == tc::VAR_ROUTE) {
        edges = readEdges(s, in);
    } else {
        target = s.routes[x.route].back();
        if (var == tc::CMD_CHANGETARGET) target = edge(s, in.typedString());
        else in.compound(0);
        in.end();
        prepareRouter(s, v, query);
        if (pending && !s.routeCompute(s.curEdge(v), target, v, edges, query)) throw Error("No route to target");
    }
    if (!compute || pending) {
        checkRoute(s, edges, x.vclass);
        if (!pending && edges.front() != s.curEdge(v)) throw Error("The route must start on the current edge");
        if (pending && (x.departLane >= (int)s.net.edges[edges.front()].lanes.size() ||
                        x.arrivalLane >= (int)s.net.edges[edges.back()].lanes.size()))
            throw Error("Invalid departure or arrival lane on replacement route");
    }
    // Never replace a shared route or mutate the route domain's definitions.
    const int old = x.route;
    makePrivateRoute(v);
    const size_t records = x.exr().replacedRoutes.size();
    const int previous = x.nReroutes;
    const bool success = compute && !pending ? s.reroute(v, false, query, false, target, true)
                                            : s.replaceRouteEdges(v, edges, pending, x.routeIdx);
    if (!success) {
        if (x.route != old) { s.routes.pop_back(); routeNames.pop_back(); x.route = old; }
        if (query.timeOverflow) throw Error("Route travel and stop times exceed the supported time range");
        throw Error("Route conflicts with the current junction");
    }
    x.editControl().privateRoute = true;
    if (x.exr().replacedRoutes.size() > records) {
        x.ex().replacedRoutes.back().reason =
            var == tc::CMD_CHANGETARGET ? "traci:changeTarget" :
            var == tc::CMD_REROUTE_TRAVELTIME ? "traci:rerouteTraveltime" :
            var == tc::VAR_ROUTE_ID ? "traci:setRouteID" : "traci:setRoute";
    }
    if (!stops.empty()) {
        // replaceRouteEdges keeps the portion driven before the current edge.
        for (auto& st : stops) st.routeIdx += x.routeIdx;
        x.stops = std::move(stops);
        if (!pending) s.updateBestLanes(v, true);
    }
    if (pending) s.resolveArrival(v);
    if (s.netUpdates && s.netUpdates->live.enabled && s.netUpdates->waiting.erase(v)) {
        auto& trip = s.netUpdates->live.trips.at(v);
        if (!pending) trip.resumed = s.now;
        trip.reason.clear();
        trip.since = -1;
        trip.circulating = false;
    }
    if (!name.empty()) routeNames[x.route] = name;
    else if (x.nReroutes != previous) routeNames[x.route] = "!" + x.id + "!var#" + std::to_string(x.nReroutes);
}

// @traci vehicle setSpeed slowDown setAcceleration setSpeedMode setLaneChangeMode changeLane changeLaneRelative
// @traci vehicle moveTo setAccel setDecel setTau setEmergencyDecel
// @traci vehicle setType setMaxSpeed setSpeedFactor setColor setParameter remove setRoutingMode setStop resume
void TraciSession::setVehicle(int v, int var, Reader& in) {
    Veh& x = s.veh[v];
    const auto& k = s.kin[v];
    const auto* trip = updates::liveTrip(s, v);
    const bool cancel = var == tc::REMOVE;
    if (x.status != VehStatus::RUNNING && x.status != VehStatus::PENDING &&
            !(cancel && trip && trip->offRoad))
        throw Error("Vehicle is neither running nor awaiting departure");
    if (trip && !cancel && x.status == VehStatus::PENDING && !trip->reason.empty() &&
            (!s.net.edgeIdx.count(trip->origin) || !s.net.edgeIdx.count(trip->destination)))
        throw Error("Pending road work trip has an unavailable endpoint");
    switch (var) {
        case tc::VAR_SPEED:
        case tc::CMD_SLOWDOWN:
        case tc::VAR_ACCELERATION: {
            const bool constant = var == tc::VAR_SPEED;
            if (!constant) in.compound(2);
            const double value = in.typedDouble();
            const double duration = constant ? 0 : in.typedDouble();
            in.end();
            const Time end = constant ? TIME_MAX : endTime(s.now, duration);
            const double target = var == tc::VAR_ACCELERATION ? std::max(0., k.speed + duration * value) : value;
            if (!std::isfinite(target) || target > MAX_CLIENT_SPEED || (target < 0 && !(constant && target == -1)))
                throw Error("Invalid speed target");
            auto& c = x.editControl();
            c.speedBegin = s.now;
            c.speedEnd = target < 0 ? -1 : end;
            c.speedFrom = constant ? target : k.speed;
            c.speedTo = target;
            break;
        }
        case tc::VAR_SPEEDSETMODE: {
            const int mode = in.typedInt();
            in.end();
            if (mode < 0 || mode > 127) throw Error("Unsupported speed mode bits");
            x.editControl().speedMode = mode;
            break;
        }
        case tc::VAR_LANECHANGE_MODE: {
            const int mode = in.typedInt();
            in.end();
            if (s.sublane || mode < 0 || mode > 4095) throw Error("Unsupported lane change mode or model");
            x.editControl().laneMode = mode;
            break;
        }
        case tc::CMD_CHANGELANE: {
            const int n = in.compound();
            if ((n != 2 && n != 3) || s.sublane || k.lane < 0 || s.isInternal(k.lane))
                throw Error("Expected an active vehicle on a normal lane with instantaneous changes");
            int target = signedByte(in);
            const Time end = endTime(s.now, in.typedDouble());
            if (n == 3 && signedByte(in) != 1) throw Error("Expected a relative lane request");
            in.end();
            if (n == 3) {
                const int current = s.net.lanes[k.lane].index;
                // Vehicle::changeLaneRelative keeps the previous lane request active.
                if (current + target < 0) {
                    if (!s.opt.noWarnings && !s.opt.embedded)
                        std::fprintf(stderr, "Warning: Ignoring indexOffset %d for vehicle '%s' on laneIndex %d.\n",
                                     target, x.id.c_str(), current);
                    break;
                }
                target += current;
            }
            const auto& lanes = s.net.edges[s.curEdge(v)].lanes;
            if (target < 0 || target >= (int)lanes.size() || !s.net.lanes[lanes[target]].allows(x.vclass))
                throw Error("Target lane unavailable");
            auto& c = x.editControl();
            c.targetLane = target;
            c.laneEnd = end;
            break;
        }
        case tc::VAR_TYPE: {
            const int type = named(s.typeIdx, in.typedString());
            in.end();
            changeType(s, v, type);
            break;
        }
        case tc::VAR_MOVE_TO: {
            in.compound(3);
            const std::string lane = in.typedString();
            const double pos = in.typedDouble();
            const int reason = in.typedInt();
            in.end();
            // The same-lane path of Vehicle::moveTo changes position in place.
            // Preserve the ordering and footprint invariants of the lane lists.
            if (x.status != VehStatus::RUNNING || s.sublane || s.isInternal(k.lane) ||
                s.net.lanes[k.lane].id != lane || reason != tc::MOVE_AUTOMATIC ||
                k.nFurther() || pos < s.vt(v).length || pos > s.net.lanes[k.lane].length ||
                !x.stops.empty() || !s.lanes[k.lane].partials.empty() || !s.loopsOf(v, k.lane).empty())
                throw Error("moveTo requires a same-lane move on an ordinary lane without stops or loops");
            const auto& list = s.lanes[k.lane].vehs;
            const auto it = std::find(list.begin(), list.end(), v);
            if (it == list.end() ||
                (it != list.begin() && s.kin[*(it - 1)].pos + s.vt(*(it - 1)).minGap > pos - s.vt(v).length) ||
                (it + 1 != list.end() && pos + s.vt(v).minGap > s.backPositionOnLane(*(it + 1), k.lane)))
                throw Error("moveTo would change vehicle order or violate clearance");
            if (k.pos != pos) s.breakVehicleFrame(v);
            s.kin[v].pos = pos;
            s.kin[v].backPos = pos - s.vt(v).length;
            break;
        }
        case tc::VAR_ACCEL:
        case tc::VAR_DECEL:
        case tc::VAR_TAU:
        case tc::VAR_EMERGENCY_DECEL:
        case tc::VAR_MAXSPEED: {
            const double value = in.typedDouble();
            in.end();
            const bool inRange = var == tc::VAR_TAU ? value > 0 && value <= MAX_CLIENT_TAU
                : var == tc::VAR_MAXSPEED ? value >= MIN_CLIENT_SPEED && value <= MAX_CLIENT_SPEED
                : (value == 0 && var == tc::VAR_ACCEL) || (value >= MIN_CLIENT_ACCEL && value <= MAX_CLIENT_ACCEL);
            if (!inRange || !s.rtPref.empty() || isRailway(x.vclass) ||
                (var == tc::VAR_EMERGENCY_DECEL && value < s.vt(v).decel) ||
                (var == tc::VAR_DECEL && value > s.vt(v).emergencyDecel) ||
                (var != tc::VAR_MAXSPEED && s.cfNeedsVars(s.vt(v))))
                throw Error("Incompatible value or vehicle model for a private type override");
            auto& c = x.editControl();
            if (c.privateType != k.type) {
                VType t = s.vt(v);
                t.id += "@" + x.id;
                if (c.privateType < 0) {
                    c.privateType = static_cast<int>(s.types.size());
                    s.types.push_back(std::move(t));
                } else s.types[c.privateType] = std::move(t);
                s.kin[v].type = c.privateType;
            }
            VType& type = s.types[c.privateType];
            if (var == tc::VAR_ACCEL) type.accel = value;
            else if (var == tc::VAR_DECEL) type.decel = value;
            else if (var == tc::VAR_EMERGENCY_DECEL) type.emergencyDecel = value;
            else if (var == tc::VAR_TAU) type.tau = value;
            else type.maxSpeed = value;
            // Krauss and other models cache values derived from tau and decel.
            s.initCarFollowModel(type);
            if (x.status == VehStatus::RUNNING) s.vehicleDeparted(v);
            break;
        }
        case tc::VAR_SPEED_FACTOR: {
            const double value = in.typedDouble();
            in.end();
            // SUMO clients use zero to stop and a positive factor to resume.
            // Before insertion departSpeed="limit" still divides by the factor.
            if (value == 0 ? x.status != VehStatus::RUNNING :
                value < MIN_CLIENT_SPEED_FACTOR || value > MAX_CLIENT_SPEED_FACTOR)
                throw Error("Expected a speed factor from 0.01 to 1000, or zero for a running vehicle");
            x.speedFactor = value;
            x.speedFactorGiven = true;
            if (x.status == VehStatus::RUNNING) s.vehicleDeparted(v);
            break;
        }
        case tc::VAR_COLOR: {
            in.type(tc::TYPE_COLOR);
            std::array<int,4> color;
            for (int& channel : color) channel = in.byte();
            in.end();
            x.editControl().color = color;
            break;
        }
        case tc::VAR_PARAMETER: {
            in.compound(2);
            const auto key = in.typedString(), value = in.typedString();
            in.end();
            checkParameter(key);
            x.editControl().parameters[key] = value;
            break;
        }
        case tc::VAR_ROUTING_MODE: {
            const int mode = in.typedInt();
            in.end();
            if (mode != 0 && mode != 1 && mode != 4 && mode != 8) throw Error("Unsupported routing mode");
            x.routingMode = static_cast<int8_t>(mode);
            break;
        }
        case tc::VAR_ROUTE_ID:
        case tc::VAR_ROUTE:
        case tc::CMD_CHANGETARGET:
        case tc::CMD_REROUTE_TRAVELTIME: changeRoute(v, var, in); break;
        case tc::REMOVE:
            if (signedByte(in) != tc::REMOVE_VAPORIZED) throw Error("Only removal by vaporization is supported");
            in.end();
            removeVehicle(s, v);
            break;
        case tc::CMD_STOP:
        case tc::CMD_INSERT_STOP:
        case tc::CMD_REPLACE_STOP: setStop(v, var, in); break;
        case tc::VAR_STOP_PARAMETER: setStopParameter(v, in); break;
        case tc::CMD_RESUME: {
            in.compound(0);
            in.end();
            if (!s.isStopped(v) || x.stops.front().busStop >= 0 || x.stops.front().parking ||
                x.stops.front().triggered || x.stops.front().containerTriggered || x.stops.front().jump >= 0)
                throw Error("Expected a vehicle at an ordinary timed stop");
            std::vector<StopEvent> events;
            s.resumeFromStopping(v, events);
            break;
        }
        default: throw Error("Vehicle command " + std::to_string(var) + " is not implemented by psim2");
    }
}
}  // namespace ps
