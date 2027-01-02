// Demand: departure / arrival definitions of vehicles and flows, random flows
// generated with psim2's own counter-based random numbers.
// Semantics follow SUMO 1.28 (SUMOVehicleParameter, MSInsertionControl,
// MSBaseVehicle::calculateArrivalParams, MSLane::insertVehicle). The engines
// use different random streams, including for the same numeric seed.
//
// Scenario lines:
//   VEH id type route depart departLane departSpeed departPos arrivalPos [speedFactor|- [arrivalLane arrivalSpeed]]
//   FLOW id type route begin end exp|prob value number departLane departSpeed departPos arrivalPos arrivalLane arrivalSpeed [speedFactor]
//   STOP ...   (after a VEH: its stop; after a FLOW: a stop of every generated vehicle, until "D<x>" counts from
//               the vehicle's departure)
#include <cmath>
#include <sstream>
#include <stdexcept>

#include "model.hpp"

#include "scene.hpp"

namespace ps {

// normal distribution capped by resampling (Distribution_Parameterized::sample)
double sampleSpeedFactor(const VType& t, uint64_t seed, int v, uint64_t purpose) {
    if (t.speedFactorDev <= 0) {
        return t.speedFactorMean;
    }
    for (uint64_t i = 0; i < 1000; ++i) {
        const double u1 = std::max(rand01(seed, (uint64_t)v, 2 * i, purpose), 1e-300);
        const double u2 = rand01(seed, (uint64_t)v, 2 * i + 1, purpose);
        const double z = std::sqrt(-2.0 * std::log(u1)) * std::cos(2 * M_PI * u2);
        const double val = t.speedFactorMean + t.speedFactorDev * z;
        if (val >= t.speedFactorMin && val <= t.speedFactorMax) {
            return std::round(val * 10000.) / 10000.;  // gPrecisionRandom
        }
    }
    return t.speedFactorMean;
}

static int parseDepartLane(const std::string& s) {
    if (s == "free") return DL_FREE;
    if (s == "best") return DL_BEST;
    if (s == "first") return DL_FIRST;
    if (s == "best_prob") return DL_BEST_PROB;
    if (s == "random") return DL_RANDOM;
    if (s == "allowed") return DL_ALLOWED;
    return sceneInteger(s);
}

static void parseDepartSpeed(const std::string& s, int& mode, double& value) {
    value = 0;
    if (s == "max") mode = DS_MAX;
    else if (s == "desired") mode = DS_DESIRED;
    else if (s == "avg") mode = DS_AVG;
    else if (s == "random") mode = DS_RANDOM;
    else if (s == "speedLimit") mode = DS_LIMIT;
    else if (s == "last") mode = DS_LAST;
    else {
        mode = DS_GIVEN;
        value = sceneNumber(s);
    }
}

static void parseDepartPos(const std::string& s, int& mode, double& value) {
    value = 0;
    if (s == "base") mode = DP_BASE;
    else if (s == "random") mode = DP_RANDOM;
    else if (s == "random_free") mode = DP_RANDOM_FREE;
    else if (s == "free") mode = DP_FREE;
    else if (s == "last") mode = DP_LAST;
    else if (s == "stop") mode = DP_STOP;
    else if (s == "splitFront") mode = DP_SPLIT_FRONT;
    else {
        mode = DP_GIVEN;
        value = sceneNumber(s);
    }
}

static void parseArrivalPos(const std::string& s, int& mode, double& value) {
    value = 0;
    if (s == "max") mode = AP_MAX;
    else if (s == "random") mode = AP_RANDOM;
    else if (s == "center") mode = AP_CENTER;
    else {
        mode = AP_GIVEN;
        value = sceneNumber(s);
    }
}

static void parseArrivalLane(const std::string& s, int& mode, int& lane) {
    lane = -1;
    if (s == "current" || s == "-") mode = AL_CURRENT;
    else if (s == "random") mode = AL_RANDOM;
    else if (s == "first") mode = AL_FIRST;
    else {
        mode = AL_GIVEN;
        lane = sceneInteger(s);
    }
}

// fields shared by VEH and FLOW lines: departLane departSpeed departPos arrivalPos arrivalLane arrivalSpeed
// SUMOVehicleParameter::parseInsertionChecks (names separated by spaces or commas)
int parseInsertionChecks(const std::string& s) {
    static const std::pair<const char*, int> names[] = {
        {"none", IC_NONE}, {"collision", IC_COLLISION}, {"leaderGap", IC_LEADER_GAP}, {"followerGap", IC_FOLLOWER_GAP},
        {"junction", IC_JUNCTION}, {"stop", IC_STOP}, {"arrivalSpeed", IC_ARRIVAL_SPEED},
        {"oncomingTrain", IC_ONCOMING_TRAIN}, {"speedLimit", IC_SPEED_LIMIT}, {"pedestrian", IC_PEDESTRIAN},
        {"bidi", IC_BIDI}, {"laneChange", IC_LANECHANGE}, {"all", IC_ALL}};
    int r = 0;
    std::string cur;
    for (char c : s + " ") {
        if (c == ' ' || c == ',') {
            if (!cur.empty()) {
                bool found = false;
                for (const auto& n : names) {
                    if (cur == n.first) {
                        r |= n.second;
                        found = true;
                    }
                }
                if (!found) {
                    throw std::runtime_error("unknown insertion check " + cur);
                }
            }
            cur.clear();
        } else {
            cur += c;
        }
    }
    return r;
}

void parseVehicleDefinitions(Veh& x, const std::string& dl, const std::string& ds, const std::string& dp,
                             const std::string& ap, const std::string& al, const std::string& as) {
    x.departLane = parseDepartLane(dl);
    parseDepartSpeed(ds, x.departSpeedMode, x.departSpeed);
    parseDepartPos(dp, x.departPosMode, x.departPos);
    parseArrivalPos(ap, x.arrivalPosMode, x.arrivalPosGiven);
    parseArrivalLane(al, x.arrivalLaneMode, x.arrivalLane);
    x.arrivalSpeed = (as == "current" || as == "-") ? -1 : sceneNumber(as);
}

void Sim::addVehicle(Veh x, int type, const std::string& speedFactor) {
    // MSAbstractLaneChangeModel::build rejects an explicit LC2013 with sublanes.
    if (opt.lateralResolution > 0 && types[type].lcModel == 1) {
        throw std::runtime_error("Lane change model 'LC2013' is not compatible with sublane simulation");
    }
    x.vclass = types[type].vclass;
    const int v = (int)veh.size();
    if (speedFactor != "-") {
        x.speedFactorGiven = true;
        x.speedFactor = sceneNumber(speedFactor);
    } else if (opt.deterministicSpeedFactor) {
        x.speedFactor = types[type].speedFactorMean;
    } else if (replay && !replay->samples.empty()) {
        x.speedFactor = replay->samples.at(v).speed;
    } else if (replay) {
        const auto& t = types[type];
        x.speedFactor = replay->speedFactor(t.speedFactorMean, t.speedFactorDev, t.speedFactorMin, t.speedFactorMax);
    } else {
        x.speedFactor = sampleSpeedFactor(types[type], opt.seed, v, RP_SPEEDFACTOR);
    }
    veh.push_back(std::move(x));
    Kin kk;
    kk.type = type;
    kin.push_back(kk);
}

// RandomDistributor::get
static int drawFrom(const std::vector<std::pair<int, double>>& dist, double random) {
    double sum = 0;
    for (const auto& d : dist) {
        sum += d.second;
    }
    double prob = random * sum;
    for (const auto& d : dist) {
        if (prob < d.second) {
            return d.first;
        }
        prob -= d.second;
    }
    return dist.back().first;
}

// a vehicle type, or one drawn from a vTypeDistribution (MSVehicleControl::getVType)
int Sim::resolveType(const std::string& id, uint64_t a, uint64_t b) const {
    auto it = typeIdx.find(id);
    if (it != typeIdx.end()) {
        return it->second;
    }
    return drawFrom(sceneId(typeDists, id, "type or distribution"), rand01(opt.seed, a, b, RP_TYPEDIST));
}

// a route, or one drawn from a routeDistribution (MSRoute::dictionary)
int Sim::resolveRoute(const std::string& id, uint64_t a, uint64_t b) const {
    auto it = routeDists.find(id);
    if (it == routeDists.end()) {
        return sceneId(routeIdx, id, "route");
    }
    return drawFrom(it->second, rand01(opt.seed, a, b, RP_ROUTEDIST));
}

void Sim::prepareDemandDraw(const std::vector<std::string>& row, size_t count) {
    if (row.size() != 4 || (row[3] != "0" && row[3] != "1"))
        throw std::runtime_error("expected a vehicle slot, type and speed draw flag");
    if (replay->samples.empty()) replay->samples.resize(count);
    // Parsing the definition of a flow already samples a distributed
    // type. A vehicle samples that type first, then its own speed factor.
    const auto found = typeIdx.find(row[2]);
    const int type = found == typeIdx.end()
        ? drawFrom(sceneId(typeDists, row[2], "type distribution"), OrderedRandom::draw(replay->parser))
        : found->second;
    const auto& t = types.at(type);
    const double speed = row[3] == "0" ? -1 :
        replay->speedFactor(t.speedFactorMean, t.speedFactorDev, t.speedFactorMin, t.speedFactorMax);
    if (row[1] == "-") return;  // flow registration or a preloaded future vehicle
    const size_t slot = sceneInteger<size_t>(row[1], "vehicle slot");
    if (slot >= count || replay->samples[slot].type >= 0)
        throw std::runtime_error("invalid or duplicate demand draw slot");
    replay->samples[slot] = {type, speed};
    replay->buildOrder.push_back(int(slot));
}

void Sim::parseVehicleLine(const std::vector<std::string>& tok, double typeDraw) {
    Veh x;
    x.id = tok[1];
    int type;
    if (replay && !replay->samples.empty()) {
        const auto& sample = replay->samples.at(veh.size());
        type = sample.type;
        const auto group = typeDists.find(tok[2]);
        if (type < 0 || (types.at(type).id != tok[2] &&
                (group == typeDists.end() || std::none_of(group->second.begin(), group->second.end(),
                [type](const auto& member) { return member.first == type && member.second > 0; }))))
            throw std::runtime_error("inconsistent demand draw type");
        if ((tok.size() > 9 && tok[9] != "-") != (sample.speed < 0))
            throw std::runtime_error("inconsistent speed factor draw");
    } else {
        type = typeDraw < 0 ? resolveType(tok[2], veh.size(), 0)
            : drawFrom(sceneId(typeDists, tok[2], "type distribution"), typeDraw);
    }
    x.route = resolveRoute(tok[3], veh.size(), 0);
    if (tok[4] == "triggered" || tok[4] == "split") {
        x.departSplit = tok[4] == "split";
        // waits on its first edge until a person boards (sorted behind all other vehicles)
        x.departTriggered = true;
        x.depart = TIME_MAX;
    } else {
        x.depart = TIME2STEPS(sceneNumber(tok[4]));
    }
    const std::string al = tok.size() > 10 ? tok[10] : "current";
    const std::string as = tok.size() > 11 ? tok[11] : "current";
    parseVehicleDefinitions(x, tok[5], tok[6], tok[7], tok[8], al, as);
    addVehicle(std::move(x), type, tok.size() > 9 ? tok[9] : "-");
    lastFlow = -1;
}

void Sim::parseFlowLine(const std::vector<std::string>& tok) {
    FlowDef f;
    f.id = tok[1];
    f.typeName = tok[2];
    f.type = resolveType(tok[2], flows.size() + (1ULL << 40), 0);  // (the type of the proto: definitions only)
    f.routeName = tok[3];
    f.route = resolveRoute(tok[3], flows.size() + (1ULL << 40), 0);  // (the route of the proto)
    f.begin = TIME2STEPS(sceneNumber(tok[4]));
    const double end = sceneNumber(tok[5]);
    f.end = end >= 1e15 ? TIME_MAX : TIME2STEPS(end);
    f.poisson = tok[6] == "exp";
    if (!f.poisson && tok[6] != "prob") {
        throw std::runtime_error("unknown flow kind " + tok[6]);
    }
    f.value = sceneNumber(tok[7]);
    f.number = sceneInteger<long long>(tok[8]);
    parseVehicleDefinitions(f.proto, tok[9], tok[10], tok[11], tok[12], tok[13], tok[14]);
    f.proto.route = f.route;
    if (tok.size() > 15) {
        f.speedFactor = tok[15];
    }
    flows.push_back(f);
    lastFlow = (int)flows.size() - 1;
}

// STOP veh busStop|%parkingArea|@lane,startPos,endPos duration until parking
// the attributes of the stop; false: the vehicle must not use the parking area
bool Sim::readStop(const Veh& x, const std::vector<std::string>& tok, Time departDesired, Stop& s, bool& fit) const {
    if (tok[2][0] == '%') {
        s.parkingArea = sceneId(parkingAreaIdx, tok[2].substr(1), "parking area");
        const ParkingArea& pa = parkingAreas[s.parkingArea];
        s.lane = pa.lane;
        s.startPos = pa.begPos;
        s.endPos = pa.endPos;
        // MSBaseVehicle::addStop: the area forbids access without a valid badge
        bool accepted = pa.badges.empty();
        for (const std::string& b : x.exr().parkingBadges) {
            accepted = accepted || std::find(pa.badges.begin(), pa.badges.end(), b) != pa.badges.end();
        }
        if (!accepted) {
            const std::string msg = "parkingArea '" + pa.id + "'on lane '" + net.lanes[pa.lane].id + "' forbids access because vehicle '"
                                    + x.id + "' does not provide any valid badge.";
            if (!opt.ignoreRouteErrors) {
                throw std::runtime_error(msg);
            }
            std::fprintf(stderr, "Warning: %s\n", msg.c_str());
            return false;
        }
    } else if (tok[2][0] == '@') {
        // stop on a lane (SUMOVehicleParserHelper::parseStop: endPos defaults to the lane end,
        // startPos to endPos - 2 * POSITION_EPS, negative positions count from the lane end)
        std::vector<std::string> f;
        std::stringstream ss(tok[2].substr(1));
        std::string w;
        while (std::getline(ss, w, ',')) {
            f.push_back(w);
        }
        if (f.size() != 3 || f[0].empty()) throw std::runtime_error("invalid stop lane,startPos,endPos " + tok[2]);
        s.busStop = -1;
        if (f[0][0] == '=') {
            // stop on an edge: the first lane allowing the vehicle class (MSEdge::getFirstAllowed)
            s.lane = -1;
            for (int l : net.edges[sceneId(net.edgeIdx, f[0].substr(1), "edge")].lanes) {
                if ((net.lanes[l].permissions & x.vclass) == x.vclass) {
                    s.lane = l;
                    break;
                }
            }
            if (s.lane < 0) {
                throw std::runtime_error("vehicle " + x.id + " is not allowed to stop on any lane of edge " + f[0].substr(1));
            }
        } else {
            if (!net.laneIdx.count(f[0])) {
                throw std::runtime_error("The lane '" + f[0] + "' for a stop is not known in vehicle '" + x.id + "'.");
            }
            s.lane = net.laneIdx.at(f[0]);
        }
        const double len = net.lanes[s.lane].length;
        s.endPos = f[2] == "-" ? len : sceneNumber(f[2]);
        if (s.endPos < 0) {
            s.endPos += len;
        }
        s.startPos = f[1] == "-" ? std::max(0.0, s.endPos - 2 * POSITION_EPS) : sceneNumber(f[1]);
        if (s.startPos < 0) {
            s.startPos += len;
        }
    } else {
        s.busStop = sceneId(busStopIdx, tok[2], "stop");
        const BusStop& b = busStops[s.busStop];
        s.lane = b.lane;
        s.startPos = b.startPos;
        s.endPos = b.endPos;
    }
    s.duration = TIME2STEPS(sceneNumber(tok[3]));
    if (tok[4] == "-") {
        s.until = -1;
    } else if (tok[4][0] == 'D') {
        s.until = departDesired + TIME2STEPS(sceneNumber(tok[4].substr(1)));
    } else {
        s.until = TIME2STEPS(sceneNumber(tok[4]));
    }
    s.parking = tok[5] == "1";
    if (tok.size() > 7) {
        s.speed = sceneNumber(tok[7]);  // a waypoint
    }
    fit = false;
    for (size_t i = 8; i < tok.size(); ++i) {
        // optional key=value attributes
        const size_t eq = tok[i].find('=');
        const std::string key = tok[i].substr(0, eq);
        const std::string value = tok[i].substr(eq + 1);
        if (key == "jump") {
            s.jump = TIME2STEPS(sceneNumber(value));
        } else if (key == "jumpUntil") {
            s.jumpUntil = TIME2STEPS(sceneNumber(value));
        } else if (key == "arrival") {
            s.arrival = TIME2STEPS(sceneNumber(value));
        } else if (key == "priority") {
            s.priority = sceneNumber(value);
        } else if (key == "endPos") {
            // MSRouteHandler::addStop keeps a user-supplied location within a stopping place.
            s.endGiven = true;
            s.endPos = sceneNumber(value);
        } else if (key == "fit") {
            fit = value == "1";
        } else if (key == "skip") {
            s.skipLooped = sceneInteger(value);
        } else if (key == "started") {
            s.startedGiven = TIME2STEPS(sceneNumber(value));
        } else if (key == "flexArrival") {
            s.flexArrival = TIME2STEPS(sceneNumber(value));
        } else if (key == "posLat") {
            s.posLat = sceneNumber(value);
        } else if (key == "triggered") {
            s.triggered = value.find('p') != std::string::npos;
            s.containerTriggered = value.find('c') != std::string::npos;
            s.joinTriggered = value.find('j') != std::string::npos;
        } else if (key == "split") {
            s.split = value;
        } else if (key == "join") {
            s.join = value;
            s.joinTriggered = true;  // MSStop::initPars: joinTriggered || join != ""
        } else if (key == "expected") {
            std::stringstream ss(value);
            std::string id;
            while (std::getline(ss, id, ',')) {
                s.awaitedPersons.push_back(id);
            }
            s.triggered = true;  // (expected persons make the stop triggered)
            s.numExpectedPerson = (int)s.awaitedPersons.size();
        } else if (key == "onDemand") {
            s.onDemand = value == "1";
        } else if (key == "extension") {
            s.extension = TIME2STEPS(sceneNumber(value));
        } else if (key == "expectedContainers") {
            std::stringstream ss(value);
            std::string id;
            while (std::getline(ss, id, ',')) {
                s.awaitedContainers.push_back(id);
            }
            s.containerTriggered = true;
            s.numExpectedContainer = (int)s.awaitedContainers.size();
        } else if (key == "permitted") {
            std::stringstream ss(value);
            std::string id;
            while (std::getline(ss, id, ',')) {
                s.permitted.push_back(id);
            }
        } else {
            throw std::runtime_error("unknown stop attribute " + key);
        }
    }
    if (tok.size() > 6 && tok[6] != "-") {
        s.tripId = tok[6];
    }
    return true;
}

void Sim::addStop(Veh& x, int type, const std::vector<std::string>& tok, Time departDesired) {
    Stop s;
    bool fit = false;
    if (!readStop(x, tok, departDesired, s, fit)) {
        return;
    }
    if (!s.tripId.empty()) {
        railTripIdLookup[s.tripId] = x.id;  // MSRailSignalConstraint::storeTripId
    }
    s.routeIdx = stopRouteIndex(x, type, routes[x.route], s, fit || x.stops.empty() ? nullptr : &x.stops.back());
    if (s.routeIdx < 0) {
        throw std::runtime_error("stop for vehicle '" + x.id + "' on lane '" + net.lanes[s.lane].id +
                                 "' is not downstream the current route.");
    }
    // MSBaseVehicle::addStop, STOP_INDEX_FIT: insert before the first stop
    // at or beyond this position, after normal stops for an internal lane.
    auto pos = x.stops.end();
    if (fit) {
        pos = std::find_if(x.stops.begin(), x.stops.end(), [&](const Stop& other) {
            return other.routeIdx > s.routeIdx || (other.routeIdx == s.routeIdx &&
                   !net.lanes[s.lane].internal && other.endPos >= s.endPos);
        });
    }
    s.sourceIndex = static_cast<int>(x.stops.size());
    x.stops.insert(pos, s);
}

// MSBaseVehicle::replaceRoute with addRouteStops: the stops of a route assigned by a rerouter, behind those the
// vehicle already has (MSBaseVehicle::addStop of a running vehicle, STOP_INDEX_END)
void Sim::addRouteStops(int v, int assigned) {
    const auto period = routePeriods.find(assigned);
    if (period != routePeriods.end()) {
        veh[v].ex().stopUntilOffset += period->second;
    }
    const auto given = rerouteStops.find(assigned);
    if (given == rerouteStops.end()) {
        return;
    }
    Veh& x = veh[v];
    const std::vector<int>& route = routes[x.route];
    const int lane = kin[v].lane;
    auto find = [&](int from, int edge) {
        const auto it = std::find(route.begin() + std::min((size_t)from, route.size()), route.end(), edge);
        return it == route.end() ? -1 : (int)(it - route.begin());
    };
    for (const std::vector<std::string>& tok : given->second) {
        Stop s;
        std::string error;
        try {
            bool fit;
            const Time offset = x.depart + x.exr().stopUntilOffset;
            if (!readStop(x, tok, offset, s, fit)) {
                continue;
            }
            if (s.arrival >= 0) {
                s.arrival += offset;
            }
        } catch (const std::runtime_error& e) {
            error = e.what();
        }
        if (error.empty() && !net.lanes[s.lane].allows(x.vclass)) {
            error = "Vehicle '" + x.id + "' is not allowed to stop on lane '" + net.lanes[s.lane].id + "'.";
        } else if (error.empty() && (s.startPos < 0 || s.endPos > net.lanes[s.lane].length)) {
            error = "stop for vehicle '" + x.id + "' on lane '" + net.lanes[s.lane].id + "' has an invalid position.";
        }
        const int edge = error.empty() ? net.lanes[s.lane].edge : -1;
        // (on an intersection the current edge of the route lies before it)
        int searchStart = x.routeIdx + (lane >= 0 && isInternal(lane) ? 1 : 0);
        while (error.empty()) {
            int idx = find(searchStart, edge);
            int prevIdx = x.routeIdx;
            int prevEdge = lane >= 0 ? net.lanes[lane].edge : route[x.routeIdx];
            double prevPos = kin[v].pos;
            if (!x.stops.empty() && x.stops.back().routeIdx >= searchStart) {
                prevIdx = x.stops.back().routeIdx;
                prevEdge = net.lanes[x.stops.back().lane].edge;
                prevPos = x.stops.back().endPos;
                idx = find(prevIdx, edge);
                if (idx == prevIdx && prevEdge == edge && prevPos > s.endPos) {
                    idx = find(prevIdx + 1, edge);
                }
            }
            if (idx < 0) {
                error = "stop for vehicle '" + x.id + "' on lane '" + net.lanes[s.lane].id + "' is not downstream the current route.";
                break;
            }
            const double brakeGap = x.stops.empty() ? cfBrakeGap(v, kin[v].speed, vt(v).decel, 0.) : 0;
            if (prevIdx > idx || (prevIdx == idx && prevEdge == edge && prevPos + brakeGap > s.endPos + POSITION_EPS)) {
                searchStart = idx + 1;  // the edge may occur again later in the route
                continue;
            }
            s.routeIdx = idx;
            s.sourceIndex = static_cast<int>(x.stops.size());
            x.stops.push_back(s);
            break;
        }
        if (!error.empty()) {
            std::fprintf(stderr, "Warning: %s\n", error.c_str());
        }
    }
    // MSVehicle::replaceRoute: the best lanes after the stops were added
    x.lastBestLanesEdge = -1;
    x.lastBestLanesInternalLane = -1;
    updateBestLanes(v, true);
}

// MSBaseVehicle::addStop (vehicle not departed): route index of the stop edge, the next occurrence when
// the stop lies behind the previous stop or behind the departure position on the same edge
int Sim::stopRouteIndex(const Veh& x, int type, const std::vector<int>& r, const Stop& s, const Stop* prevStop) const {
    // MSBaseVehicle::addStop: an internal lane belongs to the route occurrence
    // of its normal predecessor, with the matching normal successor. During
    // parsing the links exist but Network::finish has not set canonicalSucc yet.
    const int laneEdge = net.lanes[s.lane].edge;
    int stopEdge = laneEdge, after = -1;
    if (net.lanes[s.lane].internal) {
        auto normal = [&](bool forward) {
            int l = s.lane;
            for (size_t n = 0; n < net.lanes.size(); ++n) {
                const Lane& a = net.lanes[l];
                if (!a.internal) return a.edge;
                if (forward ? a.links.empty() : a.incoming.empty()) break;
                l = forward ? net.links[a.links.front()].viaOrLane() : a.incoming.front().lane;
                if (l < 0) break;
            }
            return -1;
        };
        stopEdge = normal(false);
        after = normal(true);
        if (stopEdge < 0 || after < 0) return -1;
    }
    auto findFrom = [&](int from) {
        for (int i = std::max(0, from); i < (int)r.size(); ++i) {
            if (r[i] == stopEdge) {
                return i;
            }
        }
        return -1;
    };
    int searchStart = x.routeIdx;  // (the departEdge)
    while (searchStart < (int)r.size()) {
        int idx = findFrom(searchStart);
        int prevIdx = x.routeIdx;  // myCurrEdge
        int prevEdge = r[x.routeIdx];  // the vehicle's edge
        double prevPos = 0;       // getPositionOnLane() before the departure
        if (prevStop != nullptr && prevStop->routeIdx >= searchStart) {
            prevIdx = prevStop->routeIdx;
            prevEdge = net.lanes[prevStop->lane].edge;
            prevPos = prevStop->endPos;
            idx = findFrom(prevIdx);
            if (prevIdx == idx && prevEdge == laneEdge && prevPos > s.endPos) {
                idx = findFrom(prevIdx + 1);
            }
        }
        // MSBaseVehicle::addStop: skip occurrences of the stop edge in a looped route
        for (int j = 0; j < s.skipLooped && idx >= 0; ++j) {
            const int next = findFrom(idx + 1);
            if (next < 0) {
                break;
            }
            idx = next;
        }
        if (idx < 0) {
            break;
        }
        const bool tooClose = prevIdx == idx && prevEdge == laneEdge && prevPos > s.endPos + POSITION_EPS;
        if (prevIdx > idx || tooClose || (after >= 0 && (idx + 1 >= (int)r.size() || r[idx + 1] != after))) {
            searchStart = idx + 1;
            continue;
        }
        if (idx == 0) {
            // Stops are parsed before Network::finish copies the lane length onto the edge.
            if (net.edges[r[0]].lanes.empty()) return -1;
            const double length = net.lanes[net.edges[r[0]].lanes.front()].length;
            double pos = -1;
            if (x.departPosMode == DP_GIVEN) {
                pos = x.departPos < 0 ? x.departPos + length : x.departPos;
            } else if (x.departPosMode == DP_BASE) {
                pos = std::min(s.endPos, std::min(types[type].length + POSITION_EPS, length));
            }
            if (pos > s.endPos + (after >= 0 ? length : 0)) {
                searchStart = idx + 1;
                continue;
            }
        }
        return idx;
    }
    return -1;
}

// A flow's actual route is selected per repetition. Validate the index
// before stop resolution, once that particular route is known.
static void checkDepartEdge(const Sim& s, Veh& x) {
    const auto count = s.routes.at(x.route).size();
    if (size_t(x.routeIdx) < count) return;
    if (!s.opt.noWarnings)
        std::fprintf(stderr, "Warning: Ignoring departEdge %d for vehicle '%s' with %zu route edges.\n",
                     x.routeIdx, x.id.c_str(), count);
    x.routeIdx = x.departEdge = 0;
}

// VOPT veh key=value...: reroute=1 (a trip: routed before the insertion), via=e1,e2, flow=N (registration rank, generated
// at its departure)
void Sim::parseVehicleOptions(const std::vector<std::string>& tok) {
    Veh& x = lastFlow >= 0 ? flows[lastFlow].proto : veh.back();
    for (size_t i = 2; i < tok.size(); ++i) {
        const size_t eq = tok[i].find('=');
        const std::string key = tok[i].substr(0, eq);
        const std::string value = tok[i].substr(eq + 1);
        if (key == "vrattr" || key == "vrstop" || key == "vrfield" || key == "vrparam") {
            int& index = x.ex().routeMetadata;
            if (index < 0) {
                index = static_cast<int>(routeMetadata.size());
                routeMetadata.emplace_back();
            }
            routeMetadata[index].add(key, value);
        } else if (key == "parametersSet") {
            const auto bits = sceneInteger<long long>(value, "parametersSet");
            if (bits < 0) throw std::runtime_error("negative vehicle parameter flags");
            if (opt.interactive() || opt.state.scheduled() || !opt.state.load.empty())
                stateVehicleFlags[tok[1]] = bits;
        } else if (key == "reroute") {
            x.forceReroute = value == "1";
        } else if (key == "fullroute") {
            x.ex().fullRoute = sceneId(routeIdx, value, "route");
        } else if (key == "via") {
            std::stringstream ss(value);
            std::string e;
            while (std::getline(ss, e, ',')) {
                // an edge or the connector of a zone ("<taz>-source", "<taz>-sink")
                auto it = net.edgeIdx.find(e);
                if (it != net.edgeIdx.end()) {
                    x.ex().via.push_back(it->second);
                } else {
                    const bool source = e.size() > 7 && e.compare(e.size() - 7, 7, "-source") == 0;
                    const size_t cut = source ? 7 : 5;
                    if (!source && (e.size() <= 5 || e.compare(e.size() - 5, 5, "-sink") != 0)) {
                        throw std::runtime_error("unknown via edge " + e);
                    }
                    x.ex().via.push_back(tazNode(sceneId(tazIdx, e.substr(0, e.size() - cut), "zone"), source));
                }
            }
        } else if (key == "flow") {
            x.flowOrder = sceneInteger(value, "flow order");
            if (x.flowOrder < 0) throw std::runtime_error("negative flow order");
        } else if (key == "device") {
            x.deviceParam = value == "1" ? 1 : 0;
        } else if (key == "line") {
            x.ex().line = value;
        } else if (key == "rmode") {
            x.routingMode = (int8_t)sceneInteger(value);
        } else if (key == "deviceprob") {
            x.deviceProb = sceneNumber(value);
        } else if (key == "period") {
            x.periodParam = sceneNumber(value);
        } else if (key == "tripId") {
            x.tripId = value;
        } else if (key == "otprio") {
            x.ex().otPrio = sceneNumber(value);
        } else if (key == "otmaxdelay") {
            x.ex().otMaxDelay = sceneNumber(value);
        } else if (key == "crmaxdelay") {
            x.ex().crMaxDelay = sceneNumber(value);
        } else if (key == "cfignoreids" || key == "cfignoretypes" || key == "jmignoreids" || key == "jmignoretypes") {
            VehExtra& e = x.ex();
            std::vector<std::string>& list = key == "cfignoreids" ? e.cfIgnoreIDs : key == "cfignoretypes" ? e.cfIgnoreTypes
                                             : key == "jmignoreids" ? e.jmIgnoreIDs : e.jmIgnoreTypes;
            std::stringstream ss(value);
            std::string id;
            while (std::getline(ss, id, ',')) {
                list.push_back(id);
            }
        } else if (key == "dposlat") {
            VehExtra& e = x.ex();
            if (value == "random") {
                e.departPosLatProc = DPL_RANDOM;
            } else if (value == "right") {
                e.departPosLatProc = DPL_RIGHT;
            } else if (value == "center") {
                e.departPosLatProc = DPL_CENTER;
            } else if (value == "left") {
                e.departPosLatProc = DPL_LEFT;
            } else if (value == "free") {
                e.departPosLatProc = DPL_FREE;
            } else if (value == "random_free") {
                e.departPosLatProc = DPL_RANDOM_FREE;
            } else {
                e.departPosLatProc = DPL_GIVEN;
                e.departPosLat = sceneNumber(value);
            }
        } else if (key == "aposlat") {
            VehExtra& e = x.ex();
            if (value == "right") {
                e.arrivalPosLatProc = APL_RIGHT;
            } else if (value == "center") {
                e.arrivalPosLatProc = APL_CENTER;
            } else if (value == "left") {
                e.arrivalPosLatProc = APL_LEFT;
            } else {
                e.arrivalPosLatProc = APL_GIVEN;
                e.arrivalPosLat = sceneNumber(value);
            }
        } else if (key == "ichecks") {
            x.ex().insertionChecks = parseInsertionChecks(value);  // the vehicle's insertionChecks
        } else if (key == "departEdge") {
            x.routeIdx = sceneInteger(value);  // MSBaseVehicle: myCurrEdge = the route begin + departEdge
            if (x.routeIdx < 0) throw std::runtime_error("negative departEdge");
            x.departEdge = x.routeIdx;
            if (lastFlow < 0) checkDepartEdge(*this, x);
        } else if (key == "fromtaz") {
            x.fromTaz = sceneId(tazIdx, value, "zone");
        } else if (key == "totaz") {
            x.toTaz = sceneId(tazIdx, value, "zone");
        } else if (key == "tripinfo") {
            x.tripinfoDevice = value == "1";
        } else if (key == "initreplaced") {
            x.initReplaced = value == "1";
        } else if (key == "badges") {
            std::stringstream ss(value);
            std::string b;
            while (std::getline(ss, b, ',')) {
                x.ex().parkingBadges.push_back(b);
            }
        } else if (key.rfind("parking.", 0) == 0) {
            // MSStoppingPlaceRerouter::getWeight: invalid numbers are ignored
            char* end = nullptr;
            const double d = std::strtod(value.c_str(), &end);
            if (end != value.c_str() && *end == '\0') {
                x.ex().parkingParams.push_back({key.substr(8), d});
            } else {
                std::fprintf(stderr, "Warning: Invalid value '%s' for vehicle parameter '%s'\n", value.c_str(), key.c_str());
            }
        } else {
            throw std::runtime_error("unknown vehicle option " + key);
        }
    }
}

void Sim::parseStopLine(const std::vector<std::string>& tok) {
    if (lastFlow >= 0) {
        flows[lastFlow].stops.push_back(tok);
    } else {
        addStop(veh.back(), kin.back().type, tok, veh.back().depart);
    }
}

// MSInsertionControl::determineCandidates / SUMOVehicleParameter::incrementFlow for
// Poisson (period="exp(rate)") and probability flows
void Sim::generateFlows() {
    // the departures of all flows first: the vehicles are allocated at once (peak memory)
    std::vector<std::vector<Time>> flowDeparts(flows.size());
    size_t total = 0;
    for (int fi = 0; fi < (int)flows.size(); ++fi) {
        const FlowDef& f = flows[fi];
        std::vector<Time>& departs = flowDeparts[fi];
        if (f.poisson) {
            // the first vehicle already departs after an exponential offset
            Time offset = TIME2STEPS(randExp(f.value, rand01(opt.seed, (uint64_t)fi, 0, RP_FLOW)));
            for (long long k = 0; (f.number < 0 || k < f.number) && f.begin + offset < f.end; ++k) {
                departs.push_back(f.begin + offset);
                offset += TIME2STEPS(randExp(f.value, rand01(opt.seed, (uint64_t)fi, (uint64_t)k + 1, RP_FLOW)));
            }
        } else {
            // one vehicle per step with probability value * TS
            for (Time t = f.begin; t < f.end && (f.number < 0 || (long long)departs.size() < f.number); t += DELTA_T) {
                if (rand01(opt.seed, (uint64_t)fi, (uint64_t)(t / DELTA_T), RP_FLOW) < f.value * TS) {
                    departs.push_back(t);
                }
                if (f.end == TIME_MAX && t > TIME2STEPS(opt.end >= 0 ? opt.end : 86400)) {
                    break;
                }
            }
        }
        total += departs.size();
    }
    veh.reserve(veh.size() + total);
    kin.reserve(kin.size() + total);
    for (int fi = 0; fi < (int)flows.size(); ++fi) {
        const FlowDef& f = flows[fi];
        const std::vector<Time>& departs = flowDeparts[fi];
        for (size_t k = 0; k < departs.size(); ++k) {
            Veh x = f.proto;
            x.id = f.id + "." + std::to_string(k);
            if (!x.fromFlow()) x.flowOrder = 1;  // native FLOW without an explicit rank
            x.depart = departs[k];
            const int type = resolveType(f.typeName, (uint64_t)fi + (1ULL << 40), (uint64_t)k + 1);
            x.vclass = types[type].vclass;
            x.route = resolveRoute(f.routeName, (uint64_t)fi + (1ULL << 40), (uint64_t)k + 1);
            if (x.departEdge) checkDepartEdge(*this, x);
            for (const std::vector<std::string>& st : f.stops) {
                addStop(x, type, st, x.depart);
            }
            addVehicle(std::move(x), type, f.speedFactor);
        }
    }
}

// MSBaseVehicle::calculateArrivalParams
void Sim::resolveArrival(int v) {
    Veh& x = veh[v];
    const int lastEdge = routes[x.route].back();
    const Edge& e = net.edges[lastEdge];
    const double lastLaneLength = net.lanes[e.lanes[0]].length;
    switch (x.arrivalPosMode) {
        case AP_GIVEN:
            x.arrivalPos = x.arrivalPosGiven < 0 ? x.arrivalPosGiven + lastLaneLength : x.arrivalPosGiven;
            x.arrivalPos = std::max(0.0, std::min(x.arrivalPos, lastLaneLength));
            break;
        case AP_RANDOM:
            x.arrivalPos = rand01(opt.seed, (uint64_t)v, 0, RP_ARRIVAL) * lastLaneLength;
            break;
        case AP_CENTER:
            x.arrivalPos = lastLaneLength / 2.;
            break;
        default:
            x.arrivalPos = lastLaneLength;
            break;
    }
    if (x.arrivalLaneMode == AL_GIVEN) {
        x.arrivalLane = std::min(x.arrivalLane, (int)e.lanes.size() - 1);
    } else if (x.arrivalLaneMode == AL_FIRST || x.arrivalLaneMode == AL_RANDOM) {
        std::vector<int> usable;
        for (int l : e.lanes) {
            if (net.lanes[l].allows(x.vclass)) {
                usable.push_back(net.lanes[l].index);
            }
        }
        if (usable.empty()) {
            x.arrivalLane = 0;
        } else if (x.arrivalLaneMode == AL_FIRST) {
            x.arrivalLane = usable.front();
        } else {
            x.arrivalLane = usable[(size_t)(rand01(opt.seed, (uint64_t)v, 1, RP_ARRIVAL) * usable.size())];
        }
    }
}

// MSLane::lastInsertion: insert behind the last vehicle on the lane (or on the
// following lanes within braking distance)
bool Sim::lastInsertion(int v, int lane, double speed, bool patchSpeed) {
    const VType& t = vt(v);
    double pos = net.lanes[lane].length - POSITION_EPS;
    int leader = lastAnyVehicle(lane);
    double leaderBack = 0;
    if (leader < 0) {
        // leaders on the following lanes (vehicles only, no junction foes)
        kin[v].lane = lane;
        kin[v].pos = pos;
        updateBestLanes(v, false, lane);
        const std::vector<int>& conts = bestContinuation(v);
        const double dist = cfBrakeGap(v, speed);
        double seen = net.lanes[lane].length - pos;
        int cur = lane;
        int view = 1;
        while (leader < 0 && seen <= dist) {
            const int link = succLinkSec(v, view, cur, conts);
            if (link < 0) {
                break;
            }
            const bool internal = net.links[link].via >= 0;
            cur = net.links[link].viaOrLane();
            leader = lastAnyVehicle(cur);
            if (leader >= 0) {
                leaderBack = pos + seen + backPositionOnLane(leader, cur);
                break;
            }
            seen += net.lanes[cur].length;
            if (!internal) {
                view++;
            }
        }
    } else {
        leaderBack = backPositionOnLane(leader, lane);
    }
    if (leader < 0) {
        return isInsertionSuccess(v, lane, speed, pos, patchSpeed, false);
    }
    const double frontGapNeeded = cfSecureGap(v, leader, speed, kin[leader].speed, vt(leader).decel) + t.minGap + POSITION_EPS;
    if (leaderBack >= frontGapNeeded) {
        return isInsertionSuccess(v, lane, speed, std::min(pos, leaderBack - frontGapNeeded), patchSpeed, false);
    }
    return false;
}

}  // namespace ps
