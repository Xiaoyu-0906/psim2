// Vehicle routing, ported from SUMO 1.28: MSRoutingEngine (edge weights from smoothed edge speeds),
// MSDevice_Routing (rerouting before the insertion and periodically), DijkstraRouter and
// SUMOAbstractRouter (utils/router), MSBaseVehicle::reroute / replaceRouteEdges / replaceRoute.
// Only the default routing algorithm (dijkstra) without taz, weight files, random weight factors,
// edge priorities or turn-specific weights.
//
// Execution: the edge weights change only at the end of a step (adaptation), so the reroutes of a
// step are independent of each other. They are computed in parallel, one router workspace per
// thread; every vehicle with a routing device owns its route slot (Sim::routes), so a reroute only
// writes data of its own vehicle (also when a stop ends inside the parallel move planning).
#include <algorithm>
#include <queue>
#include <random>
#include <sstream>
#include <cmath>
#include <stdexcept>
#include <cstdio>

#include "departure.hpp"
#include "road_batch.hpp"
#include "net_update.hpp"

namespace ps {

namespace {
constexpr double UNREACHED = std::numeric_limits<double>::max();

// SUMO processes all deadlines in [now, end) at one simulation time.
// All calls after the first see the same adaptation and do no work. Do
// not send the same writable vehicle slot to multiple routing workers.
// Advance by whole periods from the original event, not from now.
Time nextRoutingDeadline(Time at, Time period, Time end) {
    if (period <= 0 || at < 0 || at >= end)
        throw std::runtime_error("invalid routing event deadline");
    const Time span = end - at;
    if (period >= span) return period > TIME_MAX - at ? TIME_MAX : at + period;
    const Time remainder = span % period;
    const Time extra = remainder ? period - remainder : 0;
    return extra > TIME_MAX - end ? TIME_MAX : end + extra;
}
}

// ---------------------------------------------------------------------------
// network data
// ---------------------------------------------------------------------------
// Check sizes before a checkpoint is installed or a publication reads
// a row by its old edge index. A client can have a graph but no samples.
bool Sim::routingTablesConsistent() const noexcept {
    const size_t edges = net.edges.size();
    const size_t nodes = rtViaSucc.size();
    const size_t history = size_t(std::max(0, rtSteps));
    return ((!nodes && !rtActive && !rtAdapt) || nodes == edges + 2 * tazs.size()) &&
           rtPerm.size() == nodes && rtPermOrig.size() == nodes && rtPenalty.size() == nodes &&
           (rtSpeed.empty() || rtSpeed.size() == edges) && rtPast.size() == rtSpeed.size() * history &&
           (history ? size_t(rtPastIdx) < history : rtPastIdx == 0) &&
           rtBikeSpeed.size() == (opt.bikeSpeeds ? rtSpeed.size() : 0) &&
           rtBikePast.size() == (opt.bikeSpeeds ? rtPast.size() : 0) &&
           (loadedWeights.empty() || loadedWeights.size() == edges);
}

// Ordinary lane permission edits change neither successors nor weights.
// Keep the mode-8 mask separate even when both masks happen to agree.
void Sim::refreshRoutingPermissions(int e) noexcept {
    SVCPermissions allowed = 0, original = 0;
    for (int lane : net.edges[e].lanes) {
        allowed |= net.lanes[lane].permissions;
        original |= net.lanes[lane].origPermissions;
    }
    rtPerm[e] = allowed;
    rtPermOrig[e] = original;
}

// MSEdge::closeBuilding (successors with the via edge of the first link to them), myCombinedPermissions,
// MSEdge::recalcCache (myTimePenalty: minor links and turnarounds without traffic light)
void Sim::buildRoutingGraph(ThreadPool* workers) {
    const int nE = (int)net.edges.size();
    // MSRoutingEngine::initWeightConstants
    rtPriorityFactor = opt.weightsPriorityFactor;
    if (rtPriorityFactor != 0) {
        double minPrio = std::numeric_limits<double>::max(), maxPrio = -std::numeric_limits<double>::max();
        for (const Edge& ed : net.edges) {
            minPrio = std::min(minPrio, (double)ed.priority);
            maxPrio = std::max(maxPrio, (double)ed.priority);
        }
        rtMinPriority = minPrio;
        rtPriorityRange = maxPrio - minPrio;
        if (rtPriorityRange == 0) {
            rtPriorityFactor = 0;  // "does not take effect because all edges have the same priority"
        }
    }
    // MSNet::getPreference per vehicle type and routing type: the type's preference, its class's, the general one
    rtPref.clear();
    if (!preferenceLines.empty()) {
        const int nRT = (int)net.routingTypes.size();
        rtPref.assign(types.size() * (size_t)std::max(1, nRT), 1.);
        for (int t = 0; t < (int)types.size(); ++t) {
            for (int r = 0; r < nRT; ++r) {
                double byType = -1, byClass = -1, general = -1;
                for (const std::vector<std::string>& p : preferenceLines) {
                    if (p[1] != net.routingTypes[r]) {
                        continue;
                    }
                    const double prio = std::stod(p[4]);
                    if (p[2] != "-") {
                        std::stringstream ss(p[2]);
                        std::string c;
                        while (std::getline(ss, c, ',')) {
                            if ((SVCPermissions)vclassFromName(c) == (SVCPermissions)types[t].vclass) {
                                byClass = prio;
                            }
                        }
                    }
                    if (p[3] != "-") {
                        std::stringstream ss(p[3]);
                        std::string c;
                        while (std::getline(ss, c, ',')) {
                            if (c == types[t].id) {
                                byType = prio;
                            }
                        }
                    } else if (p[2] == "-") {
                        general = prio;
                    }
                }
                rtPref[(size_t)t * nRT + r] = byType > 0 ? byType : byClass > 0 ? byClass : general > 0 ? general : 1.;
            }
        }
    }
    rtHaveExtras = rtPriorityFactor != 0 || opt.weightsRandomFactor != 1. || !rtPref.empty();
    const int nNodes = nE + 2 * (int)tazs.size();
    rtViaSucc.assign(nNodes, {});
    rtPenalty.assign(nNodes, 0);
    rtPerm.assign(nNodes, VC_ALL);
    rtPermOrig.assign(nNodes, VC_ALL);
    auto buildRow = [&](int e) {
        const Edge& ed = net.edges[e];
        refreshRoutingPermissions(e);
        for (int lane : ed.lanes) {
            for (int l : net.lanes[lane].links) {
                const Link& k = net.links[l];
                const int to = net.lanes[k.lane].edge;
                bool known = false;
                for (const std::pair<int, int>& s : rtViaSucc[e]) {
                    known |= s.first == to;
                }
                if (!known) {
                    rtViaSucc[e].push_back({to, k.via < 0 ? -1 : net.lanes[k.via].edge});
                }
            }
        }
        if (ed.internal && !net.lanes[ed.lanes[0]].incoming.empty()) {
            const Link& k = net.links[net.lanes[ed.lanes[0]].incoming[0].link];
            const bool priority = k.offState >= 'A' && k.offState <= 'Z';
            if (k.tls < 0 && !priority) {
                rtPenalty[e] = k.isTurnaround() ? opt.turnaroundPenalty : opt.minorPenalty;
            }
        }
    };
    if (workers && nE >= 1024) workers->parallel_for(nE, buildRow, 128);
    else for (int e = 0; e < nE; ++e) buildRow(e);
    // taz connectors (NLHandler::addDistrict, junction-taz): the source leads to its edges, the edges to the sink
    for (int i = 0; i < (int)tazs.size(); ++i) {
        for (int e : tazs[i].sources) {
            rtViaSucc[tazNode(i, true)].push_back({e, -1});
        }
        for (int e : tazs[i].sinks) {
            rtViaSucc[e].push_back({tazNode(i, false), -1});
        }
    }
    buildRailRouter();
}

void Sim::enableClientRouting() {
    if (rtViaSucc.empty()) buildRoutingGraph(&pool);
    if (!rtAdapt) {
        rtAdapt = true;
        rtEdgeUpdates = opt.adaptWeight < 1 && opt.adaptInterval > 0;
        rtNextAdaptation = rtEdgeUpdates ? now : TIME_MAX;
    }
    rtEngineFrom = std::min(now, rtEngineFrom);
}

// which vehicles get a routing device (MSDevice_Routing::buildVehicleDevices), their route slots and
// the first reroute events
void Sim::initRouting() {
    rtActive = false;
    // SUMO 1.28 uses an equipment stream distinct from parsing and lane
    // draws. Assignment is completed at initialization and saved per vehicle.
    std::mt19937 equipment(opt.sumoSeed);
    auto assigned = [&](size_t v) {
        const Veh& x = veh[v];
        // Explicit assignments and zero probability consume no draws.
        if (std::find(opt.rerouteExplicit.begin(), opt.rerouteExplicit.end(), x.id) != opt.rerouteExplicit.end())
            return true;
        if (x.deviceParam >= 0) return x.deviceParam == 1;
        const double probability = x.deviceProb >= 0 ? x.deviceProb : opt.rerouteProb;
        if (probability <= 0) return false;
        const double draw = replay ? OrderedRandom::draw(equipment)
            : rand01(opt.seed, uint64_t(v), 0, RP_REROUTE_EQUIP);
        return draw < probability;
    };
    // Draw in construction order but allocate private route slots in
    // the original departure order, including across checkpoints.
    std::vector<char> assignments;
    if (replay && replay->buildOrder.size() == veh.size()) {
        assignments.resize(veh.size());
        for (int v : replay->buildOrder) assignments[v] = assigned(v);
    }
    for (size_t v = 0; v < veh.size(); ++v) {
        Veh& x = veh[v];
        const bool equip = assignments.empty() ? assigned(v) : assignments[v];
        if (!x.forceReroute && !equip) {
            if (hasRerouters()) {
                // rerouters may replace the route of any vehicle: own route slot
                routes.push_back(routes[x.route]);
                x.route = (int)routes.size() - 1;
            }
            continue;
        }
        x.routingDevice = true;
        rtActive = true;
        // MSDevice_Routing::buildVehicleDevices: trips reroute periodically unless a probability was given
        const double period = x.periodParam >= 0 ? x.periodParam : opt.reroutePeriod;
        x.reroutePeriod = (equip || (opt.rerouteProb < 0 && x.deviceProb < 0)) ? TIME2STEPS(period) : 0;
        // own route slot (rerouting replaces it in place)
        routes.push_back(routes[x.route]);
        x.route = (int)routes.size() - 1;
    }
    // MSBaseVehicle::initDevices: the aggregated routing modes (1, 4) use the device's edge weights
    bool aggregated = false;
    for (const Veh& x : veh) {
        aggregated |= x.routingMode > 0 && (x.routingMode & (1 | 4)) != 0;
    }
    rtAdapt = rtActive || aggregated;
    // MSRoutingEngine::isEnabled (initWeightUpdate): from the build of the first vehicle with a routing device
    // or an aggregated routing mode on (Sim::vehicleBuilt)
    rtEngineFrom = TIME_MAX;
    if (!rtAdapt) {
        if (hasRerouters()) {
            buildRoutingGraph();
        }
        return;
    }
    buildRoutingGraph();
    rtEdgeUpdates = opt.adaptWeight < 1. && opt.adaptInterval > 0;
    const Time prePeriod = std::max((Time)0, TIME2STEPS(opt.reroutePrePeriod));
    const Time load = TIME2STEPS(opt.begin);
    rtNextAdaptation = rtEdgeUpdates ? load : TIME_MAX;
    if (opt.weightsSeparateTurns > 0 && rtActive) {
        // MSRoutingEngine::myEdgeTravelTimes (written by the vehicles' tasks, read at the adaptation)
        rtTurnTT.reset(new std::atomic<long long>[net.edges.size()]);
        rtTurnCount.reset(new std::atomic<long long>[net.edges.size()]);
        for (size_t e = 0; e < net.edges.size(); ++e) {
            rtTurnTT[e].store(0);
            rtTurnCount[e].store(0);
        }
    }
    // (the weights are initialized by the first adaptation, before that the minimum travel times apply)
    if (!rtActive) {
        return;
    }
    (void)load;
    (void)prePeriod;
    // (the pre-insertion reroute events are added when the vehicles are built, see Sim::vehicleBuilt)
}

// MSNet::myInsertionEvents (MSEventControl::addEvent): a heap ordered by time only, equal times leave the order to
// the heap operations (as in SUMO)
void Sim::pushPreReroute(int v, Time t) {
    veh[v].rerouteNextPre = t;
    preRerouteQueue.push_back({t, v});
    std::push_heap(preRerouteQueue.begin(), preRerouteQueue.end(),
                   [](const std::pair<Time, int>& a, const std::pair<Time, int>& b) { return a.first > b.first; });
}

// ---------------------------------------------------------------------------
// edge weights (MSRoutingEngine)
// ---------------------------------------------------------------------------
// MSEdge::getMeanSpeed: lanes weighted by their vehicle number (empty lanes count once)
double Sim::edgeMeanSpeed(int e) const {
    double v = 0;
    double n = 0;
    for (int lane : net.edges[e].lanes) {
        int numVehs = (int)lanes[lane].vehs.size();
        if (numVehs == 0) {
            numVehs = 1;
        }
        v += numVehs * laneMeanSpeed(lane);
        n += numVehs;
    }
    const int bidi = net.edges[e].bidi;
    if (bidi >= 0) {
        for (int lane : net.edges[bidi].lanes) {
            if (!lanes[lane].vehs.empty()) {
                return 0;  // do not route across edges which are already occupied in reverse direction
            }
        }
    }
    if (n == 0) {
        return net.edgeSpeedLimit(e);
    }
    return v / n;
}

// The first observation of an edge, both at startup and on publication.
double Sim::initialRoutingSpeed(int e) const {
    if (!opt.initWithLoadedWeights) return edgeMeanSpeed(e);
    // MSNet::getTravelTime(edge, nullptr, now): the loaded weight,
    // otherwise the empty travel time, including any turn penalty.
    const double length = net.edges[e].length;
    double tt;
    return length / (loadedTravelTime(e, STEPS2TIME(now), tt) ? tt : length / net.edgeSpeedLimit(e) + rtPenalty[e]);
}

// MSRoutingEngine::_initEdgeWeights (first use)
void Sim::routingInitWeights() {
    if (!rtSpeed.empty()) {
        return;
    }
    const int nE = (int)net.edges.size();
    rtSpeed.resize(nE);
    rtSteps = opt.adaptWeight == 0 ? opt.adaptSteps : 0;
    rtPast.assign(rtSteps > 0 ? (size_t)nE * rtSteps : 0, 0);
    for (int e = 0; e < nE; ++e) {
        rtSpeed[e] = initialRoutingSpeed(e);
        for (int i = 0; i < rtSteps; ++i) {
            rtPast[(size_t)e * rtSteps + i] = rtSpeed[e];
        }
    }
    if (opt.bikeSpeeds) {
        rtBikeSpeed = rtSpeed;
        rtBikePast = rtPast;
    }
    rtLastAdaptation = now;
}

// MSRoutingEngine::adaptEdgeEfforts (end of step every adaptation interval); edges are independent
void Sim::adaptEdgeWeights() {
    if (!rtAdapt || rtNextAdaptation >= now + DELTA_T) {
        return;
    }
    rtNextAdaptation += TIME2STEPS(opt.adaptInterval);
    routingInitWeights();
    if (nInserted == 0) {
        return;
    }
    const int nE = (int)net.edges.size();
    const double newWeightFactor = 1. - opt.adaptWeight;
    auto adapt = [&](int e) {
        // MSEdge::isDelayed: vehicles were on this edge or on its bidi edge
        if (!edgeDelayed[e] && (net.edges[e].bidi < 0 || !edgeDelayed[net.edges[e].bidi])) {
            return;
        }
        double curr = edgeMeanSpeed(e);
        if (rtTurnTT != nullptr && rtViaSucc[e].size() > 1) {
            curr = patchSpeedForTurns(e, curr);
        }
        if (rtSteps > 0) {
            double& past = rtPast[(size_t)e * rtSteps + rtPastIdx];
            rtSpeed[e] += (curr - past) / rtSteps;
            past = curr;
            if (opt.bikeSpeeds) {
                const double currBike = edgeMeanSpeedBike(e);
                double& pastBike = rtBikePast[(size_t)e * rtSteps + rtPastIdx];
                rtBikeSpeed[e] += (currBike - pastBike) / rtSteps;
                pastBike = currBike;
            }
        } else {
            if (curr != rtSpeed[e]) {
                rtSpeed[e] = rtSpeed[e] * opt.adaptWeight + curr * newWeightFactor;
            }
            if (opt.bikeSpeeds) {
                const double currBike = edgeMeanSpeedBike(e);
                if (currBike != rtBikeSpeed[e]) {
                    rtBikeSpeed[e] = rtBikeSpeed[e] * opt.adaptWeight + currBike * newWeightFactor;
                }
            }
        }
    };
    if (rtTurnTT != nullptr) {
        // turn-specific speeds change the internal edges of an edge: in edge order (internal edges come first)
        for (int e = 0; e < nE; ++e) {
            adapt(e);
        }
    } else {
        pool.setTag(ThreadPool::T_OTHER);
        pool.parallel_for(nE, adapt, 256);
    }
    if (rtSteps > 0) {
        rtPastIdx = (rtPastIdx + 1) % rtSteps;
    }
    rtLastAdaptation = now;
}

// MSRoutingEngine::patchSpeedForTurns (--weights.separate-turns): the edge's speed is corrected towards the fastest
// turn, the slower turns get the difference as a time penalty on their internal edge
double Sim::patchSpeedForTurns(int e, double currSpeed) {
    const double length = net.edges[e].length;
    const double st = opt.weightsSeparateTurns;
    auto avgSpeed = [&](int ie) {
        const long long count = rtTurnCount[ie].load(std::memory_order_relaxed);
        return length / STEPS2TIME(rtTurnTT[ie].load(std::memory_order_relaxed) / count);
    };
    double maxSpeed = 0;
    for (const std::pair<int, int>& f : rtViaSucc[e]) {
        if (f.second >= 0 && rtTurnCount[f.second].load(std::memory_order_relaxed) > 0) {
            maxSpeed = std::max(avgSpeed(f.second), maxSpeed);
        }
    }
    if (maxSpeed <= 0) {
        return currSpeed;
    }
    const double correctedSpeed = st * maxSpeed + (1 - st) * currSpeed;
    for (const std::pair<int, int>& f : rtViaSucc[e]) {
        const int iid = f.second;
        if (iid < 0 || rtTurnCount[iid].load(std::memory_order_relaxed) == 0) {
            continue;
        }
        const double avg = avgSpeed(iid);
        if (avg < correctedSpeed) {
            const Edge& ie = net.edges[iid];
            double internalTT = ie.length / net.edgeSpeedLimit(iid);
            internalTT += (length / avg - length / correctedSpeed) * st;
            const double newInternalSpeed = ie.length / internalTT;
            if (rtSteps > 0) {
                // the past speeds get a virtual value consistent with the new speed (it reverts without updates)
                const double origInternalSpeed = rtSpeed[iid];
                double& past = rtPast[(size_t)iid * rtSteps + rtPastIdx];
                past = (newInternalSpeed - (origInternalSpeed - past / rtSteps)) * rtSteps;
            }
            rtSpeed[iid] = newInternalSpeed;
        }
        if (rtPastIdx == 0) {
            rtTurnTT[iid].store(0, std::memory_order_relaxed);
            rtTurnCount[iid].store(0, std::memory_order_relaxed);
        }
    }
    return correctedSpeed;
}

// MSRoutingEngine::getEffort: travel time at the smoothed speed, at least the minimum travel time;
// MSNet::getTravelTime (vehicles without a routing device): the minimum travel time
double Sim::routingEffort(int e, const RouteProfile& driver, const RouteWS& ws, double t) const {
    if (e >= (int)net.edges.size()) {
        return 0;  // taz connector (MSEdge::getMinimumTravelTime)
    }
    double loaded;
    if (ws.staticEffort && !loadedWeights.empty() && loadedTravelTime(e, t < 0 ? ws.queryTime : t, loaded)) {
        return loaded;  // MSNet::getTravelTime: the loaded weights come first
    }
    const Edge& ed = net.edges[e];
    const double minTT = ed.length / std::max(laneSpeedFor(ed.lanes[0], driver.vclass,
            driver.speedFactor, driver.maxSpeed), 1e-6) + rtPenalty[e];
    // MSRoutingEngine's router (the routing device): smoothed weights; MSNet::getTravelTime: by routing mode
    const int mode = std::max(0, driver.mode);
    const bool smoothed = !ws.staticEffort || (mode & (1 | 4)) != 0;
    const bool extras = (mode & 4) != 0 || ((mode & 1) == 0 && rtHaveExtras) || (!ws.staticEffort && rtHaveExtras);
    // MSRoutingEngine::getEffortBike: bicycles use their own speeds
    const std::vector<double>& speeds = opt.bikeSpeeds && driver.vclass == VC_BICYCLE ? rtBikeSpeed : rtSpeed;
    const double effort = !smoothed || speeds.empty() ? minTT : std::max(ed.length / std::max(speeds[e], NUMERICAL_EPS), minTT);
    return extras ? routingExtrasFor(e, driver.seed, driver.type, effort) : effort;
}

bool Sim::loadedTravelTime(int e, double t, double& value) const {
    // The first WEIGHT record creates the table. Requesting initial
    // loaded weights is legal even when there are no such records.
    if (loadedWeights.empty()) return false;
    for (auto it = loadedWeights[e].rbegin(); it != loadedWeights[e].rend(); ++it) {
        if (it->begin <= t && t < it->end) {
            value = it->value;
            return true;
        }
    }
    return false;
}

// MSEdge::getMeanSpeedBike (MSLane::getMeanSpeedBike divides the bicycle speeds by all vehicles of the lane)
double Sim::edgeMeanSpeedBike(int e) const {
    double v = 0;
    double total = 0;
    for (int lane : net.edges[e].lanes) {
        const std::vector<int>& vs = lanes[lane].vehs;
        double laneSpeed = net.lanes[lane].speed;
        if (!vs.empty()) {
            double sum = 0;
            int bikes = 0;
            for (int u : vs) {
                if (veh[u].vclass == VC_BICYCLE) {
                    sum += kin[u].speed;
                    bikes++;
                }
            }
            if (bikes > 0) {
                laneSpeed = sum / (double)vs.size();
            }
        }
        v += (double)vs.size() * laneSpeed;
        total += (double)vs.size();
    }
    return total == 0 ? net.edgeSpeedLimit(e) : v / total;
}

// MSRoutingEngine::applyExtras (the device's getEffortExtra, MSNet::getTravelTime): random factors from SUMO's
// vehicle and edge hash (the same values as SUMO), the edge priority factor
double Sim::routingExtrasFor(int e, uint32_t randomSeed, int type, double effort) const {
    if (opt.weightsRandomFactor != 1.) {
        long long key = (long long)randomSeed ^ (long long)routeKey(e);
        if (opt.weightsRandomDynamic) {
            key ^= now;
        }
        effort *= 1 + sumoRandHash(key) * (opt.weightsRandomFactor - 1);
    }
    if (rtPriorityFactor != 0) {
        // lower priority: higher effort (the edge with the minimum priority gets the factor 1 + priority-factor)
        const double relativeInversePrio = 1 - ((net.edges[e].priority - rtMinPriority) / rtPriorityRange);
        effort *= 1 + relativeInversePrio * rtPriorityFactor;
    }
    if (!rtPref.empty() && net.edges[e].routingType >= 0) {
        effort /= rtPref[(size_t)type * net.routingTypes.size() + net.edges[e].routingType];
    }
    return effort;
}

// ---------------------------------------------------------------------------
// router (DijkstraRouter, SUMOAbstractRouter)
// ---------------------------------------------------------------------------
// MSEdge::prohibits and the edges closed by a rerouter (SUMOAbstractRouter::isProhibited)
bool Sim::routeProhibited(int e, const RouteProfile& driver, const RouteWS& ws) const {
    const SVCPermissions vc = driver.vclass;
    // MSEdge::prohibits: routing mode 8 ignores the transient permission changes (rerouter closings)
    if (((driver.ignoreTransient() ? rtPermOrig[e] : rtPerm[e]) & vc) != vc) {
        return true;
    }
    if (ws.prohibited != nullptr) {
        for (const RouterProhibition& p : *ws.prohibited) {
            if (p.edge == e && (p.permissions & vc) != vc && p.end == std::numeric_limits<double>::infinity()) {
                return true;
            }
        }
    }
    return false;
}

// SUMOAbstractRouter::getEffort: an edge closed until a known time is passed after the closing ends
double Sim::prohibitionDelay(int e, const RouteProfile& driver, const RouteWS& ws, double t) const {
    if (ws.prohibited != nullptr) {
        const SVCPermissions vc = driver.vclass;
        for (const RouterProhibition& p : *ws.prohibited) {
            if (p.edge == e && p.end > t && t >= 0 && (p.permissions & vc) != vc) {
                return p.end - t;
            }
        }
    }
    return 0;
}

// effort of the junction-internal edges between an edge and its successor (updateViaEdgeCost)
double Sim::routeViaEffort(int via, const RouteProfile& driver, const RouteWS& ws,
                           double t, double accumulated) const {
    // SUMOAbstractRouter::updateViaEdgeCost adds each internal edge to
    // the full effort. Computing a local sum first changes rounding at a
    // split turn and can turn a strict improvement into an exact tie.
    while (via >= 0 && net.edges[via].internal) {
        const double delta = routingEffort(via, driver, ws, t);
        accumulated += delta;
        if (t >= 0) t += delta;
        via = rtViaSucc[via].empty() ? -1 : rtViaSucc[via].front().second;
    }
    return accumulated;
}

bool Sim::routeCompute(int from, int to, const RouteProfile& driver, std::vector<int>& into, RouteWS& ws) const {
    if (driver.vehicle >= 0 && useRailRouter(driver.vehicle, ws)) {
        return railRouteCompute(from, to, driver.vehicle, into, ws, false);  // MSRouterProvider::getVehicleRouter
    }
    const RoadTarget target{to, &into};
    return roadTree(from, driver, ws, &target, 1);
}

// All targets in one call share a source, weights, departure time and
// driver. A settled destination stays on the heap until a later target
// needs its successors. Thus a nearer target, a duplicate, or a target
// visited en route costs only the predecessor walk. Never resume across
// calls, including on the same graph revision.
bool Sim::roadTree(int from, const RouteProfile& driver, RouteWS& ws,
                   const RoadTarget* targets, size_t count, const RoadBound* bound) const {
    if (!count || routeProhibited(from, driver, ws) ||
            (count == 1 && routeProhibited(targets[0].edge, driver, ws))) return false;
    const int nE = (int)rtViaSucc.size();  // edges and taz connectors
    if ((int)ws.effort.size() != nE) {
        ws.effort.assign(nE, UNREACHED);
        ws.prev.assign(nE, -1);
        ws.visited.assign(nE, 0);
        ws.touched.clear();
    }
    for (int e : ws.touched) {
        ws.effort[e] = UNREACHED;
        ws.prev[e] = -1;
        ws.visited[e] = 0;
    }
    ws.touched.clear();
    ws.heap.clear();
    // EdgeInfoByEffortComparator: smallest effort first, ties by the smaller numerical id
    auto cmp = [&](int a, int b) {
        if (ws.effort[a] == ws.effort[b]) {
            return routeKey(a) > routeKey(b);
        }
        return ws.effort[a] > ws.effort[b];
    };
    const SVCPermissions vc = driver.vclass;
    const bool ignoreTransient = driver.ignoreTransient();
    ws.effort[from] = 0;
    ws.touched.push_back(from);
    ws.heap.push_back(from);
    auto settle = [&](int to) {
        if (ws.visited[to]) return true;
        while (!ws.heap.empty()) {
            const int m = ws.heap.front();
            ws.visited[m] = 1;
            if (m == to) return true;
            std::pop_heap(ws.heap.begin(), ws.heap.end(), cmp);
            ws.heap.pop_back();
            // (the effort is a travel time: the vehicle enters edge m at the query time plus its effort)
            const double base = ws.effort[m] + routingEffort(m, driver, ws, ws.queryTime + ws.effort[m])
                                + prohibitionDelay(m, driver, ws, ws.queryTime + ws.effort[m]);
            for (const std::pair<int, int>& f : rtViaSucc[m]) {
                // MSEdge::getViaSuccessors(vClass): successors reachable with lanes allowing the class
                const bool connector = m >= (int)net.edges.size() || f.first >= (int)net.edges.size();
                if ((!connector && net.allowedLanes(m, f.first, vc, ignoreTransient) == nullptr) || routeProhibited(f.first, driver, ws)) {
                    continue;
                }
                const double effort = routeViaEffort(f.second, driver, ws, ws.queryTime + base, base);
                const int s = f.first;
                const double old = ws.effort[s];
                if (!ws.visited[s] && effort < old) {
                    if (bound && effort + STEPS2TIME(bound->minimumMs[s]) * bound->scale > bound->ceiling)
                        continue;
                    ws.effort[s] = effort;
                    ws.prev[s] = m;
                    if (old == UNREACHED) {
                        ws.touched.push_back(s);
                        ws.heap.push_back(s);
                        std::push_heap(ws.heap.begin(), ws.heap.end(), cmp);
                    } else {
                        std::push_heap(ws.heap.begin(), std::find(ws.heap.begin(), ws.heap.end(), s) + 1, cmp);
                    }
                }
            }
        }
        return false;
    };
    bool found = false;
    for (size_t i = 0; i < count; ++i) {
        const int to = targets[i].edge;
        if ((count > 1 && routeProhibited(to, driver, ws)) || !settle(to)) continue;
        auto& into = *targets[i].path;
        const size_t first = into.size();
        for (int e = to; e >= 0; e = ws.prev[e]) into.push_back(e);
        std::reverse(into.begin() + (long)first, into.end());
        found = true;
    }
    return found;
}

// Many road-work holds can resume at once with a common destination
// but different speed factors. A single reverse tree supplies bounds
// only. A driver can and often does take a different forward path.
size_t RoadBatch::prepareLimits(const Sim& s, Limits& limits) const {
    constexpr size_t minSearches = 64;
    constexpr size_t maxRoads = 1u << 20;  // bound transient per-road storage
    const size_t n = s.net.edges.size();
    if (groups.size() < minSearches || n > maxRoads || s.rtHaveExtras || !s.loadedWeights.empty() ||
            !s.tazs.empty() || s.railActive || s.net.haveTransientPermissions ||
            s.opt.minorPenalty < 0 || s.opt.turnaroundPenalty < 0) return 0;

    // Build at most one tree. Exclude smoothed, time-dependent and
    // randomized costs, multi-target groups and special route modes.
    using Sink = std::pair<int, SVCPermissions>;
    auto eligible = [&](const Group& g) {
        return g.fixed && g.driver.mode <= 0 && g.targets.size() == 1 && g.driver.speedFactor > 0 &&
            std::isfinite(g.driver.speedFactor) && std::isfinite(g.driver.maxSpeed) &&
            g.from != g.targets[0].edge && s.net.edges[g.from].isNormal() &&
            s.net.edges[g.targets[0].edge].isNormal();
    };
    std::map<Sink, size_t> demand;
    Sink winner{};
    size_t largest = 0;
    for (const auto& g : groups) if (eligible(g)) {
        const Sink key{g.targets[0].edge, g.driver.vclass};
        const size_t count = ++demand[key];
        if (count > largest) {
            largest = count;
            winner = key;
        }
    }
    if (largest < minSearches) return 0;
    const int to = winner.first;
    const SVCPermissions vc = winner.second;
    auto uses = [&](const Group& g) {
        return eligible(g) && g.driver.vclass == vc && g.targets[0].edge == to;
    };
    Sim::RouteWS ws;
    ws.staticEffort = true;
    ws.queryTime = STEPS2TIME(s.now);
    Sim::RouteProfile optimistic{vc, -1, 0, 0, DMAX, 0};
    std::vector<char> needed(n, 0);
    size_t pending = 0;
    for (const auto& g : groups) if (uses(g)) {
        optimistic.speedFactor = std::min(optimistic.speedFactor, g.driver.speedFactor);
        optimistic.maxSpeed = std::max(optimistic.maxSpeed, g.driver.maxSpeed);
        if (!needed[g.from]) { needed[g.from] = 1; ++pending; }
    }
    if (s.routeProhibited(to, optimistic, ws)) return 0;

    // For a driver with factor f, f times the static travel cost is
    // nondecreasing in f and nonincreasing in the vehicle speed cap.
    // The smallest f and largest cap therefore give a lower bound after
    // scaling back by f_min/f. This includes class limits and nonnegative
    // turn penalties. Round each transition down with a millisecond of
    // slack to protect floating-point ties. Clip only these bounds.
    constexpr double day = 86400.;
    auto& dist = limits.minimumMs;
    dist.assign(n, TIME_MAX);
    std::vector<int> next(n, -1);
    using Entry = std::pair<Time, int>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
    dist[to] = 0;
    queue.emplace(0, to);
    Time settled = 0;
    while (!queue.empty()) {
        const Time d = queue.top().first;
        const int edge = queue.top().second;
        queue.pop();
        if (dist[edge] != d) continue;
        settled = d;
        if (needed[edge] && --pending == 0) break;
        for (int prev : s.net.edges[edge].predecessors) {
            if (dist[prev] <= d || s.routeProhibited(prev, optimistic, ws) ||
                    !s.net.allowedLanes(prev, edge, vc)) continue;
            const auto& turns = s.rtViaSucc[prev];
            const auto turn = std::find_if(turns.begin(), turns.end(),
                                           [&](const auto& item) { return item.first == edge; });
            if (turn == turns.end()) continue;
            const double base = s.routingEffort(prev, optimistic, ws);
            const double cost = s.routeViaEffort(turn->second, optimistic, ws, -1, base);
            if (!(cost >= 0) || !std::isfinite(cost)) return 0;
            const auto candidate = d + std::max<Time>(0, TIME2STEPS(std::min(day, cost)) - 1);
            if (candidate >= dist[prev]) continue;
            dist[prev] = candidate;
            next[prev] = edge;
            queue.emplace(candidate, prev);
        }
    }
    // Tentative distances can still decrease. Cap them at the last
    // settled value, which is a lower bound for every unsettled vertex.
    for (auto& value : dist) value = std::min(value, settled);
    limits.minFactor = optimistic.speedFactor;
    limits.ceiling.assign(groups.size(), 0.);
    size_t bounded = 0;
    std::vector<int> path;
    for (size_t i = 0; i < groups.size(); ++i) {
        const auto& g = groups[i];
        if (!uses(g) || next[g.from] < 0) continue;
        path.clear();
        constexpr size_t maxHintLength = 4096;  // bound serial work on very long itineraries
        int e = g.from;
        while (e >= 0 && e != to && path.size() < maxHintLength) {
            path.push_back(e);
            e = next[e];
        }
        if (e != to) continue;
        path.push_back(to);
        // Price a known legal route for this driver, including the final
        // edge. Never substitute it for the forward Dijkstra result.
        const double cost = s.routeCosts(path, g.driver, ws);
        if (cost >= 0 && cost < day) {
            limits.ceiling[i] = cost + STEPS2TIME(1);
            ++bounded;
        }
    }
    return bounded;
}

// SUMOAbstractRouter::compute with positions: computeLooped when the target lies behind the start
bool Sim::routeComputePos(int from, double fromPos, int to, double toPos, const RouteProfile& driver, std::vector<int>& into, RouteWS& ws) const {
    if (from != to || fromPos <= toPos) {
        return routeCompute(from, to, driver, into, ws);
    }
    double minEffort = UNREACHED;
    std::vector<int> best, tmp;
    const SVCPermissions vc = driver.vclass;
    for (const std::pair<int, int>& f : rtViaSucc[from]) {
        if (net.allowedLanes(from, f.first, vc, driver.ignoreTransient()) == nullptr) {
            continue;
        }
        tmp.clear();
        routeCompute(f.first, to, driver, tmp, ws);
        if (!tmp.empty()) {
            const double effort = routeCosts(tmp, driver, ws);
            if (effort < minEffort) {
                minEffort = effort;
                best = tmp;
            }
        }
    }
    if (minEffort == UNREACHED) {
        return false;
    }
    into.push_back(from);
    into.insert(into.end(), best.begin(), best.end());
    return true;
}

// SUMOAbstractRouter::recomputeCosts
double Sim::routeCosts(const std::vector<int>& edges, const RouteProfile& driver, const RouteWS& ws) const {
    double effort = 0;
    int prev = -1;
    for (int e : edges) {
        if (prev >= 0) {
            for (const std::pair<int, int>& f : rtViaSucc[prev]) {
                if (f.first == e) {
                    effort = routeViaEffort(f.second, driver, ws, ws.queryTime + effort, effort);
                    break;
                }
            }
        }
        effort += routingEffort(e, driver, ws, ws.queryTime + effort) + prohibitionDelay(e, driver, ws, ws.queryTime + effort);
        prev = e;
    }
    if (driver.vehicle >= 0 && useRailRouter(driver.vehicle, ws)) {
        // RailwayRouter::recomputeCosts: reversal corrections
        const double vehLength = types[driver.type].length;
        prev = -1;
        for (int e : edges) {
            if (prev >= 0 && e < (int)net.edges.size() && net.edges[e].bidi == prev) {
                if (net.edges[e].length > vehLength) {
                    // the train does not need to drive to the end of the edge
                    const double savingsFactor = 1 - vehLength / net.edges[e].length;
                    double correction = routingEffort(prev, driver, ws) + routingEffort(e, driver, ws);
                    for (const std::pair<int, int>& f : rtViaSucc[prev]) {
                        if (f.first == e) {
                            correction += routeViaEffort(f.second, driver, ws);
                            break;
                        }
                    }
                    effort -= savingsFactor * correction;
                }
                effort += opt.reversalPenalty;
            }
            prev = e;
        }
    }
    return effort;
}

// ---------------------------------------------------------------------------
// rerouting a vehicle (MSBaseVehicle::reroute)
// ---------------------------------------------------------------------------
// MSStop::getArrivalFallback
static Time stopArrivalFallback(const Stop& s) {
    Time result = s.arrival;
    if (result < 0) {
        result = s.until;
        if (result >= 0 && s.duration >= 0) {
            result -= s.duration;
        }
    }
    return result;
}

// MSBaseVehicle::addStopPriority
static double addStopPriority(double p1, double p2) {
    return p1 < 0 || p2 < 0 ? p1 : p1 + p2;
}

double Sim::routeCostsPos(const std::vector<int>& edges, const RouteProfile& driver, RouteWS& ws, double fromPos, double toPos, double t) const {
    const double savedTime = ws.queryTime;
    ws.queryTime = t;
    double effort = routeCosts(edges, driver, ws);
    if (!edges.empty()) {
        int first = edges.front();
        int last = edges.back();
        auto len = [&](int e) { return e < (int)net.edges.size() ? net.edges[e].length : 0.; };
        if (len(first) == 0) {
            first = edges.size() > 1 && len(edges[1]) > 0 ? edges[1] : -1;
        }
        if (first >= 0 && len(last) == 0) {
            last = edges.size() > 1 && len(edges[edges.size() - 2]) > 0 ? edges[edges.size() - 2] : -1;
        }
        if (first >= 0 && last >= 0) {
            const double firstEffort = routingEffort(first, driver, ws, t) + prohibitionDelay(first, driver, ws, t);
            const double lastEffort = routingEffort(last, driver, ws, t) + prohibitionDelay(last, driver, ws, t);
            effort -= firstEffort * fromPos / len(first);
            effort -= lastEffort * (len(last) - toPos) / len(last);
        }
    }
    ws.queryTime = savedTime;
    return effort;
}

const std::vector<int>& Sim::stopAlternatives(const Veh& x, int stop) const {
    static const std::vector<int> empty;
    if (stop < 0 || x.stops[stop].busStop < 0) {
        return empty;
    }
    const BusStop& b = busStops[x.stops[stop].busStop];
    auto it = b.name.empty() ? namedStops.end() : namedStops.find({b.category, b.name});
    return it == namedStops.end() ? empty : it->second;
}

// MSStopOptimizer::optimizeSkipped: the best sequence of reachable stops (fewest skipped priorities, then most
// reached priorities, fewest changes to alternative stopping places, lowest cost), searched lazily from each stop
std::vector<int> Sim::stopOptimizeSkipped(int v, int source, double sourcePos, std::vector<StopEdgeInfo>& stops,
                                          const std::vector<int>& edges, Time maxDelay, RouteWS& ws) const {
    const Veh& x = veh[v];
    struct Node {  // StopPathNode
        StopEdgeInfo info;
        double skippedPrio = 0, reachedPrio = 0;
        int reachedMandatory = 0, trackChanges = 0;
        double cost = 0;
        int stopIndex = -1, numSkipped = 0, altIndex = -1;
        bool checked = false;
        std::vector<int> edges;
        int prev = -1;
    };
    std::vector<Node> nodes;
    auto makeNode = [&](const StopEdgeInfo& o) {
        Node n;
        n.info = StopEdgeInfo{o.edge, o.pos, o.priority, o.arrival};
        n.info.stop = o.stop;
        n.info.delay = o.delay;
        n.info.routeIndex = o.routeIndex;
        return n;
    };
    // StopPathNode::operator< (for the best final node)
    auto less = [&](int ia, int ib) {
        const Node& a = nodes[ia];
        const Node& b = nodes[ib];
        if (a.reachedMandatory == b.reachedMandatory) {
            if (a.reachedPrio == b.reachedPrio) {
                if (a.trackChanges == b.trackChanges) {
                    return a.cost > b.cost;
                }
                return a.trackChanges > b.trackChanges;
            }
            return a.reachedPrio < b.reachedPrio;
        }
        return a.reachedMandatory < b.reachedMandatory;
    };
    // spnCompare: fewer skips are explored first
    auto spnCompare = [&](int ia, int ib) {
        const Node& a = nodes[ia];
        const Node& b = nodes[ib];
        if (a.skippedPrio == b.skippedPrio) {
            if (a.stopIndex == b.stopIndex) {
                return less(ia, ib);
            }
            return a.stopIndex < b.stopIndex;
        }
        return a.skippedPrio > b.skippedPrio;
    };
    const double t = STEPS2TIME(now);
    // reachableInTime
    auto reachable = [&](int from, double fromPos, int to, double toPos, Time arrival, std::vector<int>& into, double& cost) {
        routeComputePos(from, fromPos, to, toPos, v, into, ws);
        if (!into.empty()) {
            cost = routeCostsPos(into, v, ws, fromPos, toPos, t);
            return now + TIME2STEPS(cost) <= arrival + maxDelay;
        }
        return false;
    };
    // StopPathNode::getSuccessor
    auto getSuccessor = [&](int ni, double minSkipped) {
        if (!nodes[ni].checked) {
            nodes[ni].checked = true;
            double newCost = 0;
            const Node& p = nodes[nodes[ni].prev];
            std::vector<int> into;
            const bool ok = reachable(p.info.edge, p.info.pos, nodes[ni].info.edge, nodes[ni].info.pos, nodes[ni].info.arrival, into, newCost);
            nodes[ni].edges = into;
            if (!ok) {
                nodes[ni].reachedMandatory = -1;  // failure
                return -1;
            }
            nodes[ni].reachedPrio += std::max(0., nodes[ni].info.priority);
            nodes[ni].cost += newCost;
            if (nodes[ni].info.priority < 0) {
                nodes[ni].reachedMandatory++;
            }
        }
        int nextIndex = nodes[ni].stopIndex + nodes[ni].numSkipped + 1;
        while (nextIndex < (int)stops.size()) {
            const StopEdgeInfo& next = stops[nextIndex];
            // always try the default track first
            if (nodes[ni].altIndex == -1) {
                nodes[ni].altIndex++;
                Node succ = makeNode(next);
                const Node& p = nodes[ni];
                succ.skippedPrio = p.skippedPrio;
                succ.reachedPrio = p.reachedPrio;
                succ.reachedMandatory = p.reachedMandatory;
                succ.trackChanges = p.trackChanges;
                succ.cost = p.cost;
                succ.prev = ni;
                succ.stopIndex = nextIndex;
                nodes.push_back(std::move(succ));
                return (int)nodes.size() - 1;
            }
            const std::vector<int>& alternatives = stopAlternatives(x, next.stop);
            if (next.priority < 0) {
                return -1;  // the next stop can neither be skipped nor changed
            }
            while (nodes[ni].altIndex < (int)alternatives.size()) {
                const BusStop& alt = busStops[alternatives[nodes[ni].altIndex]];
                const int altEdge = net.lanes[alt.lane].edge;
                nodes[ni].altIndex++;
                if (altEdge == next.edge || !net.lanes[alt.lane].allows(x.vclass)) {
                    continue;
                }
                Node succ = makeNode(next);
                const Node& p = nodes[ni];
                succ.trackChanges = p.trackChanges + 1;
                succ.info.pos = alt.endPos;
                succ.skippedPrio = p.skippedPrio;
                succ.reachedPrio = p.reachedPrio;
                succ.reachedMandatory = p.reachedMandatory;
                succ.cost = p.cost;
                succ.prev = ni;
                succ.stopIndex = nextIndex;
                succ.info.origEdge = next.edge;
                succ.info.edge = altEdge;
                nodes.push_back(std::move(succ));
                return (int)nodes.size() - 1;
            }
            nodes[ni].skippedPrio += next.priority;
            if (nodes[ni].skippedPrio >= minSkipped) {
                return -1;  // cannot improve on the current best solution
            }
            nextIndex++;
            nodes[ni].altIndex = -1;
            nodes[ni].numSkipped++;
        }
        return -1;
    };
    // the initial solution is an upper bound on the acceptable total skipped priority
    double minSkipped = 0;
    double totalPrio = 0;
    std::priority_queue<int, std::vector<int>, decltype(spnCompare)> queue(spnCompare);
    {
        Node n = makeNode(StopEdgeInfo{source, sourcePos, -1, now});
        n.stopIndex = -1;
        n.info.routeIndex = 0;
        n.cost = routeCostsPos(edges, v, ws, sourcePos, 0, t);
        n.checked = true;
        nodes.push_back(std::move(n));
    }
    int prev = 0;
    int bestNode = 0;
    queue.push(0);
    for (int i = 0; i < (int)stops.size(); i++) {
        const StopEdgeInfo& stop = stops[i];
        if (stop.skipped) {
            minSkipped += stop.priority;
        } else {
            Node n = makeNode(stop);
            n.skippedPrio = minSkipped;
            n.reachedPrio = nodes[prev].reachedPrio;
            n.reachedMandatory = nodes[prev].reachedMandatory;
            if (stop.priority >= 0) {
                n.reachedPrio += stop.priority;
            } else {
                n.reachedMandatory += 1;
            }
            n.checked = true;
            n.prev = prev;
            n.stopIndex = i;
            const int ri = std::max(0, stop.routeIndex);
            const std::vector<int> subEdges(edges.begin(), edges.begin() + std::min(ri, (int)edges.size()));
            n.cost = routeCostsPos(subEdges, v, ws, sourcePos, 0, t);
            const int pri = std::max(0, nodes[prev].info.routeIndex);
            if (pri <= ri && ri < (int)edges.size()) {
                n.edges.assign(edges.begin() + pri, edges.begin() + ri + 1);
            }
            nodes.push_back(std::move(n));
            prev = (int)nodes.size() - 1;
            bestNode = prev;
            queue.push(prev);
        }
        totalPrio += std::max(0.0, stop.priority);
    }
    std::map<int, int> bestIntermediate;  // edge -> node
    while (!queue.empty()) {
        const int ptr = queue.top();
        queue.pop();
        const int succ = getSuccessor(ptr, minSkipped);
        if (less(bestNode, ptr)) {
            minSkipped = std::min(minSkipped, totalPrio - nodes[ptr].reachedPrio);
            bestNode = ptr;
        }
        if (succ >= 0) {
            if (minSkipped == 0 && nodes[ptr].trackChanges > nodes[bestNode].trackChanges) {
                continue;
            }
            auto it = bestIntermediate.find(nodes[ptr].info.edge);
            if (it == bestIntermediate.end()) {
                bestIntermediate[nodes[ptr].info.edge] = ptr;
            } else if (it->second != ptr) {
                if (!less(it->second, ptr)) {
                    continue;
                }
                it->second = ptr;
            }
            queue.push(ptr);
            queue.push(succ);
        }
    }
    for (StopEdgeInfo& stop : stops) {
        // init true and later set false for all used stops
        if (!stop.skipped) {
            stop.backtracked = true;
            stop.skipped = true;
        }
    }
    std::vector<int> bestEdges;
    if (nodes[bestNode].stopIndex < 0) {
        bestEdges.push_back(source);  // all stops were skipped: the route ends on the current edge
    }
    for (int n = bestNode; n >= 0 && nodes[n].stopIndex >= 0; n = nodes[n].prev) {
        Node& b = nodes[n];
        stops[b.stopIndex].skipped = false;
        stops[b.stopIndex].backtracked = false;
        stops[b.stopIndex].origEdge = b.info.origEdge;
        if (!bestEdges.empty() && !b.edges.empty()) {
            b.edges.pop_back();
        }
        bestEdges.insert(bestEdges.begin(), b.edges.begin(), b.edges.end());
    }
    return bestEdges;
}

// MSVehicle::getRerouteOrigin: the next edge when on a junction or too close to its end
int Sim::rerouteOriginIdx(int v) const {
    const Veh& x = veh[v];
    const Kin& k = kin[v];
    // (trains always start from their current edge)
    if (k.lane >= 0 && x.routeIdx + 1 < (int)routes[x.route].size() && !isRailway(x.vclass)) {
        if (isInternal(k.lane)) {
            return x.routeIdx + 1;
        }
        if (k.pos > net.lanes[k.lane].length - cfBrakeGap(v, k.speed, vt(v).decel, 0.)) {
            return x.routeIdx + 1;
        }
    }
    return x.routeIdx;
}

// device: info "device.rerouting" (savings check), sinkEdge: a new destination (rerouters), silent: no
// replacement when the destination cannot be reached
bool Sim::reroute(int v, bool onInit, RouteWS& ws, bool device, int sinkEdge, bool silent, int rerouter,
                  const std::vector<int>* initialPath) {
    ws.timeOverflow = false;
    Veh& x = veh[v];
    const std::vector<int>& route = routes[x.route];
    const int originIdx = onInit ? 0 : rerouteOriginIdx(v);
    int source = route[originIdx];
    int sink = sinkEdge >= 0 ? sinkEdge : route.back();
    // trips between zones start at the source connector and end at the sink connector (the route given by a
    // taz trip ends at the sink connector until it is routed; with-taz keeps the zone for later reroutes)
    if (onInit && x.fromTaz >= 0) {
        source = tazNode(x.fromTaz, true);
    }
    if (sinkEdge < 0 && x.toTaz >= 0 && (onInit || opt.withTaz)) {
        sink = tazNode(x.toTaz, false);
    }
    const int curIdx = onInit ? 0 : x.routeIdx;
    std::vector<int> oldRemaining(route.begin() + (source == route[curIdx] ? curIdx : curIdx + 1), route.end());
    std::vector<int> edges;
    if (source != sink || !routeProhibited(sink, routingProfile(v), ws)) {
        edges.push_back(source);
    }
    double sourcePos = onInit ? 0 : kin[v].pos;
    const bool liveDeparture = onInit && netUpdates && netUpdates->live.enabled && x.forceReroute &&
                               x.fromTaz < 0 && x.toTaz < 0 && x.stops.empty() && x.exr().via.empty();
    if (onInit && x.departPosMode == DP_GIVEN) {
        sourcePos = x.departPos;
    } else if (liveDeparture && source == sink && x.departPosMode == DP_BASE) {
        sourcePos = basePosition(*this, source, vt(v));
    } else if (!onInit && kin[v].lane >= 0 && source != net.lanes[kin[v].lane].edge) {
        sourcePos = 0;  // routing starts on the next edge
    }
    std::vector<StopEdgeInfo> stops;
    // stop indices whose segment is a jump (getStopEdges; like SUMO, not shifted when the first stop is skipped)
    std::vector<int> jumps;
    const std::vector<int>& via = x.exr().via;
    if (via.empty()) {
        // getStopEdges: one entry per stop edge occurrence (a loop when a stop lies behind the previous one)
        // MSBaseVehicle::getStopEdges uses both sides of a stop inside a junction.
        int internalSuccessor = -1;
        int prev = -1;
        double firstPos = INVALID_DOUBLE;
        for (int i = 0; i < (int)x.stops.size(); ++i) {
            const Stop& s = x.stops[i];
            if (s.reached) {
                if (s.jump >= 0) {
                    jumps.push_back((int)stops.size());
                }
                continue;
            }
            double stopPos = stopEndPos(v, s);
            if ((prev < 0 || x.stops[prev].routeIdx != s.routeIdx
                    || (x.stops[prev].lane == s.lane && stopEndPos(v, x.stops[prev]) > stopPos))
                    && route[s.routeIdx] != internalSuccessor) {
                const bool internal = net.lanes[s.lane].internal;
                if (internal) stopPos = net.edges[route[s.routeIdx]].length;
                StopEdgeInfo se{route[s.routeIdx], stopPos, s.priority, stopArrivalFallback(s)};
                se.stop = i;
                stops.push_back(se);
                internalSuccessor = internal ? net.lanes[net.normalSuccessorLane(s.lane)].edge : -1;
                if (internal) stops.push_back({internalSuccessor, 0., s.priority, stopArrivalFallback(s)});
            } else if (x.stops[prev].routeIdx == s.routeIdx) {
                stops.back().priority = addStopPriority(stops.back().priority, s.priority);
            }
            prev = i;
            if (firstPos == INVALID_DOUBLE) {
                firstPos = s.parkingArea >= 0 ? std::max(0., stopPos) : stopPos;
            }
            if (s.jump >= 0) {
                jumps.push_back((int)stops.size() - 1);
            }
        }
        if (!stops.empty()) {
            if (!isStopped(v) && x.stops.front().speed == 0) {
                sourcePos += cfBrakeGap(v, kin[v].speed, vt(v).decel, 0.);
            }
            // avoid superfluous waypoints for the first and last edge
            const int curEdge = onInit ? route[0] : route[x.routeIdx];
            const bool skipFirst = stops.front().edge == source && (source != curEdge || sourcePos <= firstPos + NUMERICAL_EPS);
            if (stops.size() == 1 && skipFirst) {
                stops.clear();
            } else if (skipFirst) {
                sourcePos = stops.front().pos;
                stops.erase(stops.begin());
            }
        }
    } else {
        // the stops on via edges give their priority, arrival and position (the first stop per edge)
        std::map<int, StopEdgeInfo> stopsOnVia;
        for (const Stop& s : x.stops) {
            const int e = route[s.routeIdx];
            auto it = stopsOnVia.find(e);
            if (it == stopsOnVia.end()) {
                stopsOnVia.insert({e, StopEdgeInfo{e, stopEndPos(v, s), s.priority, stopArrivalFallback(s)}});
            } else {
                it->second.priority = addStopPriority(it->second.priority, s.priority);
            }
        }
        for (size_t i = 0; i < via.size(); ++i) {
            const int e = via[i];
            if ((e == source && i == 0) || (e == sink && i + 1 == via.size())) {
                continue;
            }
            auto it = stopsOnVia.find(e);
            stops.push_back(it == stopsOnVia.end() ? StopEdgeInfo{e, 0} : StopEdgeInfo{e, it->second.pos, it->second.priority, it->second.arrival});
            for (const Stop& s : x.stops) {
                if (s.jump >= 0 && route[s.routeIdx] == e) {
                    jumps.push_back((int)stops.size());  // a via edge with a jump stop: the next segment
                    break;
                }
            }
        }
    }
    if ((stops.empty() && (source != sink || sourcePos > x.arrivalPos))
            || (!stops.empty() && (stops.back().edge != sink || x.arrivalPos < stops.back().pos))) {
        StopEdgeInfo se{sink, x.arrivalPos};
        se.sink = true;
        stops.push_back(se);
    }
    std::vector<int> into;
    int stopIndex = -1;
    int stopIt = 0;  // the vehicle's stop of the current target
    Time startTime = now;
    // A sequence of individually valid waits can exceed the millisecond
    // clock. Fail before replacing the route, including on the following leg.
    auto advanceTime = [&](Time delta) {
        if ((delta > 0 && startTime > TIME_MAX - delta) ||
            (delta < 0 && startTime < std::numeric_limits<Time>::min() - delta)) {
            ws.timeOverflow = true;
            return false;
        }
        startTime += delta;
        return true;
    };
    bool hasSkipped = false;
    const double origSourcePos = sourcePos;
    const int origSource = source;
    const Time maxDelay = TIME2STEPS(x.exr().crMaxDelay >= 0 ? x.exr().crMaxDelay : 7200.);  // MSTriggeredRerouter::DEFAULT_MAXDELAY
    for (StopEdgeInfo& se : stops) {
        ++stopIndex;
        if (std::find(jumps.begin(), jumps.end(), stopIndex) != jumps.end()) {
            // a jump: the stop edge follows without a route in between
            edges.push_back(se.edge);
            source = se.edge;
            continue;
        }
        into.clear();
        if (initialPath) into = *initialPath;
        else routeComputePos(source, sourcePos, se.edge, se.pos, v, into, ws);
        if (!into.empty()) {
            while (stopIt < (int)x.stops.size() && net.lanes[x.stops[stopIt].lane].edge != se.edge) {
                stopIt++;
            }
            const double travel = routeCostsPos(into, v, ws, sourcePos, se.pos, STEPS2TIME(startTime));
            if (!std::isfinite(travel) || std::abs(travel) >= STEPS2TIME(TIME_MAX)) {
                ws.timeOverflow = true;
                return false;
            }
            if (!advanceTime(TIME2STEPS(travel))) return false;
            if (stopIt < (int)x.stops.size()) {
                const Stop& s = x.stops[stopIt];
                if (s.priority >= 0 && !device && se.arrival > 0) {
                    // skip this stop when it cannot be reached in time
                    const Time delay = startTime - se.arrival;
                    if (delay > 0 && delay > maxDelay) {
                        se.skipped = true;
                        se.delay = delay;
                        hasSkipped = true;
                        continue;
                    }
                }
                sourcePos = se.pos;
                // MSStop::getMinDuration
                if (!advanceTime(s.duration)) return false;
                if (s.until >= 0) startTime = std::max(startTime, s.until);
            }
            if (!edges.empty()) {
                edges.pop_back();
            }
            edges.insert(edges.end(), into.begin(), into.end());
            if (edges.back() >= (int)net.edges.size()) {
                edges.pop_back();  // a zone connector (a via edge)
            }
            source = edges.back();
            se.routeIndex = (int)edges.size() - 1;
        } else if (se.priority >= 0) {
            se.skipped = true;
            hasSkipped = true;
        } else if (se.sink) {
            edges.clear();
            // Normal SUMO-compatible loading can fall back to the edge
            // alone. A live journey must not finish on the wrong side
            // of a one-way road while its return path is still missing.
            if (onInit && !liveDeparture && source == se.edge && stops.size() == 1 && sourcePos > x.arrivalPos) {
                edges.push_back(se.edge);
            }
        } else if (source == se.edge && se.stop >= 0 && x.stops[se.stop].endPos >= sourcePos) {
            edges.clear();  // no failure on a dynamically computed stop position
        } else if (!device && (!opt.ignoreRouteErrors || silent)) {
            return false;  // "no valid route to stop edge" (the rerouter keeps the route)
        } else {
            // no route to a stop or via edge (SUMO warns and continues behind it)
            edges.push_back(source);
            source = se.edge;
        }
    }
    if (hasSkipped) {
        edges = stopOptimizeSkipped(v, origSource, origSourcePos, stops, edges, maxDelay, ws);
    }
    if (v == traceVeh) {
        std::fprintf(stderr, "%.2f reroute %s onInit=%d cost=%.4f old=%.4f route:", STEPS2TIME(now), x.id.c_str(), (int)onInit,
                     routeCosts(edges, v, ws), routeCosts(oldRemaining, v, ws));
        for (int e : edges) {
            std::fprintf(stderr, " %s(%.2f)", net.edges[e].id.c_str(), rtSpeed.empty() ? -1. : rtSpeed[e]);
        }
        std::fprintf(stderr, " old:");
        for (int e : oldRemaining) {
            std::fprintf(stderr, " %s(%.2f)", net.edges[e].id.c_str(), rtSpeed.empty() ? -1. : rtSpeed[e]);
        }
        std::fprintf(stderr, "\n");
    }
    // without the taz connectors
    if (!edges.empty() && edges.front() >= (int)net.edges.size()) {
        edges.erase(edges.begin());
    }
    if (!edges.empty() && edges.back() >= (int)net.edges.size()) {
        edges.pop_back();
    }
    if (edges.empty() && silent) {
        return false;
    }
    if (!onInit && device && opt.weightsRandomFactor == 1.) {
        // MSDevice_Routing::sufficientSaving (or the old route became unusable)
        const double routeCost = routeCosts(edges, v, ws);
        const double previousCost = routeCosts(oldRemaining, v, ws);
        bool ok = routeCost == 0
                  || (previousCost / routeCost > opt.rerouteThresholdFactor && previousCost - routeCost > opt.rerouteThresholdTime);
        for (int e : oldRemaining) {
            ok |= routeProhibited(e, routingProfile(v), ws);
        }
        if (!ok) {
            return !edges.empty();
        }
    }
    if (!edges.empty()) {
        replaceRouteEdges(v, edges, onInit, originIdx, false, rerouter);
    } else if (onInit) {
        x.routeError = true;  // "Vehicle has no valid route" (reported after the parallel phase)
    }
    if (onInit) {
        resolveArrival(v);
    }
    return !edges.empty();
}

// MSBaseVehicle::replaceRouteEdges + replaceRoute, MSVehicle::replaceRoute
// patchStops: the stops changed (replaceParkingArea), their route positions are recomputed also when the
// route stays the same (MSBaseVehicle::haveValidStopEdges)
bool Sim::replaceRouteEdges(int v, std::vector<int>& edges, bool onInit, int originIdx, bool patchStops, int rerouter,
                            std::vector<Stop>* editedStops) {
    Veh& x = veh[v];
    if (x.exr().fullRoute >= 0) {
        x.ex().fullRoute = -1;  // (the arrivalEdge refers to the old route)
    }
    std::vector<int>& route = routes[x.route];
    int oldSize = (int)edges.size();
    if (!onInit) {
        const int origin = route[originIdx];
        if (origin != route[x.routeIdx] && edges.front() == origin) {
            edges.insert(edges.begin(), route[x.routeIdx]);
            oldSize = (int)edges.size();
        }
        edges.insert(edges.begin(), route.begin(), route.begin() + x.routeIdx);
    }
    if (edges == route && !patchStops) {
        if (onInit && x.initReplaced) {
            x.nReroutes++;
            x.initReplaced = false;  // (the insertion may route again)
        }
        return true;
    }
    int newIdx = 0;
    if (!onInit) {
        const int offset = (int)edges.size() - oldSize;
        auto it = std::find(edges.begin() + offset, edges.end(), route[x.routeIdx]);
        if (it == edges.end()) {
            return false;
        }
        newIdx = (int)(it - edges.begin());
        const int lane = kin[v].lane;
        if (lane >= 0) {
            if (isInternal(lane)) {
                const int next = net.lanes[net.normalSuccessorLane(lane)].edge;
                if (newIdx + 1 == (int)edges.size() || edges[newIdx + 1] != next) {
                    return false;  // on a junction leading elsewhere
                }
            } else if (kin[v].pos > net.lanes[lane].length && x.routeIdx + 1 < (int)route.size()
                       && newIdx + 1 < (int)edges.size() && route[x.routeIdx + 1] != edges[newIdx + 1]) {
                return false;  // moving past the junction, committed to another successor
            }
        }
    }
    // MSDevice_Vehroutes::addRoute: the original incomplete trip is not a driven route.
    if (!opt.xmlRoutePath.empty() && !opt.routeLast && !(onInit && x.forceReroute && !x.nReroutes)) {
        const std::string reason = rerouter >= 0 ? rerouters[rerouter].id : "device.rerouting";
        x.ex().replacedRoutes.push_back({route, onInit ? -1 : x.routeIdx, now, reason});
    }
    route = edges;
    if (netUpdates && netUpdates->access) updates::noteRoute(*this, v);
    x.routeIdx = newIdx;
    x.initReplaced = false;
    if (!onInit) {
        resolveArrival(v);
    }
    x.nReroutes++;
    if (railActive) {
        railNewRoute(v);  // MSNet::VehicleState::NEWROUTE
    }
    // the stops on the new route (MSBaseVehicle::replaceRoute)
    if (editedStops) {
        // The edit already resolved each occurrence, including repeated stops
        // on a loop. A fresh first-match search would lose that information.
        x.stops = std::move(*editedStops);
    } else if (onInit) {
        // not driven yet: reassigned from scratch (addStops)
        for (size_t i = 0; i < x.stops.size(); ++i) {
            const int idx = stopRouteIndex(x, kin[v].type, route, x.stops[i], i == 0 ? nullptr : &x.stops[i - 1]);
            x.stops[i].routeIdx = idx < 0 ? 0 : idx;
        }
    } else {
        // recheck the old stops: the next occurrence of the edge when a loop is needed to reach them
        int searchStart = x.routeIdx;
        double lastPos = kin[v].pos + cfBrakeGap(v, kin[v].speed, vt(v).decel, 0.);
        if (kin[v].lane >= 0 && isInternal(kin[v].lane) && !x.stops.empty() && !isInternal(x.stops.front().lane)) {
            lastPos += net.edges[route[x.routeIdx]].length;
        }
        for (auto it = x.stops.begin(); it != x.stops.end();) {
            const int e = net.lanes[it->lane].edge;
            const double endPos = stopEndPos(v, *it);
            if (searchStart >= (int)route.size() || route[searchStart] != e || endPos + NUMERICAL_EPS < lastPos
                    || (endPos - NUMERICAL_EPS < lastPos && it->reached)) {
                if (searchStart < (int)route.size() && !it->reached) {
                    searchStart++;
                }
            }
            lastPos = endPos;
            int found = -1;
            for (int i = searchStart; i < (int)route.size(); ++i) {
                if (route[i] == e) {
                    found = i;
                    break;
                }
            }
            if (found < 0 && it->priority >= 0) {
                // MSBaseVehicle::replaceWithAlternative: a stopping place of the same name on the new route
                for (int alt : stopAlternatives(x, (int)(it - x.stops.begin()))) {
                    const BusStop& b = busStops[alt];
                    const int altEdge = net.lanes[b.lane].edge;
                    if (altEdge == e || !net.lanes[b.lane].allows(x.vclass)) {
                        continue;
                    }
                    for (int i = searchStart; i < (int)route.size(); ++i) {
                        if (route[i] == altEdge) {
                            found = i;
                            break;
                        }
                    }
                    if (found >= 0) {
                        // MSStop::replaceStoppingPlace
                        it->lane = b.lane;
                        it->startPos = b.startPos;
                        it->endPos = b.endPos;
                        it->busStop = alt;
                        break;
                    }
                }
            }
            if (found < 0) {
                it = x.stops.erase(it);  // not on the new route
                continue;
            }
            it->routeIdx = found;
            searchStart = found;
            ++it;
        }
    }
    x.lastBestLanesEdge = -1;
    x.lastBestLanesInternalLane = -1;
    if (onInit) {
        updateBestLanes(v, true, net.edges[route[0]].lanes[0], false);
    } else {
        updateBestLanes(v, true);
    }
    if (x.stops.empty()) {
        x.stopDist = DMAX;
    }
    if (v == traceVeh) {
        std::fprintf(stderr, "   replaced: idx=%d route:", x.routeIdx);
        for (int e : route) {
            std::fprintf(stderr, " %s", net.edges[e].id.c_str());
        }
        std::fprintf(stderr, " bestCont:");
        for (int l : bestContinuation(v)) {
            std::fprintf(stderr, " %s", l >= 0 ? net.lanes[l].id.c_str() : "-");
        }
        std::fprintf(stderr, "\n");
    }
    return true;
}

// MSDevice_Routing::reroute
void Sim::deviceReroute(int v, bool onInit, RouteWS& ws, const std::vector<int>* initialPath) {
    Veh& x = veh[v];
    routingInitWeights();
    if (x.rerouteLast >= rtLastAdaptation) {
        return;
    }
    x.rerouteLast = now;
    ws.staticEffort = false;
    ws.queryTime = STEPS2TIME(now);
    ws.prohibited = nullptr;
    reroute(v, onInit, ws, true, -1, false, -1, initialPath);
}

// ---------------------------------------------------------------------------
// events
// ---------------------------------------------------------------------------
// MSDevice_Routing::preInsertionReroute for the vehicles due in this step (insertion events)
void Sim::preInsertionReroutes() {
    if (!rtActive) {
        return;
    }
    std::vector<int>& due = rtDue;
    due.clear();
    auto cmp = [](const std::pair<Time, int>& a, const std::pair<Time, int>& b) { return a.first > b.first; };
    const Time prePeriod = std::max((Time)0, TIME2STEPS(opt.reroutePrePeriod));
    // MSEventControl::execute: the events due in this step in heap order; recurring ones are re-added at once
    while (!preRerouteQueue.empty()) {
        const Time t = preRerouteQueue.front().first < 0 ? now : preRerouteQueue.front().first;
        if (t >= now + DELTA_T) {
            break;
        }
        std::pop_heap(preRerouteQueue.begin(), preRerouteQueue.end(), cmp);
        const auto [preEvent, v] = preRerouteQueue.back();
        preRerouteQueue.pop_back();
        Veh& x = veh[v];
        if (x.status != VehStatus::PENDING || x.rerouteNextPre != preEvent) {
            continue;  // (descheduled)
        }
        if (netUpdates && netUpdates->live.enabled && netUpdates->waiting.count(v)) {
            x.rerouteNextPre = NO_EVENT;
            continue;
        }
        if (x.skipRoutingAt == now) {
            pushPreReroute(v, nextRoutingDeadline(t, DELTA_T, now + DELTA_T));
            continue;
        }
        // SUMO checks the origin before running the routing device.
        // A closed origin is handled at insertion, not as a failed path
        // search. A zone has no ordinary departure lane until it is routed.
        if (x.fromTaz >= 0 || mayDepartFrom(net, x, routes[x.route][x.routeIdx])) {
            x.preRank = (int)due.size();
            x.preRankStep = now;
            due.push_back(v);
        }
        // fixed departure edge and a departure lane independent of the route: once is enough
        if (prePeriod == 0 || x.departLane != DL_BEST) {
            x.rerouteNextPre = NO_EVENT;
        } else {
            pushPreReroute(v, nextRoutingDeadline(t, prePeriod, now + DELTA_T));
        }
    }
    if (due.empty()) {
        return;
    }
    routingInitWeights();
    rerouteBatch(due, true);
    for (int v : due) {
        if (veh[v].routeError) {
            if (netUpdates && netUpdates->live.enabled && veh[v].fromTaz < 0 &&
                    veh[v].stops.empty() && veh[v].exr().via.empty()) {
                veh[v].routeError = false;
                updates::waitForRoute(*this, v);
                continue;
            }
            if (!opt.ignoreRouteErrors) {
                throw std::runtime_error("Vehicle '" + veh[v].id + "' has no valid route.");
            }
            veh[v].routeError = false;
            if (veh[v].fromTaz >= 0) {
                // MSBaseVehicle::reroute: a trip from a zone without a route is not inserted (descheduleDeparture)
                std::fprintf(stderr, "Warning: Removing vehicle '%s' which has no valid route.\n", veh[v].id.c_str());
                veh[v].status = VehStatus::REMOVED;
                releaseVehicle(v);
                continue;
            }
            // --ignore-route-errors: the vehicle keeps its route (it stops where the route breaks)
            std::fprintf(stderr, "Warning: Vehicle '%s' has no valid route.\n", veh[v].id.c_str());
        }
    }
}

// MSDevice_Routing::notifyEnter(NOTIFICATION_DEPARTED)
void Sim::routingDeparted(int v, RouteWS& ws) {
    Veh& x = veh[v];
    const Time prePeriod = std::max((Time)0, TIME2STEPS(opt.reroutePrePeriod));
    if (x.rerouteNextPre == NO_EVENT && prePeriod > 0 && now - x.depart > prePeriod) {
        // pre-insertion rerouting was disabled; reroute once since the insertion was delayed
        ws.staticEffort = false;
        ws.queryTime = STEPS2TIME(now);
        ws.prohibited = nullptr;
        reroute(v, true, ws, true);
    }
    x.rerouteNextPre = NO_EVENT;
    if (x.reroutePeriod > 0) {
        Time start = now + x.reroutePeriod;
        if (opt.rerouteSynchronize) {
            start -= start % x.reroutePeriod;
        }
        x.rerouteNext = start;
        rerouteQueue.push_back({start, v});
        std::push_heap(rerouteQueue.begin(), rerouteQueue.end(), std::greater<std::pair<Time, int>>());
    }
}

// MSDevice_Routing::wrappedRerouteCommandExecute (begin of step events)
void Sim::periodicReroutes() {
    if (!rtActive || rerouteQueue.empty()) {
        return;
    }
    std::vector<int>& due = rtDue;
    due.clear();
    auto later = std::greater<std::pair<Time, int>>();
    while (!rerouteQueue.empty() && rerouteQueue.front().first < now + DELTA_T) {
        std::pop_heap(rerouteQueue.begin(), rerouteQueue.end(), later);
        const std::pair<Time, int> ev = rerouteQueue.back();
        rerouteQueue.pop_back();
        Veh& x = veh[ev.second];
        if (x.rerouteNext != ev.first || (x.status != VehStatus::RUNNING && x.status != VehStatus::TELEPORTING
                                          && x.status != VehStatus::PARKING)) {
            continue;  // descheduled (arrived)
        }
        x.rerouteNext = nextRoutingDeadline(ev.first, x.reroutePeriod, now + DELTA_T);
        rerouteQueue.push_back({x.rerouteNext, ev.second});
        std::push_heap(rerouteQueue.begin(), rerouteQueue.end(), later);
        if (netUpdates && netUpdates->live.enabled && netUpdates->waiting.count(ev.second)) continue;
        // A congestion transfer still has a virtual lane and a current
        // route edge. Its periodic choice determines which lane can admit
        // it on this step. Construction holds have no such lane, and a
        // scheduled jump must retain its prescribed destination.
        if (isStopped(ev.second) || (x.status != VehStatus::RUNNING && !updates::isRoadTransfer(*this, ev.second))) {
            x.rerouteAfterStop = x.status == VehStatus::RUNNING;
        } else {
            due.push_back(ev.second);
        }
    }
    if (due.empty()) {
        return;
    }
    // (MSEventControl: equal times by the command's priority, the vehicle's numerical id, highest first)
    std::sort(due.begin(), due.end(), std::greater<int>());
    for (int i = 0; i < (int)due.size(); ++i) {
        veh[due[i]].preRank = i;  // (the order of their new routes, MSRailSignalControl NEWROUTE)
        veh[due[i]].preRankStep = now;
    }
    routingInitWeights();
    rerouteBatch(due, false);
}

Sim::RouteWS& Sim::routingScratch() {
    // Every worker must execute the declaration. Referencing an outer
    // block-scope thread_local directly from a task may bypass dynamic
    // initialization and destructor registration on the worker.
    thread_local RouteWS workspace;
    return workspace;
}

void Sim::rerouteBatch(const std::vector<int>& due, bool onInit) {
    // A reroute can change which lane supplies the next continuation
    // tie. Preserve event order for batches with such draws.
    const bool ordered = replay && std::any_of(due.begin(), due.end(),
        [&](int v) { return vt(v).lcContRight < 1; });
    ThreadPool::Batch batch(pool, due.size(), opt.parallelMinVehicles, ThreadPool::T_ROUTE);
    // The batch has one time/graph/weight snapshot. Share only a simple
    // departure's edge search. Apply position corrections, arrival, error
    // handling, history and each vehicle's route individually.
    if (!onInit || ordered || due.size() < 64 || railActive || hasRerouters() ||
            opt.weightsRandomFactor != 1. || !tazs.empty()) {
        pool.parallel_for(int(due.size()), [&](int i) {
            deviceReroute(due[i], onInit, routingScratch());
        }, ordered ? std::max(1, int(due.size())) : 4);
        return;
    }
    using Key = std::tuple<int, int, double, double, SVCPermissions, int>;
    struct Job { int vehicle; std::vector<int> path; };
    // Store one result per distinct destination only for repeated
    // sources. Unique origins keep the normal in-worker search path.
    constexpr int limit = 4096;
    for (int base = 0; base < int(due.size()); base += limit) {
        const int n = std::min(limit, int(due.size()) - base);
        std::map<Key, int> first;
        std::map<std::pair<int, int>, int> sinks;
        std::vector<int> group(n, -1);
        std::vector<Job> jobs;
        auto assign = [&](int leader, int i) {
            const int v = due[base + i], to = routes[veh[v].route].back();
            const auto [entry, added] = sinks.try_emplace({leader, to}, int(jobs.size()));
            if (added) jobs.push_back({v, {}});
            group[i] = entry->second;
        };
        for (int i = 0; i < n; ++i) {
            const int v = due[base + i];
            const auto& x = veh[v];
            if (!x.forceReroute || x.rerouteLast >= rtLastAdaptation || x.routeIdx || !x.stops.empty() ||
                    !x.exr().via.empty() || x.fromTaz >= 0 || x.toTaz >= 0 || x.exr().fullRoute >= 0) continue;
            const auto& path = routes[x.route];
            if (path.size() != 2 || path.front() == path.back()) continue;
            const Key key{path.front(), kin[v].type, x.speedFactor, vehMaxSpeed(v), x.vclass, x.routingMode};
            const auto [it, distinct] = first.try_emplace(key, i);
            if (distinct) continue;
            const int leader = it->second;
            if (group[leader] < 0) assign(leader, leader);
            assign(leader, i);
            ++sharedDepartureSearches;
        }
        RoadBatch trees;
        for (auto& job : jobs) {
            const auto& path = routes[veh[job.vehicle].route];
            trees.add(*this, path.front(), path.back(), routingProfile(job.vehicle), false, job.path);
        }
        trees.run(*this, pool);
        pool.parallel_for(n, [&](int i) {
            const auto* path = group[i] < 0 ? nullptr : &jobs[group[i]].path;
            deviceReroute(due[base + i], true, routingScratch(), path);
        }, 4);
    }
}

// MSDevice_Routing::notifyStopEnded (called from the parallel move planning: own vehicle only)
// MSDevice_Routing::notifyStopEnded never runs: the device returns false from notifyEnter at the departure
// (without separate turn weights), so the vehicle drops it from its move reminders
void Sim::routingStopEnded(int v) {
    (void)v;
}

// ---------------------------------------------------------------------------
// railway router (utils/router/RailwayRouter.h, RailEdge.h): trains may reverse on bidirectional tracks
// ---------------------------------------------------------------------------
namespace {
constexpr double REVERSAL_SLACK = POSITION_EPS + NUMERICAL_EPS;
constexpr double REVERSAL_PENALTY_FACTOR = 0.2;  // RailwayRouter::myReversalPenaltyFactor (1/v)
}

// RailwayRouter::getRailEdges / RailEdge::init (rail edge i < number of edges is network edge i)
void Sim::buildRailRouter() {
    rrEdges.clear();
    bool haveBidi = false;
    for (const Edge& e : net.edges) {
        haveBidi |= e.bidi >= 0;
    }
    if (!haveBidi) {
        return;  // MSNet::hasBidiEdges
    }
    // the network edges and the taz connectors keep their indices (numerical ids), the turnarounds follow
    const int nE = (int)net.edges.size();
    const int nNodes = (int)rtViaSucc.size();
    rrEdges.resize(nNodes);
    for (int e = 0; e < nNodes; ++e) {
        rrEdges[e].original = e;
    }
    const bool permitReversal = opt.reversalPenalty >= 0;
    for (int e = 0; e < nNodes; ++e) {
        for (const std::pair<int, int>& f : rtViaSucc[e]) {
            if (e < nE && f.first == net.edges[e].bidi) {
                if (!permitReversal) {
                    continue;
                }
                if (rrEdges[e].turnaround < 0) {
                    RailRouteEdge t;
                    t.maxLength = t.startLength = net.edges[e].length - REVERSAL_SLACK;
                    t.via.push_back({f.first, -1});
                    rrEdges[e].turnaround = (int)rrEdges.size();
                    rrEdges[e].via.push_back({rrEdges[e].turnaround, -1});
                    rrEdges.push_back(t);
                }
                rrEdges[rrEdges[e].turnaround].isVirtual = false;
                // ensure at least one virtual turnaround (at the start of the edge)
                const double initialDist = std::max(opt.railMaxTrainLength - net.edges[e].length, POSITION_EPS);
                rrAddVirtualTurns(e, f.first, initialDist, net.edges[e].length, {e});
            } else {
                rrEdges[e].via.push_back({f.first, f.second});
            }
        }
    }
}

static bool edgeConnectedTo(const std::vector<std::vector<std::pair<int, int>>>& viaSucc, int e, int dest) {
    for (const std::pair<int, int>& f : viaSucc[e]) {
        if (f.first == dest) {
            return true;
        }
    }
    return false;
}

// RailEdge::addVirtualTurns: trains longer than the edge back up over the predecessors before reversing
void Sim::rrAddVirtualTurns(int forward, int backward, double dist, double maxTrainLength, const std::vector<int>& replacement) {
    if (dist <= 0) {
        return;
    }
    const std::vector<int> preds = net.edges[forward].predecessors;
    for (int prev : preds) {
        if (prev == backward) {
            continue;
        }
        const int bidi = net.edges[prev].bidi;
        if (bidi >= 0 && edgeConnectedTo(rtViaSucc, backward, bidi)) {
            if (rrEdges[prev].turnaround < 0) {
                RailRouteEdge t;
                t.maxLength = t.startLength = net.edges[prev].length - REVERSAL_SLACK;
                t.via.push_back({bidi, -1});
                rrEdges[prev].turnaround = (int)rrEdges.size();
                rrEdges[prev].via.push_back({rrEdges[prev].turnaround, -1});
                rrEdges.push_back(t);
            }
            if (std::find(replacement.begin(), replacement.end(), prev) == replacement.end()) {
                RailRouteEdge& t = rrEdges[rrEdges[prev].turnaround];
                const double maxLength = net.edges[prev].length + maxTrainLength - REVERSAL_SLACK;
                if (maxLength > t.maxLength) {  // RailEdge::update
                    t.maxLength = maxLength;
                    t.replacement = replacement;
                }
                std::vector<int> replacement2{prev};
                replacement2.insert(replacement2.end(), replacement.begin(), replacement.end());
                rrAddVirtualTurns(prev, bidi, dist - net.edges[prev].length, maxTrainLength + net.edges[prev].length, replacement2);
            }
        }
    }
}

// RailEdge::insertOriginalEdges
void Sim::rrInsertOriginalEdges(int re, double length, std::vector<int>& into) const {
    const RailRouteEdge& r = rrEdges[re];
    if (r.original >= 0) {
        into.push_back(r.original);
        return;
    }
    double seen = r.startLength;
    int nPushed = 0;
    if (seen >= length && !r.isVirtual) {
        return;
    }
    for (int edge : r.replacement) {
        into.push_back(edge);
        nPushed++;
        seen += net.edges[edge].length - REVERSAL_SLACK;
        if (seen >= length && edgeConnectedTo(rtViaSucc, edge, net.edges[edge].bidi)) {
            break;
        }
    }
    const int last = (int)into.size() - 1;
    for (int i = 0; i < nPushed; i++) {
        into.push_back(net.edges[into[last - i]].bidi);
    }
}

// RailwayRouter::getTravelTimeStatic (the effort of the routing device)
double Sim::rrEffort(int re, int v, const RouteWS& ws) const {
    const auto driver = routingProfile(v);
    const RailRouteEdge& r = rrEdges[re];
    if (r.original >= 0) {
        return routingEffort(r.original, driver, ws);
    }
    if (r.isVirtual) {
        std::vector<int> repl;
        const double length = vt(v).length;
        rrInsertOriginalEdges(re, length, repl);
        repl.pop_back();  // the last edge is not used fully
        double seenDist = 0;
        double result = 0;
        for (int e : repl) {
            result += routingEffort(e, driver, ws);
            seenDist += net.edges[e].length;
        }
        const double lengthOnLastEdge = std::max(0.0, length - seenDist);
        return result + opt.reversalPenalty + lengthOnLastEdge * REVERSAL_PENALTY_FACTOR;
    }
    return opt.reversalPenalty;
}

// DijkstraRouter on the rail edges (RailEdge::prohibits, RailEdge::getViaSuccessors(vClass))
bool Sim::rrDijkstra(int from, int to, int v, std::vector<int>& into, RouteWS& ws) const {
    const auto driver = routingProfile(v);
    const double vehLength = vt(v).length;
    auto prohibits = [&](int re) {
        const RailRouteEdge& r = rrEdges[re];
        return vehLength > r.maxLength || (r.original >= 0 && routeProhibited(r.original, driver, ws));
    };
    if (prohibits(from) || prohibits(to)) {
        return false;
    }
    const int n = (int)rrEdges.size();
    if ((int)ws.rrEffort.size() != n) {
        ws.rrEffort.assign(n, UNREACHED);
        ws.rrPrev.assign(n, -1);
        ws.rrVisited.assign(n, 0);
        ws.rrTouched.clear();
    }
    for (int e : ws.rrTouched) {
        ws.rrEffort[e] = UNREACHED;
        ws.rrPrev[e] = -1;
        ws.rrVisited[e] = 0;
    }
    ws.rrTouched.clear();
    ws.rrHeap.clear();
    auto cmp = [&](int a, int b) {
        if (ws.rrEffort[a] == ws.rrEffort[b]) {
            return a > b;
        }
        return ws.rrEffort[a] > ws.rrEffort[b];
    };
    const SVCPermissions vc = veh[v].vclass;
    ws.rrEffort[from] = 0;
    ws.rrTouched.push_back(from);
    ws.rrHeap.push_back(from);
    while (!ws.rrHeap.empty()) {
        const int m = ws.rrHeap.front();
        ws.rrVisited[m] = 1;
        if (m == to) {
            const size_t first = into.size();
            for (int e = m; e >= 0; e = ws.rrPrev[e]) {
                into.push_back(e);
            }
            std::reverse(into.begin() + (long)first, into.end());
            return true;
        }
        std::pop_heap(ws.rrHeap.begin(), ws.rrHeap.end(), cmp);
        ws.rrHeap.pop_back();
        const double base = ws.rrEffort[m] + rrEffort(m, v, ws)
                            + (rrEdges[m].original >= 0 ? prohibitionDelay(rrEdges[m].original, driver, ws, ws.queryTime + ws.rrEffort[m]) : 0.);
        const int orig = rrEdges[m].original;
        for (const std::pair<int, int>& f : rrEdges[m].via) {
            const int succOrig = rrEdges[f.first].original;
            if (orig >= 0 && succOrig >= 0 && orig < (int)net.edges.size() && succOrig < (int)net.edges.size()
                    && net.allowedLanes(orig, succOrig, vc, veh[v].ignoreTransientPermissions()) == nullptr) {
                continue;
            }
            if (prohibits(f.first)) {
                continue;
            }
            const double effort = routeViaEffort(f.second, driver, ws, ws.queryTime + base, base);
            const int s = f.first;
            const double old = ws.rrEffort[s];
            if (!ws.rrVisited[s] && effort < old) {
                ws.rrEffort[s] = effort;
                ws.rrPrev[s] = m;
                if (old == UNREACHED) {
                    ws.rrTouched.push_back(s);
                    ws.rrHeap.push_back(s);
                    std::push_heap(ws.rrHeap.begin(), ws.rrHeap.end(), cmp);
                } else {
                    std::push_heap(ws.rrHeap.begin(), std::find(ws.rrHeap.begin(), ws.rrHeap.end(), s) + 1, cmp);
                }
            }
        }
    }
    return false;
}

// RailwayRouter::_compute: a train starting on a short edge may reverse behind it (the virtual turnaround
// lies backwards along the track)
bool Sim::railRouteCompute(int from, int to, int v, std::vector<int>& into, RouteWS& ws, bool avoidUnsafeBackTracking) const {
    const double vehLength = vt(v).length;
    std::vector<double> backLengths;
    std::vector<int> backEdges;
    const bool connector = from >= (int)net.edges.size();  // a taz connector (no length, no predecessors)
    double backDist = opt.reversalPenalty >= 0 && !connector ? vehLength - net.edges[from].length : 0;
    int start = from;
    while (backDist > 0) {
        // getStraightPredecessor
        int prev = -1;
        if ((int)into.size() > (int)backLengths.size()) {
            prev = into[into.size() - 1 - backLengths.size()];
        } else {
            for (int cand : net.edges[start].predecessors) {
                if (!net.edges[cand].internal && net.edges[cand].bidi != start) {
                    if (prev < 0) {
                        prev = cand;
                    } else {
                        prev = -2;
                        break;
                    }
                }
            }
        }
        if (prev < 0 || size_t(prev) >= net.edges.size()) {
            break;
        }
        backDist -= net.edges[prev].length;
        if (avoidUnsafeBackTracking && net.edges[prev].successors.size() > 1) {
            bool foundSwitch = false;
            for (int succ : net.edges[prev].successors) {
                if (succ != start && succ != net.edges[prev].bidi) {
                    foundSwitch = true;
                    break;
                }
            }
            if (foundSwitch) {
                break;
            }
        }
        backLengths.push_back(net.edges[prev].length + (backLengths.empty() ? std::min(vehLength, net.edges[from].length) : backLengths.back()));
        backEdges.push_back(prev);
        start = prev;
    }
    std::vector<int> intoTmp;
    bool success = rrDijkstra(start, to, v, intoTmp, ws);
    if (success) {
        const size_t intoSize = into.size();
        int backIndex = (int)backLengths.size();
        for (int re : intoTmp) {
            if (rrEdges[re].original >= 0) {
                backIndex--;
            }
            // prevent premature reversal on a back edge (extend the train length)
            const double length = backIndex >= 0 ? backLengths[backIndex] : vehLength;
            rrInsertOriginalEdges(re, length, into);
        }
        if (!backEdges.empty()) {
            // The destination may itself be behind the front of a long
            // train. A path ending inside its footprint is not a valid
            // continuation. Verify the entire virtual prefix first.
            const auto first = into.begin() + intoSize;
            if (into.size() - intoSize <= backEdges.size() ||
                    !std::equal(backEdges.rbegin(), backEdges.rend(), first) ||
                    into[intoSize + backEdges.size()] != from) {
                into.resize(intoSize);
                if (!avoidUnsafeBackTracking) {
                    return railRouteCompute(from, to, v, into, ws, true);
                }
                if (!opt.noWarnings)
                    std::fprintf(stderr, "Warning: Railway routing failure due to turn-around on short edge '%s' for vehicle '%s'.\n",
                                 net.edges[from].id.c_str(), veh[v].id.c_str());
                return false;
            }
            into.erase(first, first + backEdges.size());
        }
        if (ws.prohibited != nullptr) {
            for (size_t i = intoSize; i < into.size(); ++i) {
                for (const RouterProhibition& p : *ws.prohibited) {
                    if (p.edge == into[i]) {
                        into.erase(into.begin() + (long)intoSize, into.end());
                        return false;
                    }
                }
            }
        }
    }
    return success;
}

}  // namespace ps
