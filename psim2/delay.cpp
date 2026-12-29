// Built-in delay-based junction control. Adapted from Eclipse SUMO 1.28.0
// MSDelayBasedTrafficLightLogic and MSE2Collector (DLR and contributors, EPL-2.0).
#include "actuated.hpp"
#include "scene.hpp"
#include <sstream>
#include <set>

namespace ps {
namespace {
// Extend upstream on unbranched approaches only. A different signal or a
// split upstream defines its own detection area. Offsets include internal links.
DelayArea makeArea(const Network& net, int endLane, double range) {
    DelayArea area;
    area.lane = endLane;
    int l = endLane;
    std::set<int> visited;
    while (visited.insert(l).second) {
        const Lane& lane = net.lanes[l];
        area.length += lane.length;
        area.segments.emplace_back(l, area.length);
        if (area.length >= range || lane.incoming.size() != 1) break;
        const int link = net.correspondingEntryLink(lane.incoming.front().link);
        if (net.links[link].tls >= 0 || lane.logicalPred < 0) break;
        l = lane.logicalPred;
        if (net.lanes[l].links.size() != 1) break;
    }
    area.length = std::min(area.length, range);
    return area;
}

// Only the part of the most recent step inside the detection area counts.
// A newly inserted vehicle is visible immediately but has not moved yet.
double sampleLoss(const Sim& s, int v, double distanceInside) {
    const Veh& x = s.veh[v];
    const Kin& k = s.kin[v];
    if (TIME2STEPS(x.departTime) == s.now || x.transferTime == s.now) return 0;
    if (x.lastStepDist <= 0) return TS;
    const double old = distanceInside - x.lastStepDist;
    const double enter = old < 0 ? cf::passingTime(old, 0, distanceInside, x.prevSpeed, k.speed) : 0;
    const double v1 = cf::speedAfterTime(enter, x.prevSpeed, x.lastStepDist);
    const double v2 = cf::speedAfterTime(TS, x.prevSpeed, x.lastStepDist);
    const double maxSpeed = std::max(s.laneVehMaxSpeed(k.lane, v), NUMERICAL_EPS);
    return std::max(0., (TS - enter) * (maxSpeed - (v1 + v2) / 2) / maxSpeed);
}

void sampleArea(const Sim& s, DelayArea& area, const std::vector<std::string>& types) {
    decltype(area.occupants) seen;
    auto observe = [&](int v, double distance) {
        if (distance >= area.length || distance <= -s.vt(v).length) return;
        if (!types.empty() && std::find(types.begin(), types.end(), s.vt(v).id) == types.end()) return;
        const auto old = area.occupants.find(v);
        const double prior = old == area.occupants.end() ? 0 : old->second.second;
        const double loss = distance > 0 ? sampleLoss(s, v, area.length - distance) : 0;
        seen.try_emplace(v, distance, prior + loss);
    };
    for (const auto& [l, end] : area.segments) {
        const auto& lane = s.lanes[l];
        for (auto i = lane.vehs.rbegin(); i != lane.vehs.rend(); ++i) {
            const double distance = end - s.kin[*i].pos;
            if (distance >= area.length) break;
            observe(*i, distance);
        }
        // A rear still on the detector blocks the empty-road exception. A
        // vehicle spanning two monitored lanes is counted once, by its head.
        for (int v : lane.partials)
            if (!seen.count(v)) observe(v, end - (s.backPositionOnLane(v, l) + s.vt(v).length));
    }
    area.occupants.swap(seen);
}
}  // namespace

void Sim::initDelay(int t) {
    const auto& d = net.tls[t];
    DelaySignal& delay = delaySignals[t];
    const double range = sceneNumber(d.param("detectorRange", std::to_string(opt.tlsDelayRange)), "detector range");
    if (range <= 0) throw std::runtime_error("expected a positive delay detector range at " + d.id);
    delay.minLoss = sceneNumber(d.param("minTimeloss", "1"), "delay threshold");
    const std::string extend = d.param("extendMaxDur", "false");
    delay.extend = extend == "1" || extend == "true" || extend == "yes" || extend == "on";
    std::istringstream list(d.param("vTypes", ""));
    for (std::string type; list >> type;) delay.types.push_back(type);
    bool advances = false;
    for (const auto& p : d.phases) {
        if (p.minDur < 0 || p.maxDur < p.minDur ||
                p.earliestEnd == Phase::OVERRIDE || p.latestEnd == Phase::OVERRIDE)
            throw std::runtime_error("invalid delay-based phase limits at " + d.id);
        advances |= p.minDur > 0;
    }
    if (!advances) throw std::runtime_error("delay-based cycle has no positive minimum at " + d.id);
    std::map<int, size_t> detectors;
    for (int i = 0; i < int(d.lanes.size()); ++i) {
        for (int l : d.lanes[i]) {
            const Lane& lane = net.lanes[l];
            if (!(lane.permissions & ~VC_PEDESTRIAN)) continue;
            if (!d.param(lane.id, "").empty())
                throw std::runtime_error("custom lane-area detector at " + d.id + " is not supported");
            const auto [entry, added] = detectors.emplace(l, delay.areas.size());
            if (added) delay.areas.push_back(makeArea(net, l, range));
            auto& indices = delay.areas[entry->second].indices;
            if (indices.empty() || indices.back() != i) indices.push_back(i);
        }
    }
}

// A single ordered reduction after movements and insertions. No calls or
// per-vehicle storage on networks without delay-based controllers.
void Sim::sampleDelays() {
    for (auto& [t, delay] : delaySignals)
        for (auto& area : delay.areas) sampleArea(*this, area, delay.types);
}

Time Actuated::tryDelaySwitch(const DelaySignal& delay) {
    const Phase& phase = d.phases[r.step];
    const Time start = r.lastSwitch[r.step];
    const Time spent = s.now - start;
    if (phase.isGreenPhase()) {
        const Time left = std::max<Time>(0, phase.maxDur - spent);
        const bool mayProlong = latest() > 0;
        bool othersEmpty = true;
        Time extra = std::max<Time>(0, phase.minDur - spent);
        for (const DelayArea& area : delay.areas) {
            if (area.occupants.empty()) continue;
            bool green = false;
            for (int i : area.indices) {
                const char light = phase.state[i];
                if (light == 'G' || light == 'g') green = true;
                else othersEmpty = false;
            }
            const double limit = s.net.lanes[area.lane].speed;
            if (!green || !mayProlong || !left || limit <= 0) continue;
            for (const auto& [v, reading] : area.occupants) {
                if (reading.second <= delay.minLoss || reading.first <= 0) continue;
                const double travel = reading.first / limit;
                if (travel > STEPS2TIME(left) + .001) continue;
                const Time eta = TIME2STEPS(travel);
                if (eta <= left) extra = std::max(extra, eta);
            }
        }
        if (othersEmpty) extra = std::max(extra, TIME2STEPS(1));
        if (!othersEmpty || !delay.extend) extra = std::min(extra, left);
        if (extra > 0) return extra;
    }
    r.step = (r.step + 1) % int(d.phases.size());
    r.lastSwitch[r.step] = s.now;
    return std::max(d.phases[r.step].minDur, earliest(start));
}
}  // namespace ps
