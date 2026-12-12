// Adapted from Eclipse SUMO 1.28.0 MSInductLoop::{notifyEnter, notifyMove,
// notifyLeave, collectVehiclesOnDet, writeXMLOutput} (DLR, EPL-2.0). See NOTICE.
#include "model.hpp"

namespace ps {
void InductionLoop::enter(const Sim& s, int v, double at) {
    if (!types.empty() && !types.count(s.vt(v).id)) return;
    present[v] = at;
    ++entered;
}

void InductionLoop::leave(const Sim& s, int v, double at, bool early) {
    const auto it = present.find(v);
    if (it == present.end()) return;
    const double entry = it->second;
    present.erase(it);
    lastLeave = at;
    const double size = s.vt(v).length;
    const double rate = (size + (end - pos)) / std::max(at - entry, NUMERICAL_EPS);
    occupied += std::min(at - std::max(STEPS2TIME(start), entry), STEPS2TIME(s.now + DELTA_T - start));
    if (!early) {
        ++passed;
        speed += rate;
        inverse += 1 / rate;
        length += size;
    }
    if (s.opt.interactive()) recent.push_back({v, entry, at, rate, early});
}

void InductionLoop::move(const Sim& s, const SensorMove& m) {
    const int v = m.veh;
    const Kin& k = s.kin[v];
    const double next = k.pos + m.offset;
    if (next < pos) return;
    const Veh& x = s.veh[v];
    const double prev = k.pos - x.lastStepDist + m.offset;
    const double now = STEPS2TIME(s.now);
    if (prev < pos) enter(s, v, now + cf::passingTime(prev, pos, next, x.prevSpeed, k.speed));
    const double size = s.vt(v).length;
    if (next - size > end && !present.empty()) {
        if (prev - size <= end) {
            leave(s, v, now + cf::passingTime(prev - size, end, next - size, x.prevSpeed, k.speed), false);
        } else {
            present.erase(v);
        }
    }
}

void InductionLoop::flush(const Sim& s, Time until, bool closing) {
    if (s.opt.interactive()) {
        // The ID query includes departures exactly at the last step boundary.
        recent.erase(std::remove_if(recent.begin(), recent.end(), [&](const Passage& p) {
            return p.exit < STEPS2TIME(until - DELTA_T);
        }), recent.end());
    }
    if (until <= start || (!closing && until - start < period)) return;
    const double duration = STEPS2TIME(until - start);
    if (out) {
        for (const auto& item : present) occupied += STEPS2TIME(until) - std::max(STEPS2TIME(start), item.second);
        const int precision = sumoPrecision();
        std::fprintf(out, "    <interval begin=\"%s\" end=\"%s\" id=\"%s\" nVehContrib=\"%d\" flow=\"%.*f\""
                          " occupancy=\"%.*f\" speed=\"%.*f\" harmonicMeanSpeed=\"%.*f\" length=\"%.*f\" nVehEntered=\"%d\"/>\n",
                     formatSumoTime(STEPS2TIME(start)).c_str(), formatSumoTime(STEPS2TIME(until)).c_str(),
                     xmlEscape(id).c_str(), passed, precision, passed / duration * 3600., precision, occupied * (100. / duration),
                     precision, passed ? speed / passed : -1, precision, passed ? passed / inverse : -1,
                     precision, passed ? length / passed : -1, entered);
    }
    start = until;
    entered = passed = 0;
    occupied = speed = inverse = length = 0;
}

InductionLoop::Reading InductionLoop::read(const Sim& s) const {
    Reading value;
    const double from = STEPS2TIME(s.now - DELTA_T), now = STEPS2TIME(s.now);
    double totalSpeed = 0, totalLength = 0;
    int count = 0;
    const auto sample = [&](int v, double rate) {
        ++count;
        totalSpeed += rate;
        totalLength += s.vt(v).length;
    };
    // MSInductLoop uses the exit time for IDs, but the entry time for means.
    for (const auto& p : recent) {
        value.ids.push_back(s.veh[p.veh].id);
        if (p.entry >= from && !p.early) {
            sample(p.veh, p.speed);
            value.occupancy += std::min(p.exit, now) - p.entry;
        }
    }
    for (const auto& [v, at] : present) {
        value.ids.push_back(s.veh[v].id);
        if (at >= from) sample(v, s.kin[v].speed);
        value.occupancy += now - std::max(from, at);
    }
    if (count) {
        value.speed = totalSpeed / count;
        value.length = totalLength / count;
    }
    value.occupancy = value.occupancy / TS * 100.;
    value.since = present.empty() ? now - lastLeave : 0;
    return value;
}
}  // namespace ps
