// Optional transformations of an isolated, already decoded checkpoint.
#include "state.hpp"
#include "net_update.hpp"

namespace ps::state {
namespace {
void remove(Sim& s, int i) {
    auto& x = s.veh[i];
    if (x.status == VehStatus::ARRIVED || x.status == VehStatus::REMOVED) return;
    if (s.railActive || s.sublane || !s.persons.empty() || x.departTriggered || s.isStopped(i) ||
        (x.status != VehStatus::PENDING && x.status != VehStatus::RUNNING))
        throw std::runtime_error("load-state.remove-vehicles requires an ordinary pending or moving road vehicle: " + x.id);
    auto erase = [i](auto& v) { v.erase(std::remove(v.begin(), v.end(), i), v.end()); };
    if (x.status == VehStatus::RUNNING) {
        s.removeFromNet(i, DWR_TELEPORT);
        auto& lane = s.lanes[s.kin[i].lane];
        erase(lane.vehs);
        lane.brutto -= s.vt(i).lengthWithGap();
        lane.netto -= s.vt(i).length;
        for (auto& l : s.lanes) erase(l.partials);
        for (auto& loop : s.sensors.loops) loop.present.erase(i);
        for (auto& entry : s.delaySignals)
            for (auto& area : entry.second.areas) area.occupants.erase(i);
        for (auto& entry : s.signalAreas) {
            entry.second.view.occupants.erase(i);
            entry.second.halted.erase(i);
        }
        for (auto& entry : s.arrivalLoops) erase(entry.second);
        erase(s.running);
        --s.nInserted;
    } else {
        erase(s.pending);
        erase(s.clientDepartures);
    }
    erase(s.loadedEvents);
    erase(s.departedEvents);
    s.loadedVehicles.erase(x.id);
    s.waitIntervals.erase(i);
    if (s.netUpdates) {
        s.netUpdates->waiting.erase(i);
        s.netUpdates->live.trips.erase(i);
        s.netUpdates->departureIDs.erase(i);
        auto& contacts = s.netUpdates->constructionContacts;
        for (auto it = contacts.begin(); it != contacts.end(); ) {
            if (it->first == i || it->second == i) it = contacts.erase(it);
            else ++it;
        }
    }
    x.status = VehStatus::REMOVED;
    x.lf.clear();
}

void shift(Sim& s, Time by) {
    if (s.sublane || s.railActive || !s.persons.empty() || !s.transfer.empty() || s.rtActive || s.hasRerouters()
        || std::any_of(s.net.tls.begin(), s.net.tls.end(), [](const auto& t) { return t.type != "static"; })
        || s.sensors.hasOutputs() || !s.programSchedules.empty() || !s.loops.empty()
        || !s.signalAreas.empty() || !s.arrivalLoops.empty()
        || !s.client.subscriptions.empty())
        throw std::runtime_error("load-state.offset supports ordinary roads and fixed-time signals only");
    auto shiftTime = [by](Time& t) {
        if (t != TIME_MAX && t != NO_EVENT && t != -TIME_MAX) t -= by;
    };
    for (auto& x : s.veh) {
        if (x.status == VehStatus::REMOVED || x.status == VehStatus::ARRIVED) continue;
        if (x.control() || x.departTriggered) throw std::runtime_error("load-state.offset: controlled or triggered vehicle");
        x.depart -= by;
        if (x.status == VehStatus::RUNNING) {
            x.departTime -= STEPS2TIME(by);
            shiftTime(x.lastActionTime);
            shiftTime(x.junctionEntryTime);
            shiftTime(x.junctionConflictEntryTime);
            shiftTime(x.junctionEntryTimeNeverYield);
            for (auto& d : x.lf) shiftTime(d.arrivalTime);
        }
        if (auto* extra = x.exq()) shiftTime(extra->collisionImmuneUntil);
        for (auto& stop : x.stops) {
            if (stop.until >= 0) shiftTime(stop.until);
            if (stop.started >= 0) shiftTime(stop.started);
            if (stop.arrival >= 0) shiftTime(stop.arrival);
        }
    }
    for (auto& entry : s.waitIntervals)
        for (auto& interval : entry.second) { interval.first -= by; interval.second -= by; }
    for (auto& list : s.approaching)
        for (auto& a : list) { shiftTime(a.arrivalTime); shiftTime(a.leavingTime); }
    for (auto& r : s.tlsRT) {
        shiftTime(r.nextSwitch);
        for (auto& t : r.lastSwitch) shiftTime(t);
        for (auto& t : r.lastEnd) shiftTime(t);
    }
    for (auto& l : s.net.links) shiftTime(l.lastStateChange);
    for (auto& e : s.scheduledEdits) shiftTime(e.first);
    for (auto& e : s.xmlLoads) shiftTime(e.at);
    shiftTime(s.nextBuildTime);
    shiftTime(s.routeLastDepart);
    shiftTime(s.edLastEnd);
}
}  // namespace

void adjust(Sim& s, Time time) {
    const auto& o = s.opt.state;
    if (!o.remove.empty()) {
        const std::set<std::string> ids(o.remove.begin(), o.remove.end());
        for (size_t i = 0; i < s.veh.size(); ++i) if (ids.count(s.veh[i].id)) remove(s, int(i));
    }
    if (o.offsetSet) {
        if (o.offset) shift(s, o.offset);
        s.now = o.beginSet ? TIME2STEPS(s.opt.begin) : time;
        s.opt.begin = STEPS2TIME(s.now);
    }
}
}  // namespace ps::state
