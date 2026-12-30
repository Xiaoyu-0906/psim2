// Fixed-time logic variants and WAUT. Adapted from Eclipse SUMO 1.28.0
// MSTLLogicControl, MSSimpleTrafficLightLogic and MSOffTrafficLightLogic
// (DLR and contributors, EPL-2.0). See NOTICE.
#include "traci.hpp"
#include "scene.hpp"
#include <set>

namespace ps {
namespace {
using wire::Error;

Time cycleLength(const std::vector<Phase>& phases) {
    Time cycle = 0;
    for (const auto& phase : phases) {
        if (phase.duration < 0 || phase.duration > TIME_MAX - cycle) throw Error("Invalid signal cycle length");
        cycle += phase.duration;
    }
    if (!cycle) throw Error("Empty signal cycle");
    return cycle;
}

template<class Program>
Time switchPosition(const Program& program) {
    for (auto i = program.params.rbegin(); i != program.params.rend(); ++i) {
        if (i->first != "GSP") continue;
        const Time position = optionTime(i->second, "GSP");
        if (position < 0) throw Error("Negative GSP");
        return position % cycleLength(program.phases);
    }
    return 0;
}

int phaseAt(const std::vector<Phase>& phases, Time& position) {
    int phase = 0;
    while (position >= phases.at(phase).duration) position -= phases.at(phase++).duration;
    return phase;
}

Time positionOf(const std::vector<Phase>& phases, const TLSRT& runtime, Time now) {
    Time position = now - runtime.lastSwitch.at(runtime.step);
    for (int j = 0; j < runtime.step; ++j) position += phases.at(j).duration;
    return position;
}
}  // namespace

std::string Sim::offState(const TLSDef& signal) const {
    std::string state;
    for (const auto& links : signal.links) {
        bool minor = false, allway = false;
        for (int link : links) {
            minor |= net.links[link].offState == LS_OFF_BLINKING;
            allway |= net.links[link].offState == LS_ALLWAY_STOP;
        }
        state += allway ? char(LS_ALLWAY_STOP) : minor ? char(LS_OFF_BLINKING) : char(LS_OFF_NOSIGNAL);
    }
    return state;
}

void Sim::initProgramVariants() {
    for (int i = 0; i < (int)net.tls.size(); ++i) {
        for (const auto& def : net.tls[i].alternatives) {
            if (def.phases.empty()) continue;
            TraciProgram p{def.programID, traciSignalType(def), def.phases, def.params, {}};
            const Time cycle = cycleLength(p.phases);
            Time offset = (now % cycle - def.offset % cycle) % cycle;
            if (offset < 0) offset += cycle;
            p.runtime.step = phaseAt(p.phases, offset);
            p.runtime.lastSwitch.assign(p.phases.size(), now);
            p.runtime.lastEnd.assign(p.phases.size(), now);
            p.runtime.nextSwitch = now + p.phases[p.runtime.step].duration - offset;
            client.inactivePrograms.emplace(std::make_pair(i, p.id), std::move(p));
        }
    }
}

TraciProgram Sim::activeProgram(int i) const {
    const auto& d = net.tls.at(i);
    return {d.programID, traciSignalType(d), d.phases, d.params, tlsRT.at(i)};
}

void Sim::advanceProgram(TraciProgram& p, Time until) {
    // Inactive fixed-time programs run on their own clock. A client request
    // precedes this step's clock ticks, a WAUT decision follows them.
    if (p.type != tc::TRAFFICLIGHT_TYPE_STATIC || p.phases.empty()) return;
    auto& rt = p.runtime;
    if (rt.nextSwitch >= until) return;
    if (p.id == "off" && p.phases.size() == 1) {
        const Time interval = 120 * DELTA_T;
        rt.nextSwitch += ((until - rt.nextSwitch - 1) / interval + 1) * interval;
        rt.switchAdjustment = -(DELTA_T - (until - (rt.nextSwitch - interval)) % DELTA_T) % DELTA_T;
        return;
    }
    // No intermediate events are observable. Retain a complete last
    // cycle to populate every lastSwitch value after a long inactive gap.
    const Time elapsed = until - rt.nextSwitch;
    if (elapsed > TIME2STEPS(60) &&
            std::all_of(p.phases.begin(), p.phases.end(), [](const Phase& phase) { return phase.next.empty(); })) {
        const Time cycle = cycleLength(p.phases);
        if (elapsed / cycle > 1) rt.nextSwitch += (elapsed / cycle - 1) * cycle;
    }
    while (rt.nextSwitch < until) {
        const auto& phase = p.phases.at(rt.step);
        rt.step = phase.next.empty() ? (rt.step + 1) % (int)p.phases.size() : phase.next.front();
        // Record the step containing the event just like an active program.
        rt.lastSwitch.at(rt.step) = rt.nextSwitch - (DELTA_T - (until - rt.nextSwitch) % DELTA_T) % DELTA_T;
        rt.repeatSwitch(rt.lastSwitch[rt.step], p.phases.at(rt.step).duration);
    }
}

void Sim::activateProgram(int index, const TraciProgram& p) {
    auto& d = net.tls.at(index);
    auto& r = tlsRT.at(index);
    const bool changed = !p.phases.empty() &&
        (d.phases.empty() || d.phases.at(r.step).state != p.phases.at(p.runtime.step).state);
    if (d.programID != p.id) client.inactivePrograms[{index, d.programID}] = activeProgram(index);
    client.inactivePrograms.erase({index, p.id});
    d.programID = p.id;
    d.type = p.type == tc::TRAFFICLIGHT_TYPE_ACTUATED ? "actuated" : "static";
    d.phases = p.phases;
    d.params = p.params;
    r = p.runtime;
    if (changed) r.lastSwitch.at(r.step) = now;
    setTLSignals(index);
}

void Sim::selectProgram(int index, const std::string& id, Time until, SwitchProcedure procedure) {
    auto& d = net.tls.at(index);
    const bool align = procedure != SwitchProcedure::Direct;
    if (id == d.programID && !align) return;
    auto it = client.inactivePrograms.find({index, id});
    const bool createOff = id == "off" && id != d.programID && it == client.inactivePrograms.end();
    TraciProgram p;
    if (id == d.programID) p = activeProgram(index);
    else if (it != client.inactivePrograms.end()) p = it->second;
    else if (id == "off") {
        const Time cycle = TIME2STEPS(120);
        p.id = id;
        p.phases = {Phase{cycle, cycle, cycle, offState(d)}};
        p.runtime.lastSwitch = {now};
        p.runtime.lastEnd = {-1};
        // MSOffTrafficLightLogic creates a command at absolute time zero,
        // including when a live client first requests it much later.
        if (until > now) {
            const Time interval = 120 * DELTA_T;
            p.runtime.nextSwitch = ((until - 1) / interval + 1) * interval;
            p.runtime.switchAdjustment = now + interval - p.runtime.nextSwitch;
        }
    } else {
        throw Error("Unknown program '" + id + "' for traffic light '" + d.id + "'");
    }
    if (p.type == tc::TRAFFICLIGHT_TYPE_DELAYBASED)
        throw Error("Activating a secondary delay-based program is not implemented by psim2");
    if (p.type == tc::TRAFFICLIGHT_TYPE_ACTUATED && !p.runtime.actuated)
        throw Error("Activating an imported secondary actuated program is not implemented by psim2");
    if (!createOff) advanceProgram(p, until);
    if (align && id != "off") {
        Time position = switchPosition(p);
        Time extension = 0;
        if (procedure == SwitchProcedure::SynchronizedGSP) {
            extension = position - positionOf(p.phases, p.runtime, now);
            if (extension < 0) extension += cycleLength(p.phases);
        }
        const int step = phaseAt(p.phases, position);
        if (p.runtime.step != step) p.runtime.lastSwitch.at(step) = now;
        p.runtime.step = step;
        p.runtime.scheduleSwitch(now + p.phases[step].duration - position + extension);
    }
    activateProgram(index, p);
    // initWautSwitch creates "off" before check2Switch. It is already
    // active at that switch, so SUMO keeps the initial unknown start (-1 ms).
    if (createOff && until > now) tlsRT.at(index).lastSwitch[0] = -1;
}

void Sim::loadProgramSchedule(const std::vector<std::string>& row) {
    if (row.size() % 2) throw Error("Expected pairs of WAUT times and program IDs");
    auto& plan = programSchedules.emplace_back();
    plan.id = sceneToken(row[1]);
    plan.signal = sceneId(net.tlsIdx, sceneToken(row[2]), "WAUT traffic light");
    plan.initial = sceneToken(row[3]);
    if (row[4] == "GSP") plan.procedure = SwitchProcedure::GSP;
    else if (row[4] == "GSP_SYNC") plan.procedure = SwitchProcedure::SynchronizedGSP;
    else if (row[4] != "JustSwitch") throw Error("Unsupported WAUT procedure " + row[4]);
    plan.period = sceneInteger<Time>(row[5], "WAUT period");
    if (plan.period < 0 || plan.period >= TIME_MAX) throw Error("Invalid WAUT period");
    for (size_t j = 6; j < row.size(); j += 2) {
        const Time at = sceneInteger<Time>(row[j], "WAUT time");
        if (at < 0 || at >= TIME_MAX || (plan.period && at >= plan.period) ||
                (!plan.events.empty() && at <= plan.events.back().first))
            throw Error("Invalid WAUT switch order or time");
        plan.events.emplace_back(at, sceneToken(row[j + 1]));
    }
}

void Sim::initProgramSchedules() {
    if (opt.tlsAllOff) throw Error("WAUT with --tls.all-off is not supported");
    initProgramVariants();
    std::set<int> bound;
    for (auto& plan : programSchedules) {
        const int t = plan.signal;
        const auto& d = net.tls.at(t);
        if (!bound.insert(t).second) throw Error("Multiple WAUT bindings for TLS '" + d.id + "'");
        auto validate = [&](const SignalProgram& def) {
            if (def.type != "static" || def.phases.empty()) throw Error("WAUT requires static programs for " + d.id);
            if (plan.procedure != SwitchProcedure::Direct) switchPosition(def);
        };
        validate(d);
        for (const auto& def : d.alternatives) validate(def);
        auto check = [&](const std::string& program) {
            if (program != d.programID && program != "off" && !client.inactivePrograms.count({t, program}))
                throw Error("Unknown program '" + program + "' in WAUT '" + plan.id + "'");
        };
        check(plan.initial);
        std::string initial = plan.initial;
        for (const auto& [when, target] : plan.events) {
            check(target);
            if (when <= now) initial = target;
            if (when < now) ++plan.cursor;
        }
        if (plan.cursor < plan.events.size()) plan.due = plan.events[plan.cursor].first;
        selectProgram(t, initial, now);
    }
    refreshProgramEvent();
}

void Sim::refreshProgramEvent() {
    nextProgramEvent = TIME_MAX;
    for (const auto& plan : programSchedules)
        nextProgramEvent = std::min(nextProgramEvent, plan.pending.empty() ? plan.due : now);
}

void ProgramSchedule::advance(Time now) {
    // MSEventControl schedules the repeat relative to the previous event's
    // precise time. initWautSwitch computes the interval from the current
    // step boundary. Keep both clocks when an event falls between steps.
    const Time remainder = due - now;
    if (++cursor == events.size()) {
        if (!period) {
            due = TIME_MAX;
            return;
        }
        if (period > TIME_MAX - cycleStart) throw Error("WAUT period exceeds the simulation clock");
        cycleStart += period;
        cursor = 0;
    }
    const Time offset = events[cursor].first;
    if (offset > TIME_MAX - cycleStart - remainder) throw Error("WAUT event time overflow");
    if (cycleStart + offset <= now) {
        // A non-positive repeat interval removes the command.
        due = TIME_MAX;
        cursor = events.size();
    } else {
        due = cycleStart + offset + remainder;
    }
}

void Sim::stepProgramSchedules() {
    const Time until = now + DELTA_T;
    for (auto& plan : programSchedules) {
        const int t = plan.signal;
        const auto& d = net.tls.at(t);
        while (plan.due < until) {
            plan.pending.emplace_back(plan.cursor, d.programID);
            plan.advance(now);
        }
        for (auto it = plan.pending.begin(); it != plan.pending.end();) {
            const auto& [event, from] = *it;
            if (plan.procedure != SwitchProcedure::Direct) {
                bool ready;
                if (d.programID == from) {
                    ready = positionOf(d.phases, tlsRT.at(t), now) == switchPosition(d);
                } else {
                    auto& previous = client.inactivePrograms.at({t, from});
                    advanceProgram(previous, until);
                    ready = positionOf(previous.phases, previous.runtime, now) == switchPosition(previous);
                }
                if (!ready) { ++it; continue; }
            }
            // Explicit online colors remain in control until the client releases them.
            if (d.programID != "online") selectProgram(t, plan.events.at(event).second, until, plan.procedure);
            it = plan.pending.erase(it);
        }
    }
    refreshProgramEvent();
}
}  // namespace ps
