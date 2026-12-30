// Traffic lights (static and actuated) and the induction loops that drive
// actuation. Ported from SUMO 1.28: NLJunctionControlBuilder::closeTrafficLightLogic
// (initial phase from the offset), MSTrafficLightLogic::SwitchCommand,
// MSSimpleTrafficLightLogic::trySwitch and MSInductLoop (notifyMove, notifyEnter,
// notifyLeave, getTimeSinceLastDetection). Actuated programs: actuated.cpp.
//
// Detector updates are produced as events in the move phase (each lane task
// writes its own buffer) and applied afterwards in a fixed order.
#include <cstdio>
#include <string_view>

#include "actuated.hpp"

namespace ps {

void Sim::setTLSignals(int t) {
    const TLSDef& d = net.tls[t];
    const std::string& state = d.phases[tlsRT[t].step].state;
    for (int i = 0; i < (int)d.links.size(); ++i) {
        for (int l : d.links[i]) {
            Link& k = net.links[l];
            const char ls = state[i];
            if (k.state != ls) {
                k.lastStateChange = now;
            }
            k.state = ls;
            if (k.haveGreen()) {
                k.lastGreenState = k.state;
            }
        }
    }
}

// Diagnostics adapted from SUMO 1.28 MSTrafficLightLogic::init (EPL-2.0).
// Check a program when installed, including inactive programs, never per tick.
void Sim::warnSignalProgram(const TLSDef& d, const std::string& program,
                            const std::vector<Phase>& phases) const {
    if (!opt.sumoMode || opt.noWarnings || phases.empty()) return;
    for (int i = 0; i < static_cast<int>(phases.size()); ++i) {
        const Phase& p = phases[i];
        auto transition = [&](int next) {
            const std::string& after = phases.at(next).state;
            for (size_t j = 0; j < d.lanes.size() && j < after.size() && j < p.state.size(); ++j) {
                if (after[j] != 'r' || (p.state[j] != 'G' && p.state[j] != 'g')) continue;
                for (int lane : d.lanes[j]) {
                    if (net.lanes[lane].permissions == VC_PEDESTRIAN) continue;
                    std::string from = p.next.empty() ? "" : " from phase " + std::to_string(i);
                    std::fprintf(stderr, "Warning: Missing yellow phase in tlLogic '%s', program '%s' for tl-index %zu when switching%s to phase %d.\n",
                                 d.id.c_str(), program.c_str(), j, from.c_str(), next);
                    return;
                }
            }
        };
        if (p.next.empty()) transition((i + 1) % phases.size());
        else for (int next : p.next) transition(next);
    }
    for (size_t j = 0; j < d.links.size(); ++j) {
        if (d.links[j].empty()) continue;
        if (std::none_of(phases.begin(), phases.end(), [j](const Phase& p) {
                return j < p.state.size() && std::string_view("GgsOo").find(p.state[j]) != std::string_view::npos;
            })) {
            std::fprintf(stderr, "Warning: Missing green phase in tlLogic '%s', program '%s' for tl-index %zu.\n",
                         d.id.c_str(), program.c_str(), j);
            break;
        }
    }
}

// the phase of a program at the given time and how long it has been running (NLJunctionControlBuilder::closeTrafficLightLogic)
static std::pair<int, Time> initialPhase(const SignalProgram& p, Time now) {
    Time cycle = 0;
    for (const Phase& phase : p.phases) cycle += phase.duration;
    Time time = (now + (p.offset >= 0 ? cycle - p.offset % cycle : -p.offset % cycle)) % cycle;
    int step = 0;
    while (time >= p.phases[step].duration) time -= p.phases[step++].duration;
    return {step, time};
}

void Sim::initTLS() {
    // psim2net keeps the last definition active. NLJunctionControlBuilder
    // checks the programs in definition order, regardless of which is active.
    for (const TLSDef& d : net.tls) {
        for (const auto& p : d.alternatives) warnSignalProgram(d, p.programID, p.phases);
        warnSignalProgram(d, d.programID, d.phases);
        // MSEdge::allowsLaneChanging: not behind a signal that asks to stop first when the network is loaded
        const SignalProgram& own = d.alternatives.empty() ? d : d.alternatives.front();
        if (own.phases.empty()) continue;
        const std::string& state = own.phases[initialPhase(own, now).first].state;
        for (size_t i = 0; i < d.links.size() && i < state.size(); ++i) {
            for (int l : d.links[i]) {
                if (state[i] == LS_STOP && net.links[l].via >= 0) net.edges[net.lanes[net.links[l].via].edge].allowsChanging = false;
            }
        }
    }
    {
        // MSTLLogicControl::switchOffAll (--tls.all-off: all logics but rail signals) and the program "off":
        // MSOffTrafficLightLogic, whose single phase has the 'off' states of the links (blinking for minor links,
        // all-way stop, otherwise no signal)
        for (TLSDef& d : net.tls) {
            if (d.type == "rail_signal" || (!opt.tlsAllOff && d.type != "off")) {
                continue;
            }
            std::string state;
            for (const std::vector<int>& ls : d.links) {
                bool minor = false, allway = false;
                for (int l : ls) {
                    minor |= net.links[l].offState == LS_OFF_BLINKING;
                    allway |= net.links[l].offState == LS_ALLWAY_STOP;
                }
                state += allway ? (char)LS_ALLWAY_STOP : minor ? (char)LS_OFF_BLINKING : (char)LS_OFF_NOSIGNAL;
            }
            d.type = "static";
            d.offset = 0;
            d.phases = {Phase{TIME2STEPS(3600), TIME2STEPS(3600), TIME2STEPS(3600), state}};
        }
    }
    delaySignals.clear();
    arrivalLoops.clear();
    tlsRT.assign(net.tls.size(), TLSRT());
    laneLoops.assign(net.lanes.size(), {});
    for (int t = 0; t < (int)net.tls.size(); ++t) {
        const TLSDef& d = net.tls[t];
        TLSRT& r = tlsRT[t];
        if (d.type == "rail_signal") {
            r.nextSwitch = TIME_MAX;  // switched by rail.cpp
            continue;
        }
        if (d.type == "rail_crossing") {
            initRailCrossing(t);
            continue;
        }
        r.lastSwitch.assign(d.phases.size(), now - 1);
        r.lastEnd.assign(d.phases.size(), -1);
        // initial step and first switch
        const auto [step, offset] = initialPhase(d, now);
        r.step = step;
        r.nextSwitch = d.phases[step].duration - offset + now;
        r.lastSwitch[step] = now;
        // MSTLLogicControl::TLSLogicVariants::addLogic: links whose state in the net file differs from the
        // initial phase change state at the begin time (MSLink::setTLState)
        setTLSignals(t);
        // MSSimpleTrafficLightLogic and MSActuatedTrafficLightLogic: the first switch of an actuated program is
        // scheduled after the minimum duration of the initial phase
        if (d.type == "actuated" || d.type == "delay_based") {
            r.nextSwitch = d.phases[step].minDur + now;
        }
        Actuated signal(*this, t);
        signal.initCycle();
        if (d.type == "actuated") {
            signal.init();
        } else if (d.type == "delay_based") {
            initDelay(t);
        }
    }
}

double Sim::timeSinceLastDetection(int loop) const {
    const InductLoop& l = loops[loop];
    if (!l.onDet.empty()) {
        return 0;
    }
    return STEPS2TIME(now) - l.lastLeaveTime;
}

// MSSimpleTrafficLightLogic::trySwitch
Time Sim::tlsTrySwitch(int t) {
    TLSRT& r = tlsRT[t];
    if (r.railCrossing) {
        return railCrossingUpdate(t);
    }
    if (net.tls[t].type == "delay_based") return Actuated(*this, t).tryDelaySwitch(delaySignals.at(t));
    if (r.actuated) {
        return Actuated(*this, t).trySwitch();
    }
    const TLSDef& d = net.tls[t];
    r.step = d.phases[r.step].next.empty() ? (r.step + 1) % (int)d.phases.size() : d.phases[r.step].next.front();
    r.lastSwitch[r.step] = now;
    return d.phases[r.step].duration;
}

// begin-of-step traffic light switches (MSTrafficLightLogic::SwitchCommand::execute)
// the switch commands are begin-of-step events: MSEventControl::execute runs an event scheduled within the
// current step and reschedules it at its scheduled time plus the returned offset
void Sim::tlsStep() {
    auto run = [&](int t, bool active) {
        TLSRT& r = tlsRT[t];
        while (r.nextSwitch < now + DELTA_T) {
            const int step1 = r.step;
            Time next = tlsTrySwitch(t);
            while (next == 0) {
                next = tlsTrySwitch(t);
            }
            if (active && r.step != step1) {
                setTLSignals(t);
            }
            r.nextSwitch += next;
        }
    };
    for (int t = 0; t < (int)tlsRT.size(); ++t) {
        run(t, true);
    }
    // an actuated program that a client has replaced goes on in the background (one with fixed times is caught up when it returns)
    for (auto& [key, program] : client.inactivePrograms) {
        const int t = key.first;
        TraciProgram& p = program;
        if (!p.runtime.actuated || p.runtime.nextSwitch >= now + DELTA_T) {
            continue;
        }
        auto exchange = [&] {
            std::swap(net.tls[t].programID, p.id);
            std::swap(net.tls[t].phases, p.phases);
            std::swap(net.tls[t].params, p.params);
            std::swap(tlsRT[t], p.runtime);
        };
        exchange();
        run(t, false);
        exchange();
    }
}

// ---------------------------------------------------------------------------
// induction loops
// ---------------------------------------------------------------------------
// the detectors of `lane` that are move reminders of vehicle v (see Veh::aliasLane)
const std::vector<int>& Sim::loopsOf(int v, int lane) const {
    const Veh& x = veh[v];
    return lane == x.aliasLane ? laneLoops[x.aliasLoopLane] : laneLoops[lane];
}

// MSDetectorFileOutput::vehicleApplies
bool Sim::detects(const InductLoop& d, int v) const {
    return d.vTypes.empty() || std::count(d.vTypes.begin(), d.vTypes.end(), vt(v).id) > 0;
}

// MSInductLoop::notifyMove; positions are relative to `lane`. The move phase
// runs at simulation time `now` (SIMTIME)
void Sim::loopNotifyMove(int v, int lane, double oldPos, double newPos, double newSpeed, std::vector<DetEvent>& ev) const {
    const double len = vt(v).length;
    for (int li : loopsOf(v, lane)) {
        const InductLoop& d = loops[li];
        if (!detects(d, v) || newPos < d.pos) {
            continue;
        }
        if (newPos >= d.pos && oldPos < d.pos) {
            const double timeBeforeEnter = cf::passingTime(oldPos, d.pos, newPos, veh[v].prevSpeed, newSpeed);
            ev.push_back({li, v, 0, STEPS2TIME(now) + timeBeforeEnter});
        }
        const double oldBackPos = oldPos - len;
        const double newBackPos = newPos - len;
        if (newBackPos > d.endPos) {
            if (oldBackPos <= d.endPos) {
                ev.push_back({li, v, 1, STEPS2TIME(now) + cf::passingTime(oldBackPos, d.endPos, newBackPos, veh[v].prevSpeed, newSpeed)});
            } else {
                ev.push_back({li, v, 3, 0});
            }
        }
    }
}

// MSInductLoop::notifyEnter for reasons other than passing a junction (lane change, departure,
// leaving a parking stop, teleporting onto the next edge); the vehicle state is the new one
void Sim::loopNotifyEnter(int v, int lane, std::vector<DetEvent>& ev) const {
    for (int li : loopsOf(v, lane)) {
        const InductLoop& d = loops[li];
        if (!detects(d, v) || backPositionOnLane(v, lane) >= d.pos) {
            continue;
        }
        if (kin[v].pos >= d.pos) {
            ev.push_back({li, v, 0, STEPS2TIME(now)});
        }
    }
}

// MSInductLoop::notifyLeave for reasons other than passing a junction
void Sim::loopNotifyLeave(int v, int lane, std::vector<DetEvent>& ev) const {
    for (int li : loopsOf(v, lane)) {
        ev.push_back({li, v, 2, STEPS2TIME(now) + TS});
    }
}

// loopNotifyEnter in sequential phases (insertion, vehicle transfer)
void Sim::loopNotifyEnterNow(int v, int lane) {
    if (loopsOf(v, lane).empty()) {
        return;
    }
    std::vector<DetEvent> ev;
    loopNotifyEnter(v, lane, ev);
    applyDetEvents(ev);
}

void Sim::applyDetEvents(std::vector<DetEvent>& ev) {
    for (const DetEvent& e : ev) {
        InductLoop& d = loops[e.det];
        auto it = std::find_if(d.onDet.begin(), d.onDet.end(), [&](const std::pair<int, double>& p) { return p.first == e.veh; });
        if (e.kind == 0) {
            if (it == d.onDet.end()) {
                d.onDet.push_back({e.veh, e.time});
            } else {
                it->second = e.time;
            }
        } else if (e.kind == 1 || e.kind == 2) {
            if (it != d.onDet.end()) {
                if (e.kind == 1 && !arrivalLoops.empty() && it->second >= STEPS2TIME(now)) {
                    const auto passers = arrivalLoops.find(e.det);
                    if (passers != arrivalLoops.end()) passers->second.push_back(e.veh);
                }
                d.onDet.erase(it);
                d.lastLeaveTime = e.time;
            }
        } else if (it != d.onDet.end()) {
            d.onDet.erase(it);
        }
    }
    ev.clear();
}

// ---------------------------------------------------------------------------
// rail crossings (MSRailCrossing)
// ---------------------------------------------------------------------------
void Sim::initRailCrossing(int t) {
    TLSDef& d = net.tls[t];
    TLSRT& r = tlsRT[t];
    r.railCrossing = true;
    r.timeGap = TIME2STEPS(std::stod(d.param("time-gap", "15")));
    r.spaceGap = std::stod(d.param("space-gap", "-1"));  // the time gap is used by default
    r.minGreenTime = TIME2STEPS(std::stod(d.param("min-green", "5")));
    r.openingDelay = TIME2STEPS(std::stod(d.param("opening-delay", "3")));
    r.openingTime = TIME2STEPS(std::stod(d.param("opening-time", "3")));  // red-yellow while opening
    r.yellowTime = TIME2STEPS(std::stod(d.param("yellow-time", "5")));
    const size_t n = d.links.size();
    d.phases = {Phase{1, 1, 1, std::string(n, LS_GREEN_MAJOR)}, Phase{r.yellowTime, r.yellowTime, r.yellowTime, std::string(n, LS_YELLOW_MINOR)},
                Phase{1, 1, 1, std::string(n, LS_RED)}, Phase{r.openingTime, r.openingTime, r.openingTime, std::string(n, LS_REDYELLOW)}};
    r.step = 0;
    r.lastSwitch.assign(d.phases.size(), now);
    r.lastEnd.assign(d.phases.size(), 0);
    railCrossingUpdate(t);
    setTLSignals(t);
    r.nextSwitch = now;  // the switch command starts at the begin
}

// MSRailCrossing::updateCurrentPhase: the time until the next try
Time Sim::railCrossingUpdate(int t) {
    const TLSDef& d = net.tls[t];
    TLSRT& r = tlsRT[t];
    Time stayRedUntil = now;
    // the approaching trains decide whether and how long the crossing must stay closed
    for (int link : d.railLinks) {
        for (const Approach& a : approaching[link]) {
            // (an unknown leaving time, SUMOTime_MAX, overflows in SUMO and has no effect)
            if (a.arrivalTime != TIME_MAX && a.arrivalTime - r.yellowTime - now < r.timeGap && a.leavingTime != TIME_MAX) {
                stayRedUntil = std::max(stayRedUntil, a.leavingTime + r.openingDelay);
            }
            if (r.spaceGap >= 0 && a.dist < r.spaceGap && a.leavingTime != TIME_MAX) {
                stayRedUntil = std::max(stayRedUntil, a.leavingTime + r.openingDelay);
            }
        }
        const int via = net.links[link].via;
        if (via >= 0 && laneVehicleNumberWithPartials(via) > 0) {
            // no opening while a train is on the crossing
            stayRedUntil = std::max(stayRedUntil, now + DELTA_T + r.openingDelay);
        }
    }
    const Time wait = stayRedUntil - now;
    const int oldStep = r.step;
    Time next;
    if (r.step == 0) {
        // 'G': can the crossing stay open
        if (wait == 0) {
            next = DELTA_T;
        } else {
            r.step++;
            next = r.yellowTime;
        }
    } else if (r.step == 1) {
        // 'y': the yellow time is over
        r.step++;
        next = std::max(DELTA_T, wait);
    } else if (r.step == 2) {
        // 'r': may it open again
        if (wait == 0) {
            r.step++;
            next = r.openingTime;
        } else {
            next = wait;
        }
    } else {
        // 'u': the opening time is over
        if (wait == 0) {
            r.step = 0;
            next = r.minGreenTime;
        } else {
            // a train approached during the opening, close again
            r.step = 2;
            next = wait;
        }
    }
    if (r.step != oldStep) {
        r.lastSwitch[r.step] = now;
    }
    static const bool traceRC = getenv("PSIM_TRACE_RC") != nullptr;
    if (traceRC) {
        std::fprintf(stderr, "%.1f rc %s step %d->%d wait=%lld next=%lld\n", STEPS2TIME(now), d.id.c_str(), oldStep, r.step, (long long)wait, (long long)next);
    }
    return next;
}

}  // namespace ps
