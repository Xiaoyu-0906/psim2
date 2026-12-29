// Actuated traffic lights (MSActuatedTrafficLightLogic). See actuated.cpp.
#pragma once
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "model.hpp"

namespace ps {

// One traffic light with its program and state. Used by one thread at the begin of a step.
class Actuated {
public:
    Actuated(Sim& sim, int t) : s(sim), d(sim.net.tls[t]), r(sim.tlsRT[t]) {}
    void initCycle();  // coordination, for fixed-time programs as well
    void init();
    Time trySwitch();
    Time tryDelaySwitch(const DelaySignal& delay);
    Time timeInCycle() const;

private:
    Sim& s;
    TLSDef& d;
    TLSRT& r;
    bool raw = false;  // while the program is built, conditions do not count yet
    std::vector<std::map<std::string, double>> calls;  // the variables of the functions being evaluated

    Time duration(const char* name, Time value, int step);
    Time minDur(int step);
    Time maxDur(int step);
    Time earliestEnd(int step);
    Time latestEnd(int step);
    Time earliest(Time previousStart);
    Time latest();
    void initTargets(int step);
    void findTargets(int origin, int n, Time before, std::map<int, Time>& found) const;
    std::pair<int, Time> target(int step) const;
    double occupancyTime(int loop) const;
    bool jammed(const InductLoopInfo& info) const;
    double gapControl();
    Time extension(double gap);
    bool linkLimitReached() const;
    bool canExtendLinks(int green) const;
    Time linkMinDuration(int green) const;
    int priority(const InductLoopInfo& info);
    int phasePriority(int step);
    int decideNextPhase();
    int decideByRules(bool mustSwitch);
    std::map<std::string, double>& variables() { return calls.empty() ? r.variables : calls.back(); }
    void assign(const std::vector<SignalAssignment>& assignments, bool global);
    double evaluate(const std::string& condition);
    double combine(double a, const std::string& o, double b, const std::string& condition) const;
    double term(const std::string& text);
};

}  // namespace ps
