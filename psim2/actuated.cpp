// Actuated traffic lights: detectors, choice of the next phase and the conditions of custom programs. Adapted from
// Eclipse SUMO 1.28.0 MSActuatedTrafficLightLogic, and MSSimpleTrafficLightLogic::getEarliest and getLatest for
// coordination (EPL-2.0). See NOTICE.
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <limits>
#include <set>
#include <sstream>
#include <stdexcept>

#include "actuated.hpp"
#include "scene.hpp"

namespace ps {
namespace {

constexpr double CAR_WITH_GAP = 7.5, BICYCLE_WITH_GAP = 1.6 + 0.5, BICYCLE_SPEED = 20 / 3.6;
constexpr int CURRENT_PRIORITY = 10, CROSSING_PRIORITY = 100;
constexpr Time NEVER = std::numeric_limits<Time>::max();
const char* const NO_DETECTOR = "NO_DETECTOR";
const char* const DEFAULT_RULE = "DEFAULT";
const std::vector<std::string> OPERATORS{"**", "^", "*", "/", "+", "-", "%", "=", "==", "!=", "<", ">", "<=", ">=",
                                         "and", "&&", "or", "||"};

std::vector<std::string> words(const std::string& text) {
    std::istringstream in(text);
    std::vector<std::string> result;
    for (std::string w; in >> w;) result.push_back(w);
    return result;
}

std::vector<std::string> arguments(const std::string& text) {
    std::istringstream in(text);
    std::vector<std::string> result;
    for (std::string w; std::getline(in, w, ',');) if (!w.empty()) result.push_back(w);
    return result;
}

double number(const std::string& text) {
    size_t used = 0;
    double value = 0;
    try {
        value = std::stod(text, &used);
    } catch (const std::exception&) {
        used = 0;
    }
    if (used == 0 || used != text.size()) throw std::runtime_error("Invalid number '" + text + "' in a traffic light condition");
    return value;
}

bool isTrue(std::string text) {
    std::transform(text.begin(), text.end(), text.begin(), [](unsigned char c) { return (char)std::tolower(c); });
    return text == "1" || text == "yes" || text == "true" || text == "on" || text == "x" || text == "t";
}

double number(const TLSDef& d, const std::string& key, double otherwise) {
    const std::string text = d.param(key, "");
    return text.empty() ? otherwise : number(text);
}

// SUMO's toString: intermediate results have two decimals
std::string rounded(double value) {
    char buffer[400];
    std::snprintf(buffer, sizeof buffer, "%.2f", value);
    return buffer;
}

bool startsWith(const std::string& text, const std::string& prefix) {
    return text.compare(0, prefix.size(), prefix) == 0;
}

// check1e, check1f: the conflicts are only with bicycles and pedestrians or with links from the same edge
bool weakConflict(const Network& net, const TLSDef& d, int tlIndex, const std::string& state) {
    for (int link : d.links[tlIndex]) {
        const Link& k = net.links[link];
        for (int i = 0; i < (int)d.links.size(); i++) {
            if (i == tlIndex || (state[i] != LS_GREEN_MAJOR && state[i] != LS_GREEN_MINOR)) continue;
            for (int foe : d.links[i]) {
                const Link& f = net.links[foe];
                if (k.junction == f.junction && net.junctions[k.junction].foesTest(k.index, f.index) && (f.permissions & ~VC_VULNERABLE) != 0
                        && net.lanes[f.laneBefore].edge != net.lanes[k.laneBefore].edge) {
                    return false;
                }
            }
        }
    }
    return true;
}

}  // namespace

// ---------------------------------------------------------------------------
// durations of the phases and the position in the cycle
// ---------------------------------------------------------------------------
Time Actuated::duration(const char* name, Time value, int step) {
    if (value != Phase::OVERRIDE) return value;
    return TIME2STEPS(evaluate(r.conditions.at(name + std::to_string(step))));
}
Time Actuated::minDur(int step) { return duration("minDur:", d.phases[step].minDur, step); }
Time Actuated::maxDur(int step) { return duration("maxDur:", d.phases[step].maxDur, step); }
Time Actuated::earliestEnd(int step) { return raw ? d.phases[step].earliestEnd : duration("earliestEnd:", d.phases[step].earliestEnd, step); }
Time Actuated::latestEnd(int step) { return raw ? d.phases[step].latestEnd : duration("latestEnd:", d.phases[step].latestEnd, step); }

Time Actuated::timeInCycle() const {
    return (s.now - (r.coordinated ? d.offset : r.lastSwitch[0])) % r.cycleTime;
}

Time Actuated::earliest(Time previousStart) {
    Time end = earliestEnd(r.step);
    if (end == Phase::UNSPECIFIED) return 0;
    const Time spent = s.now - r.lastSwitch[r.step];
    if (previousStart >= s.now - timeInCycle() && previousStart < r.lastEnd[r.step]) {
        end += r.cycleTime;  // the phase was already served in this cycle
    } else {
        const Time latest = latestEnd(r.step);
        if (latest != Phase::UNSPECIFIED) {
            const Time minEnd = timeInCycle() + (raw ? d.phases[r.step].minDur : minDur(r.step)) - spent;
            if (latest > end && latest < minEnd) {
                end += r.cycleTime;  // the phase cannot end between earliest and latest any more
            } else if (latest < end && latest >= minEnd) {
                end -= r.cycleTime;  // earliest counts from the previous cycle
            }
        }
    }
    return std::min(end - timeInCycle(), (raw ? d.phases[r.step].maxDur : maxDur(r.step)) - spent);
}

Time Actuated::latest() {
    const Time end = latestEnd(r.step);
    if (end == Phase::UNSPECIFIED) return NEVER;
    if (end < earliestEnd(r.step) && s.now - r.lastSwitch[r.step] < timeInCycle()) return NEVER;  // started in this cycle
    if (end == r.cycleTime && timeInCycle() == 0) return 0;
    return std::max<Time>(0, end - timeInCycle());
}

// MSSimpleTrafficLightLogic constructor: applies to fixed-time programs as well
void Actuated::initCycle() {
    r.cycleTime = 0;
    for (const Phase& p : d.phases) r.cycleTime += p.duration;
    // earliest() below may read the clock immediately, including when we
    // only stage a candidate. Validate the rounded millisecond period first.
    const auto cycle = d.param("cycleTime", "");
    if (!cycle.empty()) r.cycleTime = optionTime(cycle, "cycleTime");
    if (r.cycleTime <= 0) throw std::runtime_error("cycleTime must be positive at " + d.id);
    r.coordinated = isTrue(d.param("coordinated", "false"));
    raw = true;
    r.nextSwitch = std::max(r.nextSwitch, s.now + earliest(-1));
    raw = false;
}

// ---------------------------------------------------------------------------
// initialisation
// ---------------------------------------------------------------------------
void Actuated::init() {
    const Network& net = s.net;
    const int nPhases = (int)d.phases.size(), nLinks = (int)d.links.size();
    r.actuated = true;
    r.maxGap = number(d, "max-gap", 3);
    r.jamThreshold = number(d, "jam-threshold", s.opt.tlsJamThreshold);
    r.passingTime = number(d, "passing-time", 1.9);
    r.detectorGap = number(d, "detector-gap", 2);
    r.inactiveThreshold = TIME2STEPS(number(d, "inactive-threshold", 180));
    r.conditions = d.conditions;
    const auto vTypes = words(d.param("vTypes", ""));

    // initAttributeOverride, initSwitchingRules, initTargets
    r.decidedByRules.assign(nPhases, false);
    for (int i = 0; i < nPhases; ++i) {
        Phase& p = d.phases[i];
        for (const auto& [name, value] : {std::pair<const char*, Time>{"minDur:", p.minDur}, {"maxDur:", p.maxDur},
                                         {"earliestEnd:", p.earliestEnd}, {"latestEnd:", p.latestEnd}}) {
            if (value == Phase::OVERRIDE && r.conditions.count(name + std::to_string(i)) == 0) {
                throw std::runtime_error("Missing condition '" + std::string(name) + std::to_string(i) + "' for overriding attribute in phase "
                                         + std::to_string(i) + " of tlLogic '" + d.id + "' in program '" + d.programID + "'.");
            }
        }
        if (p.next.empty()) p.next.push_back((i + 1) % nPhases);
        r.multiTarget |= p.next.size() > 1;
        for (int n : p.next) r.decidedByRules[i] |= !d.phases[n].earlyTarget.empty() || !d.phases[n].finalTarget.empty();
    }
    std::set<int> multiNextTargets;
    r.targets.assign(nPhases, {});
    for (int i = 0; i < nPhases; ++i) {
        initTargets(i);
        if (r.multiTarget) for (int n : d.phases[i].next) multiNextTargets.insert(target(n).first);
    }

    // one detector per lane that has green in a phase of variable length
    auto minimumMinDuration = [&](int lane) {
        Time result = NEVER;
        for (int p = 0; p < nPhases; ++p) {
            for (int i = 0; i < nLinks; ++i) {
                const char c = d.phases[p].state[i];
                if ((c == LS_GREEN_MAJOR || c == LS_GREEN_MINOR) && std::count(d.lanes[i].begin(), d.lanes[i].end(), lane) > 0) {
                    if (d.phases[p].isActuated()) result = std::min(result, minDur(p));
                    else if (multiNextTargets.count(p) != 0) result = 0;
                }
            }
        }
        return result;
    };
    auto newLoop = [&](int lane, double pos, double length, const std::vector<std::string>& types) {
        InductLoop loop;
        loop.lane = lane;
        loop.pos = pos;
        loop.endPos = pos + length;
        loop.vTypes = types;
        s.loops.push_back(loop);
        s.laneLoops[lane].push_back((int)s.loops.size() - 1);
        return (int)s.loops.size() - 1;
    };
    auto customLoop = [&](const std::string& id) {
        const SignalLoop& l = net.signalLoops.at(id);
        return newLoop(l.lane, l.pos, l.length, l.vTypes);
    };
    // loops of the additional files that are used in conditions (a condition can give the phase limits needed below)
    std::string text;
    for (const auto& c : d.conditions) text += c.second + " ";
    for (const auto& a : d.assignments) text += a.check + " " + a.value + " ";
    for (const auto& f : d.functions) for (const auto& a : f.second.assignments) text += a.check + " " + a.value + " ";
    for (const Phase& p : d.phases) text += p.earlyTarget + " " + p.finalTarget + " ";
    std::replace_if(text.begin(), text.end(), [](char c) { return c == '(' || c == ')' || c == ',' || c == '!'; }, ' ');
    std::vector<std::string> arrivalDetectors;
    for (std::string w : words(text)) {
        if (startsWith(w, "-")) w.erase(0, 1);
        if (w.size() < 3 || w[1] != ':' || std::string("zawd").find(w[0]) == std::string::npos) continue;
        const std::string id = w.substr(2);
        if (w[0] == 'd') arrivalDetectors.push_back(id);
        if (r.detectors.count(id) == 0 && net.signalLoops.count(id) != 0) r.detectors.emplace(id, customLoop(id));
    }
    const bool allDetectors = isTrue(d.param("build-all-detectors", "false"));
    const double detectorLength = number(d, "detector-length", s.opt.tlsDetectorLength);
    std::map<int, int> loopOfLane;  // -> r.loops
    int edgeIndex = -1, laneIndex = 0, previousEdge = -1;
    for (int i = 0; i < nLinks; ++i) {
        for (int lane : d.lanes[i]) {
            const Lane& L = net.lanes[lane];
            const std::string custom = d.param(L.id, "");
            const SVCPermissions allowed = L.permissions & VC_ALL;
            if ((allowed == 0 || allowed == VC_PEDESTRIAN) && custom.empty()) continue;  // green verges, sidewalks
            if (loopOfLane.count(lane) != 0) continue;
            const Time minimum = minimumMinDuration(lane);
            if (minimum == NEVER && custom.empty() && !allDetectors) continue;
            laneIndex = L.edge == previousEdge ? laneIndex + 1 : 0;
            edgeIndex += L.edge != previousEdge;
            previousEdge = L.edge;
            if (custom == NO_DETECTOR) continue;
            InductLoopInfo info;
            if (!custom.empty()) {
                if (net.signalLoops.count(custom) == 0) {
                    throw std::runtime_error("Unknown inductionLoop '" + custom + "' given as custom detector for actuated tlLogic '" + d.id
                                             + "', program '" + d.programID + "'.");
                }
                const auto known = r.detectors.find(custom);
                info.loop = known != r.detectors.end() ? known->second : customLoop(custom);
                r.detectors.emplace(custom, info.loop);
            } else {
                const bool bicycles = (allowed & ~VC_PEDESTRIAN) == VC_BICYCLE;
                const double distance = std::min(r.detectorGap * (bicycles ? BICYCLE_SPEED : L.speed),
                                                 (STEPS2TIME(minimum) / r.passingTime + 0.5) * (bicycles ? BICYCLE_WITH_GAP : CAR_WITH_GAP));
                double pos = L.length - distance;
                int placed = lane;
                while (pos < 0 && net.lanes[placed].incoming.size() == 1
                        && net.links[net.correspondingEntryLink(net.lanes[placed].incoming.front().link)].tls < 0) {
                    placed = net.lanes[placed].logicalPred;
                    pos += net.lanes[placed].length;
                }
                info.loop = newLoop(placed, std::max(0., pos), number(d, "detector-length:" + L.id, detectorLength), vTypes);
                const std::string name = "D" + std::to_string(edgeIndex) + "." + std::to_string(laneIndex);
                r.detectors[name] = info.loop;
                r.detectors[d.id + "_" + d.programID + "_" + name] = info.loop;
            }
            info.lane = lane;
            info.maxGap = number(d, "max-gap:" + L.id, r.maxGap);
            info.jamThreshold = number(d, "jam-threshold:" + L.id, r.jamThreshold);
            info.servedPhase.assign(nPhases, false);
            loopOfLane[lane] = (int)r.loops.size();
            r.loops.push_back(info);
        }
    }

    // the loops that decide in each phase
    std::vector<char> neverMajor(nLinks, true), oneLane(nLinks, false), turnaround(nLinks, true);
    for (int i = 0; i < nLinks; ++i) {
        for (const Phase& p : d.phases) if (p.state[i] == LS_GREEN_MAJOR) neverMajor[i] = false;
        for (int lane : d.lanes[i]) {
            int motorized = 0;
            for (int l : net.edges[net.lanes[lane].edge].lanes) motorized += (net.lanes[l].permissions & ~(VC_PEDESTRIAN | VC_BICYCLE)) != 0;
            if (motorized == 1) {
                oneLane[i] = true;
                break;
            }
        }
        for (int link : d.links[i]) if (!net.links[link].isTurnaround()) turnaround[i] = false;
    }
    auto hasMajor = [&](const std::string& state, const std::vector<int>& lanes) {
        for (int i = 0; i < nLinks; ++i) {
            if (state[i] != LS_GREEN_MAJOR) continue;
            for (int lane : d.lanes[i]) if (std::count(lanes.begin(), lanes.end(), lane) > 0) return true;
        }
        return false;
    };
    r.crossingsForPhase.assign(nPhases, {});
    for (int p = 0; p < nPhases; ++p) {
        std::vector<int> chosen;
        if (d.phases[p].isActuated() || multiNextTargets.count(p) != 0) {
            const std::string& state = d.phases[p].state;
            std::set<int> green, permissive;
            std::map<int, std::set<int>> loopLinks;  // r.loops -> links
            for (int i = 0; i < nLinks; ++i) {
                if (state[i] == LS_GREEN_MAJOR) {
                    green.insert(i);
                    for (int link : d.links[i]) if (net.lanes[net.links[link].lane].crossing) r.crossingsForPhase[p].push_back(link);
                } else if (state[i] == LS_GREEN_MINOR) {
                    const bool counts = ((neverMajor[i] || turnaround[i]) && hasMajor(state, d.lanes[i])) || oneLane[i] || weakConflict(net, d, i, state);
                    (counts ? green : permissive).insert(i);
                }
                for (int lane : d.lanes[i]) if (loopOfLane.count(lane) != 0) loopLinks[loopOfLane[lane]].insert(i);
            }
            for (const auto& [index, links] : std::map<int, std::set<int>>(loopLinks)) {
                const InductLoopInfo& info = r.loops[index];
                bool usable = true, found = false;
                for (int i : links) {
                    if (green.count(i) == 0 && (info.jamThreshold <= 0 || permissive.count(i) == 0)) usable = false;
                    else found = true;
                }
                if (!usable && found && info.jamThreshold > 0) usable = true;
                if (usable && info.jamThreshold <= 0) {
                    // two loops one after the other (joined lights): the first one is of no use while the second link is red
                    for (int link : net.lanes[info.lane].links) {
                        const auto next = loopOfLane.find(net.links[link].lane);
                        if (net.links[link].isTurnaround() || next == loopOfLane.end()) continue;
                        for (int i : loopLinks[next->second]) usable &= green.count(i) != 0;
                    }
                }
                if (usable) chosen.push_back(index);
            }
        }
        for (int index : chosen) r.loops[index].servedPhase[p] = true;
        r.loopsForPhase.push_back(chosen);
    }

    for (const auto& id : arrivalDetectors) {
        auto it = r.detectors.find(d.id + "_" + d.programID + "_" + id);
        if (it == r.detectors.end()) it = r.detectors.find(id);
        if (it != r.detectors.end()) s.arrivalLoops.try_emplace(it->second);
        else if (!s.signalAreas.count(id)) throw std::runtime_error("unknown arrival detector " + id);
    }
    // limits per link
    for (const auto& [key, value] : d.params) {
        const bool most = startsWith(key, "linkMaxDur:");
        if (!most && !startsWith(key, "linkMinDur:")) continue;
        const int link = (int)number(key.substr(11));
        if (link < 0 || link >= nLinks) throw std::runtime_error("Invalid link '" + key.substr(11) + "' given as " + key.substr(0, 10) + " parameter for actuated tlLogic '" + d.id + "'");
        auto& limits = most ? r.linkMaxGreen : r.linkMinGreen;
        if (limits.empty()) limits.assign(nLinks, most ? NEVER : 0);
        limits[link] = TIME2STEPS(number(value));
    }
    bool rules = !d.conditions.empty() || !d.assignments.empty() || !d.functions.empty();
    for (char decided : r.decidedByRules) rules |= decided != 0;
    if (rules || !r.linkMaxGreen.empty() || !r.linkMinGreen.empty()) {
        r.linkGreen.assign(nLinks, 0);
        r.linkRed.assign(nLinks, 0);
    }
}

void Actuated::initTargets(int step) {
    std::map<int, std::map<int, Time>> reached;  // successor -> green phase -> transition time
    for (int n : d.phases[step].next) findTargets(step, n, 0, reached[n]);
    for (int t = 0; t < (int)d.phases.size(); ++t) {
        int best = -1;
        Time bestTime = NEVER;
        for (const auto& [n, found] : reached) {
            const auto it = found.find(t);
            if (it != found.end() && it->second < bestTime) {
                bestTime = it->second;
                best = n;
            }
        }
        if (best >= 0) r.targets[step][best].push_back(t);
    }
}

void Actuated::findTargets(int origin, int n, Time before, std::map<int, Time>& found) const {
    const auto [green, transition] = target(n);
    if (green == origin) return;
    const auto it = found.find(green);
    if (it != found.end() && it->second <= before + transition) return;
    found[green] = before + transition;
    for (int next : d.phases[green].next) findTargets(origin, next, before + transition, found);
}

// the next green phase when the light goes to `step`, and the time until then
std::pair<int, Time> Actuated::target(int step) const {
    const int origin = step;
    Time sum = 0;
    for (int seen = 1; !d.phases[step].isGreenPhase(); ++seen) {
        sum += d.phases[step].duration;
        const auto& next = d.phases[step].next;
        const int from = step;
        if (next.empty()) step = (step + 1) % (int)d.phases.size();
        else for (int n : next) if (n != from) { step = n; break; }
        if (step == origin || seen > (int)d.phases.size()) return {0, 0};
    }
    return {step, sum};
}

// ---------------------------------------------------------------------------
// switching
// ---------------------------------------------------------------------------
bool Actuated::jammed(const InductLoopInfo& info) const {
    return info.jamThreshold > 0 && occupancyTime(info.loop) >= info.jamThreshold;
}

double Actuated::occupancyTime(int loop) const {
    const auto& present = s.loops[loop].onDet;
    if (present.empty()) return 0;
    double entry = present.front().second;
    for (const auto& p : present) entry = std::min(entry, p.second);
    return STEPS2TIME(s.now) - entry;
}

double Actuated::gapControl() {
    const Phase& p = d.phases[r.step];
    double result = DMAX;
    if (!p.isGreenPhase() || s.now - r.lastSwitch[r.step] >= p.maxDur || linkLimitReached() || latest() == 0) return result;
    for (int i : r.loopsForPhase[r.step]) {
        const double gap = s.timeSinceLastDetection(r.loops[i].loop);
        if (gap < r.loops[i].maxGap && !jammed(r.loops[i])) result = std::min(result, gap);
    }
    return result;
}

Time Actuated::extension(double gap) {
    const Time spent = s.now - r.lastSwitch[r.step];
    Time result = std::max({minDur(r.step) - spent, TIME2STEPS(r.detectorGap - gap), (Time)1});
    if (result % 1000 != 0) result = ((result + spent) / 1000 + 1) * 1000 - spent;  // phases have integer durations
    return std::min({result, maxDur(r.step) - spent, latest()});
}

bool Actuated::linkLimitReached() const {
    for (size_t i = 0; i < r.linkMaxGreen.size(); ++i) if (r.linkGreen[i] >= r.linkMaxGreen[i]) return true;
    return false;
}

bool Actuated::canExtendLinks(int green) const {
    for (size_t i = 0; i < r.linkMaxGreen.size(); ++i) {
        const char c = d.phases[green].state[i];
        if (r.linkGreen[i] >= r.linkMaxGreen[i] && (c == 'G' || c == 'g')) return false;
    }
    return true;
}

Time Actuated::linkMinDuration(int green) const {
    Time result = 0;
    if (green == r.step) return result;
    for (size_t i = 0; i < r.linkMinGreen.size(); ++i) {
        const char before = d.phases[r.step].state[i], after = d.phases[green].state[i];
        if (r.linkGreen[i] < r.linkMinGreen[i] && (before == 'G' || before == 'g') && after != 'G' && after != 'g') {
            result = std::max(result, r.linkMinGreen[i] - r.linkGreen[i]);
        }
    }
    return result;
}

int Actuated::priority(const InductLoopInfo& info) {
    const InductLoop& loop = s.loops[info.loop];
    const Time last = loop.onDet.empty() ? TIME2STEPS(loop.lastLeaveTime) : s.now;
    if (!((s.timeSinceLastDetection(info.loop) < info.maxGap && !jammed(info)) || info.lastGreenTime < last)) return 0;
    const Time inactive = s.now - info.lastGreenTime;
    if (inactive > r.inactiveThreshold) return (int)STEPS2TIME(inactive);
    if (!info.servedPhase[r.step]) return 1;
    // a bonus for the detectors that are served now, if the phase can be extended
    return s.now - r.lastSwitch[r.step] < d.phases[r.step].maxDur && latest() > 0 ? CURRENT_PRIORITY : 0;
}

int Actuated::phasePriority(int step) {
    int result = 0;
    for (int i : r.loopsForPhase[step]) result += priority(r.loops[i]);
    if (!s.approachingPersons.empty()) {
        for (int link : r.crossingsForPhase[step]) if (!s.approachingPersons[link].empty()) result += CROSSING_PRIORITY;
    }
    return result;
}

// several successors: the one with the highest demand
int Actuated::decideNextPhase() {
    const std::vector<int>& next = d.phases[r.step].next;
    int result = next.front(), most = 0;
    if (s.now - r.lastSwitch[r.step] < d.phases[r.step].maxDur && !linkLimitReached() && latest() > 0) {
        const int current = phasePriority(r.step);
        if (current > most) {
            result = r.step;
            most = current;
        }
    }
    for (int n : next) {
        int sum = 0;
        const auto it = r.targets[r.step].find(n);
        if (it != r.targets[r.step].end()) for (int t : it->second) sum += phasePriority(t);
        if (sum > most && canExtendLinks(target(n).first)) {
            most = sum;
            result = n;
        }
    }
    return result;
}

int Actuated::decideByRules(bool mustSwitch) {
    const std::vector<int>& next = d.phases[r.step].next;
    for (int n : next) {
        const std::string& rule = mustSwitch ? d.phases[n].finalTarget : d.phases[n].earlyTarget;
        if (rule.empty()) continue;
        if (rule == DEFAULT_RULE && r.conditions.count(rule) == 0 ? gapControl() == DMAX : evaluate(rule) != 0) return n;
    }
    return mustSwitch ? next.back() : r.step;
}

Time Actuated::trySwitch() {
    assign(d.assignments, true);
    if (!r.linkGreen.empty()) {
        const std::string& state = d.phases[r.step].state;
        const Time spent = s.now - r.lastTrySwitchTime;
        for (size_t i = 0; i < r.linkGreen.size(); ++i) {
            r.linkGreen[i] = state[i] == 'G' || state[i] == 'g' ? r.linkGreen[i] + spent : 0;
            r.linkRed[i] = state[i] == 'r' || state[i] == 'u' ? r.linkRed[i] + spent : 0;
        }
    }
    r.lastTrySwitchTime = s.now;
    const int before = r.step;
    const bool several = d.phases[before].next.size() > 1;
    int next;
    if (r.decidedByRules[before]) {
        next = decideByRules(std::min(maxDur(before) - (s.now - r.lastSwitch[before]), latest()) <= 0);
    } else {
        const double gap = gapControl();
        if (gap < DMAX && !several && !r.forced) return extension(gap);
        next = several ? decideNextPhase() : d.phases[before].next.front();
    }
    r.forced = false;
    if (!r.linkMinGreen.empty()) {
        const Time rest = linkMinDuration(target(next).first);
        if (rest > 0) return several ? TIME2STEPS(1) : rest;
    }
    r.step = next;
    const Time previousStart = r.lastSwitch[next];
    if (next != before) {
        r.lastEnd[before] = s.now;
        r.lastSwitch[next] = s.now;
    }
    if (r.multiTarget && d.phases[next].isGreenPhase()) {
        for (int i : r.loopsForPhase[next]) r.loops[i].lastGreenTime = s.now;
    }
    return std::max({next != before ? 0 : TIME2STEPS(1), minDur(next) - (s.now - r.lastSwitch[next]), earliest(previousStart)});
}

// ---------------------------------------------------------------------------
// conditions: evaluated as text like in SUMO (results in parentheses and assigned values are rounded)
// ---------------------------------------------------------------------------
void Actuated::assign(const std::vector<SignalAssignment>& assignments, bool global) {
    for (const SignalAssignment& a : assignments) {
        if (evaluate(a.check) == 0) continue;
        const double value = evaluate(a.value);
        const auto it = r.conditions.find(a.id);
        if (it == r.conditions.end()) variables()[a.id] = value;
        else if (global) it->second = rounded(value);
        else throw std::runtime_error("Modifying global condition '" + a.id + "' is forbidden");
    }
}

double Actuated::evaluate(const std::string& condition) {
    const size_t open = condition.find('(');
    if (open != std::string::npos) {
        size_t close = open;
        for (int depth = 1; depth > 0;) {
            if (++close >= condition.size()) throw std::runtime_error("Unmatched parentheses in condition '" + condition + "'");
            depth += condition[close] == '(' ? 1 : condition[close] == ')' ? -1 : 0;
        }
        const std::string inner = rounded(evaluate(condition.substr(open + 1, close - open - 1)));
        return evaluate(condition.substr(0, open) + inner + condition.substr(close + 1));
    }
    std::vector<std::string> t = words(condition);
    if (t.empty()) throw std::runtime_error("Invalid empty condition '" + condition + "'");
    if (t.size() == 1) return term(t[0]);
    if (t.size() == 2) {
        if (t[0] != "not") throw std::runtime_error("Unsupported condition '" + condition + "'");
        return term(t[1]) == 0;
    }
    if (t.size() == 3) return combine(term(t[0]), t[1], term(t[2]), condition);
    for (const std::string& o : OPERATORS) {
        for (size_t i = 1; i + 1 < t.size(); ++i) {
            if (t[i] != o) continue;
            t[i - 1] = rounded(combine(term(t[i - 1]), o, term(t[i + 1]), condition));
            t.erase(t.begin() + i, t.begin() + i + 2);
            std::string rest;
            for (const std::string& w : t) rest += (rest.empty() ? "" : " ") + w;
            return evaluate(rest);
        }
    }
    throw std::runtime_error("Parsing expressions with " + std::to_string(t.size()) + " elements ('" + condition + "') is not supported");
}

double Actuated::combine(double a, const std::string& o, double b, const std::string& condition) const {
    if (o == "=" || o == "==") return a == b;
    if (o == "<") return a < b;
    if (o == ">") return a > b;
    if (o == "<=") return a <= b;
    if (o == ">=") return a >= b;
    if (o == "!=") return a != b;
    if (o == "or" || o == "||") return a != 0 || b != 0;
    if (o == "and" || o == "&&") return a != 0 && b != 0;
    if (o == "+") return a + b;
    if (o == "-") return a - b;
    if (o == "*") return a * b;
    if (o == "/") {
        if (b != 0) return a / b;
        std::fprintf(stderr, "Error: Division by 0 in condition '%s'\n", condition.c_str());
        return 0;
    }
    if (o == "%") return std::fmod(a, b);
    if (o == "**" || o == "^") return std::pow(a, b);
    throw std::runtime_error("Unsupported operator '" + o + "' in condition '" + condition + "'");
}

double Actuated::term(const std::string& text) {
    if (text.empty()) throw std::runtime_error("Invalid empty expression");
    if (text[0] == '!') return term(text.substr(1)) == 0;
    if (text[0] == '-') return -term(text.substr(1));
    const size_t colon = text.find(':');
    if (colon == std::string::npos) {
        const auto condition = r.conditions.find(text);
        if (condition != r.conditions.end()) return evaluate(std::string(condition->second));
        const auto variable = variables().find(text);
        return variable != variables().end() ? variable->second : number(text);
    }
    const std::string f = text.substr(0, colon), arg = text.substr(colon + 1);
    if (f == "z" || f == "a" || f == "w" || f == "d") {
        auto it = r.detectors.find(d.id + "_" + d.programID + "_" + arg);
        if (it == r.detectors.end()) it = r.detectors.find(arg);
        if (it == r.detectors.end()) {
            const auto e2 = s.signalAreas.find(arg);
            if (e2 != s.signalAreas.end()) {
                const auto& area = e2->second;
                if (f == "a") return double(area.view.occupants.size());
                if (f == "w") return area.jamDuration(s);
                if (f == "d") return s.areaArrivalDelay(area);
            }
            throw std::runtime_error("Unknown detector '" + arg + "' in expression '" + text + "'");
        }
        if (f == "z") return s.timeSinceLastDetection(it->second);
        if (f == "a") return s.timeSinceLastDetection(it->second) == 0;
        if (f == "w") return occupancyTime(it->second);
        return s.loopArrivalDelay(it->second);
    }
    if (f == "c") return STEPS2TIME(timeInCycle());
    if (f == "g" || f == "r" || f == "p") {
        const double link = number(arg);
        const size_t i = (size_t)link;
        if (link < 0 || i >= d.links.size()) throw std::runtime_error("Invalid link index '" + arg + "' in expression '" + text + "'");
        if (f == "p") {
            double persons = 0;
            if (!s.approachingPersons.empty()) for (int l : d.links[i]) persons += (double)s.approachingPersons[l].size();
            return persons;
        }
        const std::vector<Time>& times = f == "g" ? r.linkGreen : r.linkRed;
        if (times.empty()) return 0;
        if (r.lastTrySwitchTime >= s.now) return STEPS2TIME(times[i]);
        const char c = d.phases[r.step].state[i];
        const bool same = f == "g" ? c == 'G' || c == 'g' : c == 'r' || c == 'u';
        return same ? STEPS2TIME(times[i] + s.now - r.lastTrySwitchTime) : 0;
    }
    const auto it = d.functions.find(f);
    if (it == d.functions.end()) throw std::runtime_error("Unsupported function '" + f + "' in expression '" + text + "'");
    const std::vector<std::string> args = arguments(arg);
    if ((int)args.size() != it->second.nArgs) {
        throw std::runtime_error("Function '" + f + "' requires " + std::to_string(it->second.nArgs) + " arguments but " + std::to_string(args.size()) + " were given");
    }
    std::vector<double> values;
    for (const std::string& a : args) values.push_back(evaluate(a));
    calls.push_back(variables());
    calls.back()["$0"] = 0;
    for (size_t i = 0; i < values.size(); ++i) calls.back()["$" + std::to_string(i + 1)] = values[i];
    assign(it->second.assignments, false);
    const double result = calls.back()["$0"];
    calls.pop_back();
    return result;
}

}  // namespace ps
