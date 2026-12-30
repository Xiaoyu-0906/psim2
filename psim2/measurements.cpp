// Adapted from Eclipse SUMO 1.28.0 MSMeanData, MSMeanData_Net, NLDetectorBuilder and MSCFModel
// and Command_SaveTLSProgram, Command_SaveTLSSwitchStates, NLDiscreteEventBuilder
// (DLR and contributors, EPL-2.0). See NOTICE.
#include "model.hpp"
#include <sstream>

namespace ps {
namespace {
using Fields = std::map<std::string, std::string>;
Fields fields(const std::string& definition) {
    Fields result;
    std::istringstream input(definition);
    for (std::string part; std::getline(input, part, '\t'); ) {
        const auto pos = part.find('=');
        if (pos == std::string::npos) throw std::runtime_error("invalid measurement definition");
        result.emplace(part.substr(0, pos), part.substr(pos + 1));
    }
    return result;
}
std::set<std::string> words(const std::string& value) {
    std::istringstream input(value);
    std::set<std::string> result;
    for (std::string word; input >> word;) result.insert(word);
    return result;
}
double number(const Fields& def, const char* field, double fallback) {
    auto found = def.find(field);
    return found == def.end() ? fallback : std::stod(found->second);
}
// MSEdge::getSpeedLimit(svc) looks at the first lane of the vehicle's
// current edge, even when a reminder still measures the rear on another lane.
double currentLimit(const Sim& s, int v) {
    const Edge& edge = s.net.edges[s.net.lanes[s.kin[v].lane].edge];
    if (edge.lanes.empty()) return 1;
    const Lane& lane = s.net.lanes[edge.lanes.front()];
    if (lane.speedLimits >= 0) {
        for (const auto& entry : s.net.speedLimits[lane.speedLimits]) {
            if (entry.first == s.veh[v].vclass)
                return lane.speedModified ? std::min(lane.speed, entry.second) : entry.second;
        }
    }
    return lane.speed;
}

// The front and the whole vehicle can leave in different intervals. Integrate
// the length on the lane at the four crossings, including a lane shorter than the vehicle.
double integrateMove(const Sim& s, const SensorMove& m, MeanValues& sum) {
    const int v = m.veh;
    const Veh& x = s.veh[v];
    const Kin& k = s.kin[v];
    const double len = s.net.lanes[m.lane].length, body = s.vt(v).length;
    const double p = k.pos - x.lastStepDist + m.offset, q = k.pos + m.offset, speed = k.speed;
    double a = 0, b = 0, c = q <= len ? TS : 0, d = TS;
    double enter = BALLISTIC ? x.prevSpeed : speed, leave = speed;
    double sample = TS, front = p > len ? 0 : TS;
    if (p < 0 && q >= 0) {
        a = cf::passingTime(p, 0, q, x.prevSpeed, speed);
        front = sample = TS - a;
        enter = cf::speedAfterTime(a, x.prevSpeed, q - p);
    }
    if (p < body && q > body) b = cf::passingTime(p - body, 0, q - body, x.prevSpeed, speed);
    else if (q <= body) b = TS;
    if (q - body > len && p - body <= len) {
        d = cf::passingTime(p - body, len, q - body, x.prevSpeed, speed);
        sample -= TS - d;
        if (std::fabs(sample) < NUMERICAL_EPS) sample = 0;
        leave = cf::speedAfterTime(d, x.prevSpeed, q - p);
    }
    if (sample <= 0 || p - body > len) return DMAX;
    if (q > len && p <= len) {
        c = cf::passingTime(p, len, q, x.prevSpeed, speed);
        front -= TS - c;
        if (std::fabs(front) < NUMERICAL_EPS) front = 0;
    }
    const auto covered = [&](double z) { return std::max(0., std::min({len, body, body - (z - len), z})); };
    const double start = covered(p), end = covered(q);
    double area;
    if (b < c) {
        area = (b - a) * (std::min(body, q) + start) * .5 + (c - b) * body + (d - c) * (body + end) * .5;
    } else {
        const double mid = c == a ? start : (c == d ? end : len);
        area = (c - a) * (mid + start) * .5 + (b - c) * mid + (d - b) * (mid + end) * .5;
    }
    const double clipped = std::min(q, len) - std::max(p, 0.);
    sum.sample = sample;
    sum.front = front;
    sum.frontDist = BALLISTIC ? std::max(0., clipped) : front * speed;
    sum.dist = BALLISTIC ? clipped + std::min(std::max(0., q - len), body) : sample * speed;
    sum.occupied = area / TS * TS;
    sum.length = sample * body;
    sum.shortest = s.vt(v).lengthWithGap();
    if (s.isStopped(v)) return DMAX;
    const double mean = (enter + leave) * .5;
    const double vmax = s.laneVehMaxSpeed(k.lane, v);
    if (vmax > 0) sum.loss = sample * std::max(0., vmax - mean) / vmax;
    return mean;
}
}  // namespace

std::string Measurements::destination(const std::string& definition, std::string* root) {
    const auto f = fields(definition);
    const auto& kind = f.at("kind");
    const char* tag;
    if (kind == "SaveTLSProgram") tag = "additional";
    else if (kind == "SaveTLSSwitchStates") tag = "tlsStates";
    else if (kind == "inductionLoop") tag = "detector";
    else if (kind == "laneData" || kind == "edgeData") tag = "meandata";
    else throw std::runtime_error("unknown measurement kind " + kind);
    if (root) *root = tag;
    return f.at("file");
}

void Measurements::open(const Sim& s) {
    for (const auto& definition : s.opt.measurements) {
        auto f = fields(definition);
        const bool transitions = f.at("kind") == "SaveTLSSwitchStates";
        if (transitions || f.at("kind") == "SaveTLSProgram") {
            const auto& source = f.at("id");
            std::map<std::string,int> selected;
            for (const auto& entry : s.net.tlsIdx)
                if (source.empty() || entry.first == source) selected.insert(entry);
            if (selected.empty() && !source.empty())
                throw std::runtime_error("The traffic light logic to save (" + source + ") is not known.");
            for (const auto& entry : selected) {
                const auto& signal = s.net.tls.at(entry.second);
                if (signal.phases.empty() || signal.type == "rail_crossing" || signal.type == "rail_signal")
                    throw std::runtime_error(f.at("kind") + " needs a road signal program for " + entry.first);
                auto& file = files[f.at("file")];
                if (transitions) {
                    if (!file.file) file.open(f.at("file"), "tlsStates", "tlsstates_file.xsd");
                    switches.push_back({file.file, entry.second, {}, {}});
                } else {
                    if (!file.file) file.open(f.at("file"), "additional", "additional_file.xsd");
                    signals.push_back({file.file, entry.second, {}, {}});
                }
            }
            continue;
        }
        auto types = words(f["vTypes"]);
        // MSDetectorFileOutput::vehicleApplies also matches distribution membership.
        for (const auto& dist : s.typeDists) {
            if (types.count(dist.first)) {
                for (const auto& member : dist.second) types.insert(s.types.at(member.first).id);
            }
        }
        if (f.at("kind") == "inductionLoop") {
            auto& o = loops.emplace_back();
            o.id = f.at("id");
            auto it = s.net.laneIdx.find(f.at("lane"));
            if (it == s.net.laneIdx.end()) throw std::runtime_error("unknown induction loop lane " + f.at("lane"));
            o.lane = it->second;
            o.types = std::move(types);
            const double limit = s.net.lanes[o.lane].length;
            const bool friendly = f["friendlyPos"] == "true";
            o.pos = std::stod(f.at("pos"));
            if (o.pos < 0) o.pos += limit;
            if (friendly) o.pos = std::clamp(o.pos, 0., limit);
            double len = number(f, "length", 0);
            if (friendly && len > 0 && o.pos + len > limit) {
                len = std::min(len, limit);
                o.pos = limit - len;
            }
            o.end = o.pos + len;
            if (len < 0 || !(o.pos >= 0 && o.end <= limit)) throw std::runtime_error("invalid induction loop position or length " + o.id);
            o.start = s.now;
            if (f.count("period")) o.period = TIME2STEPS(number(f, "period", 0));
            if (o.period <= 0) throw std::runtime_error("invalid induction loop interval " + o.id);
            if (f.at("file") != "NUL") {
                auto& file = files[f.at("file")];
                if (!file.file) file.open(f.at("file"), "detector", "det_e1_file.xsd");
                o.out = file.file;
            }
            continue;
        }
        auto& file = files[f.at("file")];
        if (!file.file) file.open(f.at("file"), "meandata", "meandata_file.xsd");
        MeanOutput& o = means.emplace_back();
        o.out = file.file;
        o.id = f.at("id");
        o.lanes = f.at("kind") == "laneData";
        o.exclude = f["excludeEmpty"] == "true" || f["excludeEmpty"] == "modified";
        o.modified = f["excludeEmpty"] == "modified";
        o.defaults = o.modified || f["excludeEmpty"] == "defaults" || f["excludeEmpty"] == "default";
        o.start = TIME2STEPS(number(f, "begin", s.opt.begin));
        const double end = number(f, "end", s.opt.end);
        if (end >= 0) o.end = TIME2STEPS(end);
        o.period = f.count("period") ? TIME2STEPS(number(f, "period", 0)) : o.end - o.start;
        // MSDetectorControl::writeOutput checks zero-period means each step.
        if (o.period == 0 && f.count("period")) o.period = DELTA_T;
        if (o.period <= 0 || o.end <= o.start) throw std::runtime_error("invalid interval for " + o.id);
        // MSDetectorControl drops a partial interval and restarts at the
        // actual end-of-step timestamp. MSMeanData::detectorUpdate only
        // activates a future begin if a step lands exactly on it.
        if (o.start < s.now) {
            const Time partial = (s.now - o.start) % o.period;
            o.start = s.now;
            if (partial) o.start += ((o.period - partial - 1) / DELTA_T + 1) * DELTA_T;
        } else if ((o.start - s.now) % DELTA_T) {
            o.start = o.end;
        }
        o.threshold = number(f, "speedThreshold", HALTING_SPEED);
        o.relative = number(f, "speedThresholdRelative", 0);
        o.cap = number(f, "maxTraveltime", 100000);
        o.minimum = number(f, "minSamples", 0);
        o.attributes = words(f["writeAttributes"]);
        o.types = std::move(types);
        // NLHandler::addEdgeLaneMeanData keeps the user's order, including repeats.
        std::istringstream requested(f["edges"]);
        for (std::string id; requested >> id;) {
            auto it = s.net.edgeIdx.find(id);
            if (it == s.net.edgeIdx.end()) throw std::runtime_error("unknown measurement edge " + id);
            o.edges.push_back(it->second);
        }
        if (o.edges.empty()) {
            for (size_t i = 0; i < s.net.edges.size(); ++i) {
                const Edge& e = s.net.edges[i];
                if (!e.lanes.empty() && (e.isNormal() || (f["withInternal"] == "true" && e.internal))) {
                    o.edges.push_back(static_cast<int>(i));
                }
            }
        }
        o.sums.resize(s.net.lanes.size());
    }
    // MSDetectorControl visits (period, begin) keys in order for a shared output file.
    std::stable_sort(means.begin(), means.end(), [](const MeanOutput& a, const MeanOutput& b) {
        return std::tie(a.period, a.start) < std::tie(b.period, b.start);
    });
    std::stable_sort(loops.begin(), loops.end(), [](const InductionLoop& a, const InductionLoop& b) {
        return a.period < b.period;
    });
    if (!loops.empty()) loopsByLane.resize(s.net.lanes.size());
    for (int i = 0; i < static_cast<int>(loops.size()); ++i) {
        if (!loopIdx.emplace(loops[i].id, i).second) throw std::runtime_error("duplicate induction loop " + loops[i].id);
        loopsByLane[loops[i].lane].push_back(i);
    }
}

bool MeanOutput::accepts(const Sim& s, int v) const {
    return s.now >= start && start < end && (types.empty() || types.count(s.vt(v).id));
}
void MeanValues::add(const MeanValues& x) {
    sample += x.sample;
    front += x.front;
    dist += x.dist;
    frontDist += x.frontDist;
    length += x.length;
    wait += x.wait;
    loss += x.loss;
    occupied += x.occupied;
    shortest = std::min(shortest, x.shortest);
    for (size_t i = 0; i < count.size(); ++i) count[i] += x.count[i];
}
void Measurements::crossing(const Sim& s, int v, int lane, Crossing event) {
    // MSMeanData_Net only counts notifyLeave on the vehicle's current lane.
    // A teleport can retain another lane's reminders until the next change.
    if (s.veh[v].aliasLane == lane) return;
    if (!loops.empty()) {
        // MSVehicle::leaveLane notifies every retained upstream reminder.
        // The lane changer has already moved the tail to its new lane by
        // the time we reduce the event, so use the pre-change footprint.
        if (event == Crossing::From || event == Crossing::Arrive || event == Crossing::Leave ||
            event == Crossing::Teleport || event == Crossing::Vaporize) {
            const Kin& before = event == Crossing::From ? s.kinSnap[v] : s.kin[v];
            for (int j = 0; j < before.nFurther(); ++j) {
                for (int i : loopsByLane[before.further[j]]) loops[i].leave(s, v, STEPS2TIME(s.now) + TS, true);
            }
        }
        for (int i : loopsByLane[lane]) {
            auto& loop = loops[i];
            if (event == Crossing::Depart || event == Crossing::To || event == Crossing::Enter) {
                const double p = s.kin[v].pos;
                if (p >= loop.pos && p - s.vt(v).length < loop.pos) loop.enter(s, v, STEPS2TIME(s.now));
            } else {
                loop.leave(s, v, STEPS2TIME(s.now) + TS, true);
            }
        }
    }
    for (auto& o : means) {
        if (!o.accepts(s, v)) continue;
        auto& counts = o.sums[lane].count;
        ++counts[static_cast<int>(event)];
        if (event == Crossing::Teleport || event == Crossing::Vaporize) ++counts[static_cast<int>(Crossing::Leave)];
    }
}
void Measurements::collect(const Sim& s) {
    for (const auto& lane : moves) {
        for (const auto& m : lane) {
            if (!loops.empty()) for (int i : loopsByLane[m.lane]) loops[i].move(s, m);
            if (means.empty()) continue;
            MeanValues delta;
            const double mean = integrateMove(s, m, delta);
            delta.count[static_cast<int>(Crossing::Enter)] = m.entered;
            delta.count[static_cast<int>(Crossing::Leave)] = m.left;
            for (auto& o : means) {
                if (!o.accepts(s, m.veh)) continue;
                bool waiting = mean < o.threshold;
                if (!waiting && o.relative > 0 && mean != DMAX) {
                    const double limit = currentLimit(s, m.veh);
                    waiting = limit > 0 && mean / limit < o.relative;
                }
                delta.wait = waiting ? delta.sample : 0;
                o.sums[m.lane].add(delta);
            }
        }
    }
}

void MeanOutput::row(const std::string& name, const MeanValues& x, double duration, double len,
                     double limit, int n, bool sublane) const {
    std::fprintf(out, "%s id=\"%s\"", lanes ? "            <lane" : "        <edge", xmlEscape(name).c_str());
    const auto wanted = [&](const char* key) { return attributes.empty() || attributes.count(key); };
    const auto attr = [&](const char* key, double value) {
        if (wanted(key)) std::fprintf(out, " %s=\"%.*f\"", key, sumoPrecision(), value);
    };
    const bool have = x.sample > minimum;
    const double bound = sublane ? DMAX : 1000. * n / std::max(NUMERICAL_EPS, x.shortest);
    const double density = std::min(bound, x.front / duration * 1000. / len);
    const double fallback = defaults ? limit : 0;
    attr("sampledSeconds", x.sample);
    if (have && x.frontDist > NUMERICAL_EPS) attr("traveltime", std::min(cap, len * x.front / x.frontDist));
    else if (defaults) attr("traveltime", limit > 0 ? len / limit : std::numeric_limits<double>::infinity());
    if (have) {
        attr("overlapTraveltime", x.dist > 0 ? std::min(cap, (len + x.length / x.sample) * x.sample / x.dist) : cap);
        attr("density", density);
    }
    if (x.sample > 0) attr("overlapDensity", std::min(bound, x.sample / duration * 1000. / len));
    if (have) {
        attr("laneDensity", density / n);
        attr("occupancy", x.occupied / duration / len / n * 100.);
        attr("waitingTime", x.wait);
        attr("timeLoss", x.loss);
    }
    if (have || defaults) {
        const double speed = have ? x.dist / x.sample : fallback;
        attr("speed", speed);
        attr("speedRelative", limit == 0 ? 0 : speed / limit);
    }
    static const char* const names[] = {"departed", "arrived", "entered", "left", "laneChangedFrom", "laneChangedTo",
                                         "vaporized", "teleported"};
    for (size_t i = 0; i < x.count.size(); ++i) {
        if ((i < 6 || x.count[i]) && wanted(names[i])) std::fprintf(out, " %s=\"%d\"", names[i], x.count[i]);
    }
    if (have) attr("flow", density * (x.front > minimum ? x.frontDist / x.front : fallback) * 3.6);
    attr("distance", x.frontDist);
    std::fputs("/>\n", out);
}
void MeanOutput::write(const Sim& s, Time until) {
    std::fprintf(out, "    <interval begin=\"%s\" end=\"%s\" id=\"%s\">\n",
                 formatSumoTime(STEPS2TIME(start)).c_str(), formatSumoTime(STEPS2TIME(until)).c_str(), xmlEscape(id).c_str());
    const double duration = STEPS2TIME(until - start);
    for (const int ei : edges) {
        const Edge& e = s.net.edges[ei];
        MeanValues total;
        bool include = false;
        int driving = 0, walking = 0;
        for (const int li : e.lanes) {
            const Lane& l = s.net.lanes[li];
            const auto& x = sums[li];
            const bool show = !exclude || (modified && l.speedModified) || x.sample > 0 ||
                              std::any_of(x.count.begin(), x.count.end(), [](int i) { return i != 0; });
            if (lanes && show) {
                if (!include) std::fprintf(out, "        <edge id=\"%s\">\n", xmlEscape(e.id).c_str());
                row(l.id, x, duration, l.length, l.speed, 1, s.opt.lateralResolution > 0);
            } else if (!lanes) {
                total.add(x);
                if (l.permissions & ~(VC_PEDESTRIAN | VC_WHEELCHAIR)) ++driving;
                else if (l.permissions) ++walking;
            }
            include |= show;
        }
        if (!include) continue;
        if (lanes) std::fputs("        </edge>\n", out);
        else row(e.id, total, duration, e.length, s.net.lanes[e.lanes.front()].speed,
                 driving ? driving : std::max(1, walking), s.opt.lateralResolution > 0);
    }
    std::fill(sums.begin(), sums.end(), MeanValues{});
    std::fputs("    </interval>\n", out);
    start = until;
}
void SignalRecord::update(const Sim& s, bool closing) {
    const auto& d = s.net.tls[signal];
    if (!runs.empty() && (closing || program != d.programID)) {
        std::fprintf(out, "    <tlLogic id=\"%s\" type=\"static\" programID=\"%s\">\n",
                     xmlEscape(d.id).c_str(), xmlEscape(program).c_str());
        for (const auto& phase : runs) {
            std::fprintf(out, "        <phase duration=\"%s\"%s state=\"%s\"",
                         formatSumoTime(STEPS2TIME(phase.duration)).c_str(),
                         phase.duration < TIME2STEPS(10) ? " " : "", xmlEscape(phase.state).c_str());
            if (!phase.name.empty()) std::fprintf(out, " name=\"%s\"", xmlEscape(phase.name).c_str());
            std::fputs("/>\n", out);
        }
        std::fputs("    </tlLogic>\n", out);
        runs.clear();
    }
    if (closing) return;
    if (runs.empty()) program = d.programID;
    const Phase& p = d.phases.at(s.tlsRT[signal].step);
    if (runs.empty() || runs.back().state != p.state) runs.push_back({p.state, p.name, 0});
    runs.back().duration += DELTA_T;
}

void SwitchRecord::update(const Sim& s) {
    const auto& d = s.net.tls.at(signal);
    const int index = s.tlsRT.at(signal).step;
    const auto& phase = d.phases.at(index);
    if (program == d.programID && state == phase.state) return;
    program = d.programID;
    state = phase.state;
    std::fprintf(out, "    <tlsState time=\"%s\" id=\"%s\" programID=\"%s\" phase=\"%d\" state=\"%s\"",
                 formatSumoTime(STEPS2TIME(s.now)).c_str(), xmlEscape(d.id).c_str(), xmlEscape(program).c_str(),
                 index, xmlEscape(state).c_str());
    if (!phase.name.empty()) std::fprintf(out, " name=\"%s\"", xmlEscape(phase.name).c_str());
    std::fputs("/>\n", out);
}

void Measurements::flush(const Sim& s, Time until, bool closing) {
    for (auto& record : signals) record.update(s, closing);
    if (!closing) for (auto& record : switches) record.update(s);
    for (auto& loop : loops) loop.flush(s, until, closing);
    for (auto& o : means) {
        if (until <= o.start || o.start > o.end - DELTA_T) continue;
        if (closing || until - o.start >= o.period) o.write(s, until);
    }
    if (closing) for (auto& file : files) file.second.close();
}
}  // namespace ps
