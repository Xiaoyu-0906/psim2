// Microscopic measurement events. Only the simulation thread reduces and writes them.
#pragma once
#include "common.hpp"
#include "xml_output.hpp"
#include <map>
#include <set>
#include <array>
#include <unordered_map>

namespace ps {
class Sim;
struct SensorMove {
    int veh, lane;
    double offset;  // add to the final lane position to get this reminder's coordinate
    bool entered, left;
};
enum class Crossing { Depart, Arrive, Enter, Leave, From, To, Vaporize, Teleport };
struct MeanValues {
    double sample = 0, front = 0, dist = 0, frontDist = 0, occupied = 0;
    double length = 0, wait = 0, loss = 0, shortest = DMAX;
    std::array<int, 8> count{};
    void add(const MeanValues& x);
};
struct MeanOutput {
    FILE* out = nullptr;
    std::string id;
    bool lanes = false, exclude = false, defaults = false, modified = false;
    Time start = 0, end = TIME_MAX, period = TIME_MAX;
    double threshold = HALTING_SPEED, relative = 0, cap = 100000, minimum = 0;
    std::set<std::string> attributes, types;
    std::vector<int> edges;
    std::vector<MeanValues> sums;
    bool accepts(const Sim&, int v) const;
    void write(const Sim&, Time until);
    void row(const std::string&, const MeanValues&, double duration, double len,
             double speedLimit, int numLanes, bool sublane) const;
};
// Vehicle E1 loops follow MSInductLoop in Eclipse SUMO 1.28.0 (EPL-2.0).
struct InductionLoop {
    struct Passage { int veh; double entry, exit, speed; bool early; };
    struct Reading {
        std::vector<std::string> ids;
        double speed = -1, length = -1, occupancy = 0, since = 0;
    };
    FILE* out = nullptr;
    std::string id;
    int lane = -1;
    Time start = 0, period = TIME_MAX;
    double pos = 0, end = 0, lastLeave = -3600;
    std::set<std::string> types;
    std::map<int,double> present;
    std::vector<Passage> recent;
    int entered = 0, passed = 0;
    double occupied = 0, speed = 0, inverse = 0, length = 0;
    void enter(const Sim&, int v, double at);
    void leave(const Sim&, int v, double at, bool early);
    void move(const Sim&, const SensorMove&);
    void flush(const Sim&, Time until, bool closing);
    Reading read(const Sim&) const;
};
// One block per uninterrupted program ID, aggregated by the observed light states.
struct SignalRecord {
    struct Run { std::string state, name; Time duration; };
    FILE* out = nullptr;
    int signal = -1;
    std::string program;
    std::vector<Run> runs;
    void update(const Sim&, bool closing);
};
// SaveTLSSwitchStates reports color or program changes. Phase index and
// name are attributes of an event, not independent triggers.
struct SwitchRecord {
    FILE* out = nullptr;
    int signal = -1;
    std::string program, state;
    void update(const Sim&);
};
struct Measurements {
    std::map<std::string, XmlOutput> files;
    std::vector<SignalRecord> signals;
    std::vector<SwitchRecord> switches;
    std::vector<MeanOutput> means;
    std::vector<std::vector<SensorMove>> moves;
    std::vector<InductionLoop> loops;
    std::unordered_map<std::string,int> loopIdx;
    std::vector<std::vector<int>> loopsByLane;
    bool active() const { return !means.empty() || !loops.empty(); }
    bool hasOutputs() const { return active() || !signals.empty() || !switches.empty(); }
    static std::string destination(const std::string& definition, std::string* root = nullptr);
    void open(const Sim&);
    void crossing(const Sim&, int veh, int lane, Crossing);
    void collect(const Sim&);
    void flush(const Sim&, Time until, bool closing = false);
};
}  // namespace ps
