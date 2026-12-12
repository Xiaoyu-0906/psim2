// Microscopic measurement events. Only the simulation thread reduces and writes them.
#pragma once
#include "common.hpp"
#include "xml_output.hpp"
#include <map>
#include <set>
#include <array>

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
    double threshold = HALTING_SPEED, cap = 100000, minimum = 0;
    std::set<std::string> attributes, types;
    std::vector<int> edges;
    std::vector<MeanValues> sums;
    bool accepts(const Sim&, int v) const;
    void write(const Sim&, Time until);
    void row(const std::string&, const MeanValues&, double duration, double len,
             double speedLimit, int numLanes, bool sublane) const;
};
struct Measurements {
    std::map<std::string, XmlOutput> files;
    std::vector<MeanOutput> means;
    std::vector<std::vector<SensorMove>> moves;
    bool active() const { return !means.empty(); }
    void open(const Sim&);
    void crossing(const Sim&, int veh, int lane, Crossing);
    void collect(const Sim&);
    void flush(const Sim&, Time until, bool closing = false);
};
}  // namespace ps
