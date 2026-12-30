// Optional ordered simulation draws. Based on Eclipse SUMO 1.28.0
// MSLane::initRNGs, RandHelper and Distribution_Parameterized
// (DLR and contributors, EPL-2.0). See NOTICE.
#pragma once
#include "common.hpp"
#include <array>
#include <cstdint>
#include <limits>
#include <random>
#include <stdexcept>
#include <vector>

namespace ps {
struct OrderedRandom {
    // SUMO's default --thread-rngs. In each parallel planning or
    // execution range, one task owns all lanes using a given generator.
    static constexpr int streamCount = 64;
    struct LaneStreams {
        std::vector<uint8_t> byLane;
        uint8_t next = 0;
        void append() {
            byLane.push_back(next);
            next = (next + 1) % streamCount;
        }
    } streams;
    std::mt19937 parser, global;
    std::array<std::mt19937, streamCount> driving;
    std::array<std::vector<int>, streamCount> groups;  // transient task indices
    struct Sample {
        int type = -1;
        double speed = -1;
    };
    std::vector<Sample> samples;  // released once all vehicle records are read
    std::vector<int> buildOrder;  // explicit loads and due flow members, released after device setup

    explicit OrderedRandom(unsigned seed) : parser(seed), global(seed) {
        for (unsigned i = 0; i < driving.size(); ++i) driving[i].seed(seed + i);
    }
    static double draw(std::mt19937& rng) { return double(rng()) / 4294967296.0; }
    double globalDraw() { return draw(global); }
    double lane(int index) { return draw(driving[streams.byLane.at(index)]); }
    int tie(int index) { return int(driving[streams.byLane.at(index)]() & 1); }

    size_t pick(size_t count) {
        if (!count || count > std::numeric_limits<unsigned>::max())
            throw std::runtime_error("invalid random choice count");
        unsigned mask = 0;
        while (mask < count - 1) mask = 2 * mask + 1;
        size_t value;
        do { value = global() & mask; } while (value >= count);
        return value;
    }

    double speedFactor(double mean, double dev, double low, double high) {
        if (dev <= 0) return mean;
        // Bound pathological truncated distributions. A silent fallback
        // would change both this vehicle and every later parsing draw.
        constexpr int maxAttempts = 1000;
        for (int trial = 0; trial < maxAttempts; ++trial) {
            const double x = randNormPolar(mean, dev, [&] { return draw(parser); });
            if (x >= low && x <= high) return std::round(x * 10000.) / 10000.;
        }
        throw std::runtime_error("could not sample a bounded speed factor");
    }
};
}  // namespace ps
