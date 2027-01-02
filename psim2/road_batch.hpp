// Group independent road queries at one owner boundary. This class borrows
// output vectors until run() joins. It never caches results across calls.
#pragma once
#include "model.hpp"

#include <map>
#include <tuple>

namespace ps {
class RoadBatch {
    // All inputs to edge costs, permissions and tie breaking are fixed by
    // this profile and the graph snapshot. Railway routing is never shared.
    using Key = std::tuple<int, SVCPermissions, int, int, double, double, uint32_t, bool>;
    struct Group {
        int from;
        Sim::RouteProfile driver;
        bool fixed;
        std::vector<Sim::RoadTarget> targets;
    };
    std::map<Key, size_t> lookup;
    std::vector<Group> groups;

public:
    void add(const Sim& s, int from, int to, const Sim::RouteProfile& driver,
             bool fixed, std::vector<int>& result) {
        const uint32_t seed = s.opt.weightsRandomFactor == 1. ? 0u : driver.seed;
        const Key key{from, driver.vclass, driver.type, driver.mode,
                      driver.speedFactor, driver.maxSpeed, seed, fixed};
        const auto [it, added] = lookup.try_emplace(key, groups.size());
        if (added) groups.push_back({from, driver, fixed, {}});
        groups[it->second].targets.push_back({to, &result});
    }

    size_t size() const { return groups.size(); }

    void run(const Sim& s, ThreadPool& pool) const {
        pool.parallel_for(int(groups.size()), [&](int i) {
            auto& ws = Sim::routingScratch();
            const auto& group = groups[i];
            ws.staticEffort = group.fixed;
            ws.queryTime = STEPS2TIME(s.now);
            ws.prohibited = nullptr;
            ws.timeOverflow = false;
            s.roadTree(group.from, group.driver, ws, group.targets.data(), group.targets.size());
        }, groups.size() < size_t(pool.size()) * 4 ? 1 : 4);
    }
};
}  // namespace ps
