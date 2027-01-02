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
    struct Limits {
        std::vector<Time> minimumMs;
        std::vector<double> ceiling;
        double minFactor = 1;
    };
    size_t prepareLimits(const Sim& s, Limits& limits) const;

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

    void run(const Sim& s, ThreadPool& pool) const { dispatch(s, pool, nullptr); }

    // Only live repairs opt into the reverse search. Its scratch space
    // cannot survive this call or cross a graph publication.
    size_t runRepairs(const Sim& s, ThreadPool& pool) const {
        Limits limits;
        const auto bounded = prepareLimits(s, limits);
        dispatch(s, pool, bounded ? &limits : nullptr);
        return bounded;
    }

private:
    void dispatch(const Sim& s, ThreadPool& pool, const Limits* limits) const {
        pool.parallel_for(int(groups.size()), [&](int i) {
            auto& ws = Sim::routingScratch();
            const auto& group = groups[i];
            ws.staticEffort = group.fixed;
            ws.queryTime = STEPS2TIME(s.now);
            ws.prohibited = nullptr;
            ws.timeOverflow = false;
            if (limits && limits->ceiling[i] > 0) {
                const Sim::RoadBound bound{limits->minimumMs, limits->minFactor / group.driver.speedFactor,
                                           limits->ceiling[i]};
                if (s.roadTree(group.from, group.driver, ws, group.targets.data(), 1, &bound)) return;
                // A feasible upper path existed. Recover with the full
                // unbounded search if the limited pass returned no path.
            }
            s.roadTree(group.from, group.driver, ws, group.targets.data(), group.targets.size());
        }, groups.size() < size_t(pool.size()) * 4 ? 1 : 4);
    }
};
}  // namespace ps
