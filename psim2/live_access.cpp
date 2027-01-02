// Incremental live permission checks. The owner maintains the index
// between worker barriers. A graph swap or checkpoint load discards it.
#include "net_update.hpp"
#include "departure.hpp"

#include <algorithm>
#include <atomic>
#include <deque>
#include <numeric>
#include <stdexcept>

namespace ps {
namespace {
// The index is an accelerator only. Large imported route sets must also
// work on a memory-limited simulation host. Count occurrences once per
// distinct occupied route, even when thousands of vehicles share it.
constexpr size_t minFleet = 256;
constexpr size_t maxOccurrences = 8 * 1024 * 1024;
constexpr size_t maxSlots = 2 * 1024 * 1024;
struct IndexLimit {};
}

struct AccessIndex {
    // Both ends of a membership have a back pointer for swap-and-pop.
    // Repeated visits to the same edge have distinct reverse entries.
    struct Ref { int id = -1, row = -1; };
    struct Route {
        int owners = 0;  // include names and finished slots for copy-on-write
        bool selected = false;
        std::vector<int> members;
        std::vector<Ref> roads;
    };
    std::vector<Route> routes;
    std::vector<Ref> heldBy;
    std::vector<std::vector<Ref>> byEdge;
    size_t names = 0, occurrences = 0;
    std::deque<std::atomic<bool>> dirty;
    std::atomic<size_t> dirtyCount{0};
    std::vector<int> dirtySlots;
    std::vector<int> edits, retry;
    std::vector<char> touched, selected;
    bool full = true;

    explicit AccessIndex(const Sim& s) {
        checkSize(s);
        byEdge.resize(s.net.edges.size());
        touched.resize(byEdge.size());
        edits.reserve(byEdge.size());
        routes.resize(s.routes.size());
        names = s.routeIdx.size();
        for (const auto& name : s.routeIdx) ++routes.at(name.second).owners;
    }

    static void checkSize(const Sim& s) {
        if (s.net.edges.size() > maxSlots || s.veh.size() > maxSlots || s.routes.size() > maxSlots)
            throw IndexLimit{};
    }

    // Routing workers can replace private routes concurrently. Reserve a
    // slot at most once per actor and do no vector growth on the workers.
    // The owner drains this log only after joining all worker batches.
    void changed(int v) noexcept {
        if (size_t(v) < dirty.size() && !dirty[v].exchange(true, std::memory_order_relaxed)) {
            dirtySlots[dirtyCount.fetch_add(1, std::memory_order_relaxed)] = v;
        }
    }

    // Release old high-water allocations as traffic moves between
    // districts. Keep small buckets warm for frequently edited turns.
    template<class T> static void trim(std::vector<T>& entries) {
        constexpr size_t small = 64;
        if (entries.capacity() > small && entries.size() < entries.capacity() / 4)
            std::vector<T>(entries).swap(entries);
    }

    void remove(int v, const Veh& next) {
        const auto [r, row] = heldBy[v];
        if (r < 0) return;
        auto& group = routes.at(r);
        --group.owners;
        if (row < 0) return;
        const int other = group.members.back();
        heldBy[other].row = row;
        group.members[row] = other;
        group.members.pop_back();
        trim(group.members);
        if (!group.members.empty()) return;
        // Popping one occurrence can change a later back pointer on the
        // very same route (a loop), so fetch each entry as we remove it.
        while (!group.roads.empty()) {
            const auto [edge, offset] = group.roads.back();
            auto& list = byEdge[edge];
            const auto moved = list.back();
            routes[moved.id].roads[moved.row].row = offset;
            list[offset] = moved;
            list.pop_back();
            trim(list);
            group.roads.pop_back();
            --occurrences;
        }
        if (next.route != r || next.status == VehStatus::REMOVED || next.status == VehStatus::ARRIVED)
            std::vector<Ref>().swap(group.roads);
    }

    void attach(const Sim& s, int v) {
        const auto& x = s.veh[v];
        auto& group = routes.at(x.route);
        ++group.owners;
        heldBy[v] = {x.route, -1};
        if (x.status == VehStatus::REMOVED || x.status == VehStatus::ARRIVED) return;
        if (group.members.empty()) {
            const auto& path = s.routes.at(x.route);
            if (path.size() > maxOccurrences - occurrences) throw IndexLimit{};
            occurrences += path.size();
            group.roads.reserve(path.size());
            for (int e : path) {
                auto& list = byEdge.at(e);
                group.roads.push_back({e, int(list.size())});
                list.push_back({x.route, int(group.roads.size()) - 1});
            }
        }
        heldBy[v].row = int(group.members.size());
        group.members.push_back(v);
    }

    std::vector<int> collect(const Sim& s) {
        checkSize(s);
        const size_t old = heldBy.size();
        routes.resize(s.routes.size());
        heldBy.resize(s.veh.size());
        selected.resize(s.veh.size());
        std::vector<int> result;
        auto select = [&](int v) {
            if (selected[v]) return;
            selected[v] = 1;
            result.push_back(v);
        };
        for (int v : retry) select(v);
        retry.clear();
        const auto count = dirtyCount.exchange(0, std::memory_order_relaxed);
        for (size_t i = 0; i < count; ++i) {
            const int v = dirtySlots[i];
            dirty[v].store(false, std::memory_order_relaxed);
            remove(v, s.veh[v]);
            attach(s, v);
            select(v);  // a client can supply an already disconnected route
        }
        dirtySlots.resize(s.veh.size());
        for (size_t i = old; i < s.veh.size(); ++i) {
            dirty.emplace_back(false);
            attach(s, int(i));
            select(int(i));
        }
        // A newly opened link need never have appeared in the broken
        // route. Always wake held requests and deferred junction exits.
        for (const auto& item : s.netUpdates->waiting) select(item.first);
        std::vector<int> groups;
        for (int edge : edits) {
            touched[edge] = 0;
            // A loop or a batch closing several segments of one shared
            // route must visit its vehicle list only once.
            if (full || result.size() > s.veh.size() / 2) continue;
            for (const auto& ref : byEdge[edge]) {
                auto& route = routes[ref.id];
                if (route.selected) continue;
                route.selected = true;
                groups.push_back(ref.id);
                for (int v : route.members) select(v);
            }
        }
        for (int r : groups) routes[r].selected = false;
        edits.clear();
        for (int v : result) selected[v] = 0;
        if (full || result.size() > s.veh.size() / 2) {
            result.resize(s.veh.size());
            std::iota(result.begin(), result.end(), 0);
            full = false;
        } else {
            std::sort(result.begin(), result.end());
        }
        return result;
    }
};

namespace updates {
void noteRoute(const Sim& s, int v) noexcept {
    if (s.netUpdates && s.netUpdates->access) s.netUpdates->access->changed(v);
}

void notePermission(NetworkUpdates& state, int edge) noexcept {
    state.live.accessChanged = true;
    auto* index = state.access.get();
    if (!index) return;
    if (size_t(edge) >= index->touched.size()) index->full = true;
    else if (!index->touched[edge]) {
        index->edits.push_back(edge);  // capacity reserved for every edge
        index->touched[edge] = 1;
    }
}

namespace {
using Mode = Options::AccessCheck;
struct Scan {
    AccessRepairs jobs;
    std::vector<int> deferred, restricted;
};

enum class Action : char { Unchanged, Repair, Defer, Restricted };
Action diagnose(const Sim& s, int v) {
    const auto& x = s.veh[v];
    if (s.netUpdates->waiting.count(v)) return Action::Repair;
    // An ordinary transfer still follows its virtual road. A displaced
    // car with a chosen path may be waiting for space, outside 'waiting'.
    // An edit can invalidate either path before the next admission pass.
    if (x.status != VehStatus::RUNNING && x.status != VehStatus::PENDING && !isRoadTransfer(s, v)) {
        const auto* trip = x.status == VehStatus::TELEPORTING ? liveTrip(s, v) : nullptr;
        if (!trip || !trip->offRoad) return Action::Unchanged;
    }
    if (!x.exr().via.empty() || x.exr().fullRoute >= 0) return Action::Unchanged;
    if (x.status == VehStatus::PENDING && x.forceReroute && x.rerouteLast < 0) return Action::Unchanged;
    const int current = s.curEdge(v);
    if (x.status == VehStatus::RUNNING && !s.net.edgeAllows(current, x.vclass))
        return s.isInternal(s.kin[v].lane) ? Action::Defer : Action::Restricted;
    if (firstBrokenTurn(s, v) == int(s.routes[x.route].size()) - 1 &&
        (x.status != VehStatus::PENDING || mayDepartFrom(s.net, x, current))) return Action::Unchanged;
    return x.status == VehStatus::RUNNING && s.isInternal(s.kin[v].lane) ? Action::Defer : Action::Repair;
}

Scan scan(Sim& s, const std::vector<int>* candidates = nullptr, const AccessIndex* index = nullptr) {
    const int count = int(candidates ? candidates->size() : s.veh.size());
    auto slot = [&](int i) { return candidates ? (*candidates)[i] : i; };
    std::vector<Action> actions(count);
    s.pool.parallel_for(count, [&](int i) { actions[i] = diagnose(s, slot(i)); }, 128);
    Scan result;
    for (int i = 0; i < count; ++i) {
        switch (actions[i]) {
            case Action::Repair: result.jobs.vehicles.push_back(slot(i)); break;
            case Action::Defer: result.deferred.push_back(slot(i)); break;
            case Action::Restricted: result.restricted.push_back(slot(i)); break;
            case Action::Unchanged: break;
        }
    }
    if (result.jobs.vehicles.empty()) return result;
    std::vector<int> owners;
    if (!index) {
        owners.resize(s.routes.size());
        for (const auto& x : s.veh) ++owners.at(x.route);
        for (const auto& named : s.routeIdx) ++owners.at(named.second);
    }
    for (int v : result.jobs.vehicles) {
        const int r = s.veh[v].route;
        result.jobs.shared.push_back((index ? index->routes.at(r).owners : owners.at(r)) > 1);
    }
    return result;
}
}  // namespace

AccessRepairs checkAccess(Sim& s) {
    auto& state = *s.netUpdates;
    auto& index = state.access;
    const auto mode = s.opt.accessCheck;
    std::vector<int> candidates;
    if (mode != Mode::Full && (mode != Mode::Auto || s.veh.size() >= minFleet) && !state.accessTooLarge) {
        try {
            if (!index || index->names != s.routeIdx.size()) index = std::make_shared<AccessIndex>(s);
            candidates = index->collect(s);
        } catch (const IndexLimit&) {
            index.reset();
            state.accessTooLarge = true;
        }
    }
    if (mode == Mode::Verify && !index) throw std::runtime_error("access verification exceeds index limit");
    auto result = scan(s, index ? &candidates : nullptr, index.get());
    if (mode == Mode::Verify) {
        const auto reference = scan(s);
        if (reference.jobs.vehicles != result.jobs.vehicles || reference.jobs.shared != result.jobs.shared ||
                reference.deferred != result.deferred || reference.restricted != result.restricted)
            throw std::runtime_error("live permission index differs from exhaustive scan");
    }
    state.lastAccess = {s.now, s.veh.size(), index ? candidates.size() : s.veh.size(),
                        result.jobs.vehicles.size(), result.deferred.size(), bool(index), mode == Mode::Verify};
    state.live.accessChanged = !result.deferred.empty();
    if (index) {
        index->retry = std::move(result.deferred);
        index->retry.insert(index->retry.end(), result.restricted.begin(), result.restricted.end());
    }
    return std::move(result.jobs);
}
}  // namespace updates
}  // namespace ps
