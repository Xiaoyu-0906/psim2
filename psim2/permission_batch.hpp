// Permanent lane permissions at an owner-thread boundary. TraCI edits
// and the native --edits stream use the same network and vehicle builders.
#pragma once

#include "net_update.hpp"
#include "scene.hpp"
#include <algorithm>
#include <set>
#include <stdexcept>
#include <string_view>
#include <unordered_map>

namespace ps::updates {

struct PermissionBatch {
    void prepare(Sim& s, const NetworkUpdates& history,
                 const std::vector<std::pair<std::string, std::string>>& permissions) {
        if (permissions.empty()) throw std::runtime_error("missing lane permissions");
        checkScene(s);
        // The request owns every key until preparation ends.
        std::unordered_map<std::string_view, SVCPermissions> masks;
        std::set<int> seen;
        lanes.reserve(permissions.size());
        for (const auto& [id, classes] : permissions) {
            const int index = sceneId(s.net.laneIdx, id, "lane");
            const auto& lane = s.net.lanes[index];
            if (!seen.insert(index).second) throw std::runtime_error("duplicate lane permission: " + id);
            auto [it, inserted] = masks.try_emplace(classes);
            if (inserted) it->second = classMask(classes);
            add(s, index, it->second);
            if (!history.originalPermissions.count(id)) originals.emplace(id, lane.permissions);
        }
        stage(s);
    }

    void prepareRestoration(Sim& s, const std::vector<std::pair<int, SVCPermissions>>& masks) {
        if (masks.empty()) return;
        checkScene(s);
        lanes.reserve(masks.size());
        for (const auto& [index, mask] : masks) add(s, index, mask);
        stage(s);
    }

    void apply(Sim& s, NetworkUpdates& history) noexcept {
        history.originalPermissions.merge(originals);
        if (!lanes.empty()) {
            exchange(s);
            if (walks) walks->commitPeople(s);
            if (history.live.enabled)
                for (const auto& row : lanes) notePermission(history, s.net.lanes[row.lane].edge);
            // A prior static route query can leave these masks populated.
            // Only publish them after the receipt succeeds, never on preview.
            if (!s.rtPerm.empty()) {
                for (const auto& row : edges) s.refreshRoutingPermissions(row.edge);
            }
            // Pending insertions can have lane choices from a failed attempt.
            for (int v : s.pending) s.veh[v].bestLanes.clear();
        }
    }

private:
    static void checkScene(const Sim& s) {
        const bool live = s.netUpdates && s.netUpdates->live.enabled;
        if (s.net.haveTransientPermissions || !s.net.permissionChanges.empty() || s.hasRerouters() ||
            (!live && (s.rtActive || s.rtAdapt)) || s.sceneHasSpeedSigns)
            throw std::runtime_error("permission batch conflicts with active routing or signs");
        if (s.railActive || s.sublane)
            throw std::runtime_error("permission batch requires discrete road traffic");
    }

    void add(const Sim& s, int index, SVCPermissions mask) {
        const auto& lane = s.net.lanes.at(index);
        if (!lane.isNormal() || isRailway(lane.permissions) || isRailway(mask))
            throw std::runtime_error("not an ordinary road lane: " + lane.id);
        lanes.push_back({index, mask, mask});
    }

    void stage(Sim& s) {
        if (s.netUpdates && s.netUpdates->live.enabled && (!s.persons.empty() || !s.busStops.empty())) {
            std::vector<std::pair<int, SVCPermissions>> changes;
            changes.reserve(lanes.size());
            for (const auto& row : lanes) changes.emplace_back(row.lane, row.mask);
            walks = stageWalkingPermissions(s, changes);
        }
        std::vector<int> affected;
        for (const auto& row : lanes) {
            const auto& lane = s.net.lanes[row.lane];
            affected.push_back(lane.edge);
            const auto& pred = s.net.edges[lane.edge].predecessors;
            affected.insert(affected.end(), pred.begin(), pred.end());
        }
        std::sort(affected.begin(), affected.end());
        affected.erase(std::unique(affected.begin(), affected.end()), affected.end());
        edges.reserve(affected.size());
        for (int edge : affected) {
            edges.push_back({edge, {}, 0});
            for (int lane : s.net.edges[edge].lanes) {
                for (int link : s.net.lanes[lane].links)
                    links.emplace_back(link, s.net.links[link].permissions);
                for (int v : s.lanes[lane].vehs)
                    choices.push_back({v, {}, -1, -1, s.veh[v].currentLaneInBestLanes});
            }
        }

        // These builders read through Sim. Give them temporary storage
        // for exactly their write set. The owner has joined all workers,
        // and there is no I/O, client dispatch or callback in this scope.
        // Restore the old view even if a builder fails to allocate.
        // A trial can recompute a stochastic continuation. Swap in a
        // private stream set before doing so, as for the lane caches.
        if (s.replay && std::any_of(choices.begin(), choices.end(),
                [&](const auto& choice) { return s.vt(choice.vehicle).lcContRight < 1; })) {
            replay = std::make_unique<OrderedRandom>(*s.replay);
        }
        exchange(s);
        struct Restore {
            PermissionBatch& batch;
            Sim& sim;
            ~Restore() { batch.exchange(sim); }
        } restore{*this, s};
        s.net.refreshPermissions(affected);
        for (const auto& choice : choices) s.updateBestLanes(choice.vehicle, true);
        s.refreshLaneChangeChecks(affected);
    }

    struct LaneChange { int lane; SVCPermissions mask, original; };
    struct EdgeChange { int edge; std::vector<Network::AllowedSet> allowed; char check; };
    struct Choice {
        int vehicle;
        std::vector<std::vector<LaneQ>> best;
        int edge, internal, position;
    };
    std::map<std::string, SVCPermissions> originals;
    std::vector<LaneChange> lanes;
    std::vector<EdgeChange> edges;
    std::vector<std::pair<int, SVCPermissions>> links;
    std::vector<Choice> choices;
    std::unique_ptr<OrderedRandom> replay;
    Preview walks;
    bool changed = true;

    void exchange(Sim& s) noexcept {
        using std::swap;
        if (replay) swap(s.replay, replay);
        swap(s.net.edgeVersionPermissions, changed);
        for (auto& row : lanes) {
            auto& lane = s.net.lanes[row.lane];
            swap(lane.permissions, row.mask);
            swap(lane.origPermissions, row.original);
        }
        for (auto& [index, mask] : links) swap(s.net.links[index].permissions, mask);
        for (auto& row : edges) {
            swap(s.net.myAllowed[row.edge], row.allowed);
            swap(s.lcCheckOpened[row.edge], row.check);
        }
        for (auto& row : choices) {
            auto& v = s.veh[row.vehicle];
            swap(v.bestLanes, row.best);
            swap(v.lastBestLanesEdge, row.edge);
            swap(v.lastBestLanesInternalLane, row.internal);
            swap(v.currentLaneInBestLanes, row.position);
        }
    }
};

}  // namespace ps::updates
