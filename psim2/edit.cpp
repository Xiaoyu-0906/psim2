// Runtime network edits, applied single-threaded at the start of a step
// (before any parallel phase), like TraCI commands between two SUMO steps.
// Supported so far: lane speed limit (traci.lane.setMaxSpeed), lane
// permissions (traci.lane.setAllowed) and the traffic light program.
// Topology changes are separate opt-in transactions (net_update.cpp).
// This format never changes junction topology.
//
// Edits file (--edits), one edit per line:
//   TIME LANE_SPEED lane speed
//   TIME LANE_PERMISSIONS lane class[,class...]   (or "none")
#include <algorithm>
#include <fstream>
#include <iterator>
#include <sstream>

#include "net_update.hpp"
#include "scene.hpp"

namespace ps {

SVCPermissions updates::classMask(const std::string& list) {
    if (list == "none") {
        return 0;
    }
    if (list == "all") {
        return VC_ALL;
    }
    if (list.empty() || list.back() == ',') throw std::runtime_error("empty vehicle class");
    SVCPermissions m = 0;
    std::stringstream ss(list);
    std::string c;
    while (std::getline(ss, c, ',')) {
        m |= vclassFromName(c);
    }
    return m;
}

namespace {
using TimedEdit = std::pair<Time, Sim::EditRequest>;

bool earlier(const TimedEdit& a, const TimedEdit& b) { return a.first < b.first; }

bool sameEdit(const TimedEdit& a, const TimedEdit& b) {
    const auto& x = a.second;
    const auto& y = b.second;
    return x.kind == y.kind && x.target == y.target && x.value == y.value &&
           x.closing == y.closing && x.speedModified == y.speedModified;
}

// Match complete same-time batches against the restored queue. Original file
// edits precede sign/rerouter events; edits from a later branch follow them.
// Never deduplicate two writes from the incoming file (e.g. 2 -> 8 -> 2).
void mergeEdits(std::vector<TimedEdit>& queue, size_t cursor, std::vector<TimedEdit>& input, bool hasDevices) {
    const size_t saved = queue.size();
    for (auto first = input.begin(); first != input.end();) {
        const auto last = std::upper_bound(first, input.end(), *first, earlier);
        auto range = std::equal_range(queue.begin() + cursor, queue.begin() + saved, *first, earlier);
        const auto count = last - first;
        const bool replay = range.second - range.first >= count &&
            (std::equal(first, last, range.second - count, sameEdit) ||
             (hasDevices && std::equal(first, last, range.first, sameEdit)));
        if (!replay) queue.insert(queue.end(), std::make_move_iterator(first), std::make_move_iterator(last));
        first = last;
    }
    std::inplace_merge(queue.begin() + cursor, queue.begin() + saved, queue.end(), earlier);
}
}  // namespace

void Sim::loadEdits(const std::string& file, bool restart) {
    std::ifstream in(file);
    if (!in) {
        throw std::runtime_error("cannot open " + file);
    }
    std::vector<TimedEdit> parsed;
    size_t number = 0;
    for (std::string line; std::getline(in, line);) {
        ++number;
        std::istringstream ls(line);
        std::string t, kind, target, value, extra;
        if (!(ls >> t) || t[0] == '#') continue;
        try {
            if (!(ls >> kind >> target >> value) || ((ls >> extra) && extra[0] != '#'))
                throw std::runtime_error("expected TIME ACTION LANE VALUE");
            const double seconds = sceneNumber(t, "edit time");
            if (seconds < 0 || seconds >= STEPS2TIME(TIME_MAX)) throw std::runtime_error("edit time out of range");
            const Time time = TIME2STEPS(seconds);
            if (restart && time < now) continue;  // the lane may have been removed since this edit
            EditRequest e{};
            e.target = sceneId(net.laneIdx, target, "lane");
            if (kind == "LANE_SPEED") {
                e.kind = EditRequest::LANE_SPEED;
                e.value = sceneNumber(value, "lane speed");
                if (e.value < 0) throw std::runtime_error("negative lane speed");
            } else if (kind == "LANE_PERMISSIONS") {
                e.kind = EditRequest::LANE_PERMISSIONS;
                e.value = updates::classMask(value);
            } else {
                throw std::runtime_error("unsupported edit " + kind);
            }
            parsed.emplace_back(time, std::move(e));
        } catch (const std::runtime_error& error) {
            throw std::runtime_error(file + ":" + std::to_string(number) + ": " + error.what());
        }
    }
    if (!in.eof()) throw std::runtime_error("cannot read edits from " + file);
    std::stable_sort(parsed.begin(), parsed.end(), earlier);
    if (scheduledEdits.empty()) scheduledEdits.swap(parsed);
    else mergeEdits(scheduledEdits, nextScheduledEdit, parsed, sceneHasSpeedSigns || hasRerouters());
}

void Sim::setLaneSpeed(int index, double speed, bool modified) noexcept {
    auto& lane = net.lanes[index];
    lane.speed = speed;
    lane.speedModified = modified;
    updateMaxBrakeDist(lane);
}

void Sim::applyEdits() {
    if (pendingEdits.empty()) return;
    const bool replayable = (netUpdates || opt.embedded) && !sceneHasSpeedSigns && !hasRerouters()
        && std::all_of(pendingEdits.begin(), pendingEdits.end(), [&](const EditRequest& e) {
            return (e.kind == EditRequest::LANE_PERMISSIONS || (e.kind == EditRequest::LANE_SPEED && e.speedModified))
                && e.closing < 0 && net.lanes.at(e.target).isNormal();
        });
    if (replayable) {
        if (!netUpdates) netUpdates = std::make_shared<NetworkUpdates>();
        for (const auto& e : pendingEdits) {
            const auto& lane = net.lanes[e.target];
            if (e.kind == EditRequest::LANE_SPEED) netUpdates->originalSpeed.try_emplace(lane.id, lane.speed);
            else netUpdates->originalPermissions.try_emplace(lane.id, lane.permissions);
        }
        ++netUpdates->attributeBatches;
    }
    bool permissions = false, permanent = false;
    std::vector<int> refreshEdges, permissionEdges;
    auto addAffected = [&](std::vector<int>& out, int e) {
        out.push_back(e);
        const auto& pred = net.edges[e].predecessors;
        out.insert(out.end(), pred.begin(), pred.end());
    };
    for (const EditRequest& e : pendingEdits) {
        switch (e.kind) {
            case EditRequest::LANE_SPEED:
                // MSLane::setMaxSpeed: no derived data besides the brake distance bound
                setLaneSpeed(e.target, e.value, e.speedModified);
                break;
            case EditRequest::LANE_PERMISSIONS: {
                net.edgeVersionPermissions = true;
                permissions = true;
                const int edge = net.lanes[e.target].edge;
                addAffected(permissionEdges, edge);
                if (e.closing < 0) {
                    net.lanes[e.target].permissions = (SVCPermissions)e.value;
                    net.lanes[e.target].origPermissions = (SVCPermissions)e.value;
                    permanent = true;
                } else {
                    net.setTransientPermissions(e.target, e.closing, e.reopen, (SVCPermissions)e.value);
                    // MSTriggeredRerouter::setPermissions: rebuildAllowedLanes() leaves the vehicles alone, only
                    // those on the edges of the rerouter update their best lanes (EDGE_REFRESH)
                    break;
                }
                // MSEdge::rebuildAllowedLanes(false, true): the edge and its predecessors
                // rebuild their allowed targets and the best lanes of their vehicles
                addAffected(refreshEdges, edge);
                break;
            }
            case EditRequest::EDGE_REFRESH:
                refreshEdges.push_back(e.target);
                permissions = true;
                break;
            case EditRequest::TLS_PROGRAM: {
                net.tls[e.target].phases = e.phases;
                TLSRT& r = tlsRT[e.target];
                r.step = 0;
                r.lastSwitch.assign(e.phases.size(), now);
                r.lastEnd.assign(e.phases.size(), now);
                r.nextSwitch = now + e.phases[0].duration;
                setTLSignals(e.target);
                break;
            }
        }
    }
    pendingEdits.clear();
    if (permissions) {
        auto uniqueEdges = [](std::vector<int>& edges) {
            std::sort(edges.begin(), edges.end());
            edges.erase(std::unique(edges.begin(), edges.end()), edges.end());
        };
        uniqueEdges(permissionEdges);
        net.refreshPermissions(permissionEdges);
        // A failed insertion (e.g. departLane="best" during a closure) can
        // cache continuations before the vehicle appears on any lane. After an
        // edit they are rebuilt on its next attempt. The closings of rerouters
        // leave them alone, as in SUMO.
        if (permanent) {
            for (int v : pending) {
                veh[v].bestLanes.clear();
            }
        }
        uniqueEdges(refreshEdges);
        for (int e : refreshEdges) {
            for (int l : net.edges[e].lanes) {
                for (int v : lanes[l].vehs) {
                    updateBestLanes(v, true);
                }
            }
        }
        refreshLaneChangeChecks(permissionEdges);
        if (rtActive || hasRerouters()) {
            buildRoutingGraph();
        }
    }
    ++net.version;
    seenNetVersion = net.version;
}

}  // namespace ps
