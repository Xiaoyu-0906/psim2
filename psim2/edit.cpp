// Runtime network edits, applied single-threaded at the start of a step
// (before any parallel phase), like TraCI commands between two SUMO steps.
// Supported so far: lane speed limit (traci.lane.setMaxSpeed), lane
// permissions (traci.lane.setAllowed) and the traffic light program.
// Edits that change junction topology need the right-of-way logic of the
// edited junction to be recomputed (netconvert's job in SUMO) and are not
// supported yet.
//
// Edits file (--edits), one edit per line:
//   TIME LANE_SPEED lane speed
//   TIME LANE_PERMISSIONS lane class[,class...]   (or "none")
#include <algorithm>
#include <fstream>
#include <sstream>

#include "model.hpp"

namespace ps {

static SVCPermissions classMask(const std::string& list) {
    if (list == "none") {
        return 0;
    }
    if (list == "all") {
        return VC_ALL;
    }
    SVCPermissions m = 0;
    std::stringstream ss(list);
    std::string c;
    while (std::getline(ss, c, ',')) {
        m |= vclassFromName(c);
    }
    return m;
}

// restart: the checkpoint brings the edits it had not reached yet. Add those of the file from the loaded time on
// that are not among them, so the file of the saved run continues exactly and a new file starts a branch.
void Sim::loadEdits(const std::string& file, bool restart) {
    std::ifstream in(file);
    if (!in) {
        throw std::runtime_error("cannot open " + file);
    }
    std::string line;
    while (std::getline(in, line)) {
        std::istringstream ls(line);
        std::string t, kind, target, value;
        if (!(ls >> t) || t[0] == '#') {
            continue;
        }
        ls >> kind >> target >> value;
        EditRequest e;
        e.target = net.laneIdx.at(target);
        if (kind == "LANE_SPEED") {
            e.kind = EditRequest::LANE_SPEED;
            e.value = std::stod(value);
        } else if (kind == "LANE_PERMISSIONS") {
            e.kind = EditRequest::LANE_PERMISSIONS;
            e.value = classMask(value);
        } else {
            throw std::runtime_error("unsupported edit " + kind);
        }
        const Time time = TIME2STEPS(std::stod(t));
        if (restart && (time < now || std::any_of(scheduledEdits.begin() + nextScheduledEdit, scheduledEdits.end(),
                [&](const auto& s) { return s.first == time && s.second.kind == e.kind && s.second.target == e.target
                                            && s.second.value == e.value; }))) {
            continue;
        }
        scheduledEdits.push_back({time, e});
    }
    std::stable_sort(scheduledEdits.begin() + nextScheduledEdit, scheduledEdits.end(),
                     [](const auto& a, const auto& b) { return a.first < b.first; });
}

void Sim::applyEdits() {
    if (pendingEdits.empty()) {
        return;
    }
    bool permissions = false, permanent = false;
    std::vector<int> refreshEdges;
    for (const EditRequest& e : pendingEdits) {
        switch (e.kind) {
            case EditRequest::LANE_SPEED:
                // MSLane::setMaxSpeed: no derived data besides the brake distance bound
                net.lanes[e.target].speed = e.value;
                net.lanes[e.target].speedModified = e.speedModified;
                break;
            case EditRequest::LANE_PERMISSIONS: {
                net.edgeVersionPermissions = true;
                permissions = true;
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
                const int edge = net.lanes[e.target].edge;
                refreshEdges.push_back(edge);
                for (int p : net.edges[edge].predecessors) {
                    refreshEdges.push_back(p);
                }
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
        // MSLink::updatePermissions: link permissions only ever increase (transient reductions would make
        // the best lanes invalid)
        for (Link& k : net.links) {
            k.permissions |= net.lanes[k.laneBefore].permissions & net.lanes[k.lane].permissions
                             & (k.via < 0 ? VC_ALL : net.lanes[k.via].permissions);
        }
        net.computeAllowedLanes();
        // A failed insertion (e.g. departLane="best" during a closure) can
        // cache continuations before the vehicle appears on any lane. After an
        // edit they are rebuilt on its next attempt. The closings of rerouters
        // leave them alone, as in SUMO.
        if (permanent) {
            for (int v : pending) {
                veh[v].bestLanes.clear();
            }
        }
        std::sort(refreshEdges.begin(), refreshEdges.end());
        refreshEdges.erase(std::unique(refreshEdges.begin(), refreshEdges.end()), refreshEdges.end());
        for (int e : refreshEdges) {
            for (int l : net.edges[e].lanes) {
                for (int v : lanes[l].vehs) {
                    updateBestLanes(v, true);
                }
            }
        }
        computeEdgeLevels();
        if (rtActive || hasRerouters()) {
            buildRoutingGraph();
        }
    }
    ++net.version;
    updateMaxBrakeDist();
    seenNetVersion = net.version;
}

}  // namespace ps
