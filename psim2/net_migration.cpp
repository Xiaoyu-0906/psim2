// Rebuild on an isolated graph. No mutation of a live Sim during validation.
#include "net_update.hpp"
#include "scene.hpp"

#include <array>
#include <charconv>
#include <exception>
#include <filesystem>
#include <limits>
#include <unordered_set>

namespace ps::updates {
namespace {
// These guards run for every lane, route edge and vehicle. Avoid
// allocating a diagnostic on the successful path.
void require(bool ok, const char* reason) {
    if (!ok) throw std::runtime_error(reason);
}
void require(bool ok, const char* reason, const std::string& id) {
    if (!ok) throw std::runtime_error(reason + id);
}

Options stagingOptions(const Sim& s) {
    Options o = s.opt;
    o.threads = 1;
    o.embedded = true;  // do not change the caller's scheduling policy
    return o;
}

void reserveNetwork(Network& n, const Network& live) {
    auto capacity = [](size_t current) { return current + current / 8 + 1; };
    n.lanes.reserve(capacity(live.lanes.size()));
    n.edges.reserve(capacity(live.edges.size()));
    n.links.reserve(capacity(live.links.size()));
    n.junctions.reserve(capacity(live.junctions.size()));
    n.laneIdx.reserve(capacity(live.lanes.size()));
    n.edgeIdx.reserve(capacity(live.edges.size()));
    n.junctionIdx.reserve(capacity(live.junctions.size()));
}

// The detached parser may run concurrently with simulation steps.
// Only records writing to its private network or signal areas are accepted.
// In particular STEP would mutate the process-wide time base.
bool readNetwork(Sim& s, const std::unordered_map<std::string, int>& edgeOrder,
                 const std::string& path, uint32_t& crc, std::string* text,
                 const std::function<bool()>& cancelled = {}) {
    // Supersession is checked against one atomic generation. A direct
    // synchronous publication has no cancellation callback.
    constexpr size_t block = 256;
    static const std::unordered_set<std::string> tags = {
        "NETVERSION", "LEFTHAND", "NOINTERNAL", "EDGE", "ETYPE", "LANE", "LIMIT", "LANEZ",
        "LBIDI", "JUNC", "REQ", "CONN", "TLS", "TLPROGRAM", "PHASE", "ALTPHASE", "ROUNDABOUT",
        "TLPARAM", "ALTPARAM", "TLCOND", "TLFUNC", "TLASSIGN", "TLLOOP", "TLAREA", "ACCELLANE", "STOPOFFSET"};
    std::ifstream in(path, std::ios::binary);
    require(bool(in), "cannot open candidate network ", path);
    Network& n = s.net;
    // computeEdgeLevels breaks cycles and ties by numeric edge order. Load
    // surviving road blocks in their LIVE relative order, then append new
    // IDs in lexical order. An unrelated edit must not reschedule traffic
    // just because the candidate writer enumerated its edges differently.
    // Stream the common prefix. One deletion can defer the whole rest
    // of a city, but its old ranks are already dense and unique. Only
    // genuinely new IDs need a lexical sort.
    using Block = std::vector<std::pair<size_t, std::string>>;
    std::vector<Block> pending;
    std::map<std::string, Block> added;
    Block* deferred = nullptr;
    size_t next = 0, number = 0;
    bool inEdges = false, done = false;
    auto edgeField = [](std::string_view tag) {
        return tag == "ETYPE" || tag == "LANE" || tag == "LIMIT" || tag == "LANEZ" ||
               tag == "ACCELLANE" || tag == "STOPOFFSET";
    };
    auto flush = [&] {
        std::vector<std::string> tokens;
        size_t parsed = 0;
        auto load = [&](const Block& rows) {
            for (const auto& [index, line] : rows) {
                if (cancelled && parsed++ % block == 0 && cancelled()) return false;
                splitSceneRecord(line, tokens);
                s.loadRecord(tokens, index);
            }
            return true;
        };
        for (const auto& rows : pending) if (!rows.empty() && !load(rows)) return false;
        for (const auto& entry : added) if (!load(entry.second)) return false;
        pending.clear();
        added.clear();
        deferred = nullptr;
        inEdges = false;
        done = true;
        return true;
    };
    std::vector<std::string> fields;
    for (std::string line; std::getline(in, line);) {
        if (cancelled && number % block == 0 && cancelled()) return false;
        ++number;
        fingerprint(crc, line);
        if (text) {
            text->append(line);
            if (!in.eof()) text->push_back('\n');
        }
        // A deferred lane can contain a long polyline. Tokenize its
        // fields once when loading the block, keeping its source line.
        if (deferred && edgeField(sceneTag(line))) {
            deferred->emplace_back(number, std::move(line));
            continue;
        }
        splitSceneRecord(line, fields);
        if (fields.empty() || fields[0][0] == '#') continue;
        const auto& tag = fields[0];
        if (!tags.count(tag)) throw std::runtime_error("expected network-only records at line " + std::to_string(number));
        if (tag == "EDGE") {
            require(!done && fields.size() >= 2, "invalid candidate edge section");
            inEdges = true;
            const auto& id = fields[1];
            const auto it = edgeOrder.find(id);
            if (it == edgeOrder.end()) {
                auto [entry, unique] = added.try_emplace(id);
                require(unique, "duplicate candidate edge ", id);
                deferred = &entry->second;
            } else {
                const auto rank = size_t(it->second);
                require(rank >= next && (pending.empty() || pending.at(rank).empty()),
                        "duplicate candidate edge ", id);
                if (rank == next) {
                    ++next;
                    deferred = nullptr;
                } else {
                    if (pending.empty()) pending.resize(edgeOrder.size());
                    deferred = &pending.at(rank);
                }
            }
        } else if (inEdges && !edgeField(tag)) {
            if (!flush()) return false;
        }
        if (deferred) deferred->emplace_back(number, std::move(line));
        else s.loadRecord(fields, number);
    }
    if (inEdges && !flush()) return false;
    if (cancelled && cancelled()) return false;
    require(in.eof() && !in.bad() && !n.edges.empty(), "incomplete candidate network");
    require(n.lanes.size() == n.laneIdx.size() && n.edges.size() == n.edgeIdx.size()
            && n.junctions.size() == n.junctionIdx.size() && n.tls.size() == n.tlsIdx.size(),
            "duplicate candidate ID");
    for (const Lane& l : n.lanes) {
        require(l.shape.size() >= 2 && l.speed > 0, "invalid geometry or speed on ", l.id);
        if (!l.internal) continue;
        require(l.links.size() == 1 && l.incoming.size() == 1, "ambiguous internal lane ", l.id);
        const Lane* p = &l;
        for (size_t hops = 0; p->internal; ++hops) {
            require(hops < n.lanes.size() && p->incoming.size() == 1, "invalid internal chain ", l.id);
            p = &n.lanes[p->incoming[0].lane];
        }
    }
    for (const Link& link : n.links) {
        require(link.via < 0 || n.lanes[link.via].internal, "non-internal via lane");
        require(!n.lanes[link.lane].internal, "internal link target");
    }
    for (const Junction& j : n.junctions) {
        if (j.logic && !j.intLanes.empty()) {
            size_t count = 0;
            for (int l : j.incLanes) for (int i : n.lanes[l].links) {
                const auto& to = n.lanes[n.links[i].lane];
                if (!to.walkingArea && (!n.lanes[l].walkingArea || to.crossing)) ++count;
            }
            require(j.intLanes.size() >= count, "incomplete junction lanes ", j.id);
        }
        for (int l : j.intLanes)
            require(!n.lanes[l].incoming.empty() && !n.lanes[l].links.empty(),
                    "unconnected internal lane ", n.lanes[l].id);
    }
    for (const auto& ref : n.pendingTL)
        require(ref.index <= int(n.links.size()), "signal index out of bounds");
    if (cancelled && cancelled()) return false;
    n.finish(number);
    return true;
}

bool sameProgram(const SignalProgram& a, const SignalProgram& b) {
    if (a.type != b.type || a.programID != b.programID || a.offset != b.offset ||
            a.params != b.params || a.phases.size() != b.phases.size() || a.conditions != b.conditions ||
            a.assignments != b.assignments || a.functions != b.functions) return false;
    for (size_t i = 0; i < a.phases.size(); ++i) {
        const auto& x = a.phases[i];
        const auto& y = b.phases[i];
        if (std::tie(x.duration, x.minDur, x.maxDur, x.state, x.next, x.name,
                     x.earliestEnd, x.latestEnd, x.earlyTarget, x.finalTarget) !=
            std::tie(y.duration, y.minDur, y.maxDur, y.state, y.next, y.name,
                     y.earliestEnd, y.latestEnd, y.earlyTarget, y.finalTarget)) return false;
    }
    return true;
}

int lookup(const std::unordered_map<std::string, int>& table, const std::string& id) {
    auto it = table.find(id);
    return it == table.end() ? -1 : it->second;
}

// Resolve static identities before looking at any occupant. A permutation of
// the file's edge blocks alone must not change the simulator's tie breakers.
struct Correspondence : RoadBinding {
    std::vector<int> links;
    // A signal-controlled turn keeps its identity across a rebuilt junction:
    // same approach lane, same target lane, same direction. `links` stays
    // strict (unchanged junctions only); this map only checks signal indices.
    std::vector<int> movements;
    std::set<std::string> changed;
    bool retainedRoadsStable = true;  // adds/removals in detached components only
    bool localSignals = false;
    std::vector<int> signalSources;  // candidate -> surviving old program, or -1
    std::vector<int> loopTargets;  // original -> matching generated detector, or -1
    bool identical = true;  // except for the ordinary speed changes below
    std::vector<std::pair<int, double>> speeds;

    int previousLink(int i) const {
        if (i < 0 || links.at(i) < 0) return -1;
        const int lane = old.links[i].laneBefore;
        return changed.count(old.edges[old.lanes[lane].edge].to) ? -1 : links[i];
    }
    bool sameList(const std::vector<int>& a, const std::vector<int>& b) const {
        return a.size() == b.size() && std::equal(a.begin(), a.end(), b.begin(),
                                                  [&](int i, int j) { return lanes[i] == j; });
    }
    bool sameController(int i, int j) const {
        if (i < 0 || j < 0) return i == j;
        return old.tls.at(i).id == net.tls.at(j).id;
    }
    // A named detector, alternate program or switching rule can observe
    // detector numbers. Those networks still use the strict binding below.
    static bool generatedOnly(const Network& n) {
        if (!n.signalLoops.empty()) return false;
        for (const auto& d : n.tls) {
            if (!d.alternatives.empty()) return false;
            if (d.type == "static") continue;
            if (d.type != "actuated" || !d.params.empty() || !d.conditions.empty() ||
                    !d.assignments.empty() || !d.functions.empty()) return false;
            for (const auto& p : d.phases)
                if (!p.earlyTarget.empty() || !p.finalTarget.empty()) return false;
        }
        return true;
    }
    // An independent controller can appear or disappear. Match survivors
    // by external ID. Slots can shift even far away from the work site.
    bool bindLocalSignals(const Sim& live, const std::vector<SignalProgram>& input) {
        if (!generatedOnly(old) || !generatedOnly(net) || !live.programSchedules.empty() ||
                !live.client.inactivePrograms.empty() || !live.sensors.signals.empty() ||
                !live.sensors.switches.empty() || !live.signalAreas.empty() || !live.arrivalLoops.empty()) return false;
        auto invalidate = [&](const Network& graph, const TLSDef& signal) {
            identical = false;
            for (const auto& group : signal.links) for (int link : group) {
                const auto& lane = graph.lanes.at(graph.links.at(link).laneBefore);
                changed.insert(graph.edges.at(lane.edge).to);
            }
        };
        signalSources.assign(net.tls.size(), -1);
        for (size_t i = 0; i < old.tls.size(); ++i) {
            const auto& a = old.tls[i];
            const auto& base = input.empty() ? static_cast<const SignalProgram&>(a) : input.at(i);
            const int j = lookup(net.tlsIdx, a.id);
            if (j != int(i)) identical = false;
            if (a.type == "actuated" || (j >= 0 && net.tls[j].type == "actuated")) {
                require(sameProgram(base, a), "cannot change client-controlled signal ", a.id);
                if (j < 0) {
                    require(!live.tlsRT.at(i).forced, "cannot remove client-controlled signal ", a.id);
                    invalidate(old, a);
                } else {
                    // Changed turn groups get candidate-local detector
                    // bindings. They must still serve the same phases.
                    require(sameProgram(base, net.tls[j]), "signal program changed: ", a.id);
                    signalSources[j] = int(i);
                }
                continue;
            }
            bool keep = j >= 0 && sameProgram(base, net.tls[j]) && a.links.size() == net.tls[j].links.size();
            for (size_t k = 0; keep && k < a.links.size(); ++k) {
                std::vector<int> mapped, incoming(net.tls[j].links[k]);
                for (int l : a.links[k]) mapped.push_back(movements[l]);
                std::sort(mapped.begin(), mapped.end());
                std::sort(incoming.begin(), incoming.end());
                keep = mapped == incoming;
            }
            if (keep) {
                signalSources[j] = int(i);
                static_cast<SignalProgram&>(net.tls[j]) = a;
            } else {
                require(sameProgram(base, a), "cannot replace client-controlled signal ", a.id);
                invalidate(old, a);
            }
        }
        for (size_t j = 0; j < net.tls.size(); ++j)
            if (signalSources[j] < 0) invalidate(net, net.tls[j]);
        return true;
    }
    void signals(const Sim& live, Prepared& plan) {
        const auto& input = live.netUpdates && live.netUpdates->live.enabled ?
                live.netUpdates->live.programs : live.initialPrograms;
        if (plan.liveRoads) {
            plan.traffic.programs.assign(net.tls.begin(), net.tls.end());
            localSignals = bindLocalSignals(live, input);
            if (localSignals) {
                plan.automaticLoops = !live.loops.empty() || !plan.next.loops.empty();
                return;
            }
        }
        require(net.tls.size() == old.tls.size(), "signal set changed");
        require(net.signalLoops.size() == old.signalLoops.size(), "signal detector set changed");
        for (const auto& [name, loop] : old.signalLoops) {
            const auto it = net.signalLoops.find(name);
            require(it != net.signalLoops.end() && lane(loop.lane) == it->second.lane &&
                    loop.pos == it->second.pos && loop.length == it->second.length &&
                    loop.vTypes == it->second.vTypes, "signal detector changed: ", name);
        }
        for (size_t t = 0; t < net.tls.size(); ++t) {
            const auto& a = old.tls[t];
            auto& b = net.tls[t];
            // The live definition may already have been replaced by a
            // client, even under the very same ID. Check the input against
            // the original program before restoring the effective one.
            const SignalProgram& base = input.empty()
                ? static_cast<const SignalProgram&>(a) : input.at(t);
            require(a.id == b.id && sameProgram(base, b) && a.alternatives.size() == b.alternatives.size()
                    && std::equal(a.alternatives.begin(), a.alternatives.end(), b.alternatives.begin(), sameProgram)
                    && a.links.size() == b.links.size(), "signal program or index changed: ", a.id);
            for (size_t i = 0; i < a.links.size(); ++i) {
                std::vector<int> mapped, current(b.links[i]);
                for (int x : a.links[i]) mapped.push_back(movements[x]);
                std::sort(mapped.begin(), mapped.end());
                std::sort(current.begin(), current.end());
                require(mapped == current, "controlled movement changed: ", a.id);
            }
            if (!input.empty() && !sameProgram(a, b)) {
                require(base.type == "static" && a.type == "static",
                        "incompatible live signal program: ", a.id);
                static_cast<SignalProgram&>(b) = a;
            }
        }
    }
    void explicitLanes(const std::string& mapping, std::string* snapshot, Prepared& plan, const NetworkHistory* history) {
        if (mapping.empty()) return;
        std::ifstream in(mapping, std::ios::binary);
        require(bool(in), "cannot open lane mapping");
        std::set<int> seen, touched;
        std::set<int> assigned;
        for (std::string line; std::getline(in, line);) {
            if (snapshot) {
                snapshot->append(line);
                if (!in.eof()) snapshot->push_back('\n');
            }
            std::istringstream row(line);
            std::string a, b, extra;
            if (!(row >> a) || a[0] == '#') continue;
            require((row >> b) && !(row >> extra), "expected two lane IDs");
            int i = sceneId(old.laneIdx, a, "old lane"), j = sceneId(net.laneIdx, b, "new lane");
            const auto& src = old.lanes[i];
            // An unrelated lane override is safe by its verified ID.
            // Never move it to another lane or add mapped traffic to it.
            if (history && a != b) {
                for (const auto* id : {&a, &b}) {
                    require(!history->originalSpeed.count(*id) && !history->originalPermissions.count(*id) &&
                            !history->laneOffsets.count(*id) && !history->originalShape.count(*id),
                            "lane mapping touches an edited lane: ", *id);
                }
            }
            // An editor can give a rebuilt road a new ID. Only a complete
            // mapping from a removed road to a new road with the same
            // directed endpoints may establish that identity.
            if (plan.construction && edges[src.edge] < 0) {
                const int target = net.lanes[j].edge;
                const auto& was = old.edges[src.edge];
                const auto& now = net.edges[target];
                require(src.isNormal() && net.lanes[j].isNormal() && !old.edgeIdx.count(now.id) &&
                        was.from == now.from && was.to == now.to && assigned.insert(target).second,
                        "invalid replacement edge for ", was.id);
                edges[src.edge] = target;
                if (plan.replacements.tellp() > 0) plan.replacements << ',';
                plan.replacements << "{\"from\":" << json(was.id) << ",\"to\":" << json(now.id) << '}';
            }
            require(src.isNormal() && net.lanes[j].isNormal() && edges[src.edge] == net.lanes[j].edge,
                    "lane mapping must stay on one ordinary edge");
            require(seen.insert(i).second, "duplicate lane mapping ", a);
            touched.insert(src.edge);
            if (lanes[i] != j) {
                changed.insert(old.edges[src.edge].to);
                changed.insert(old.edges[src.edge].from);
                identical = false;
            }
            lanes[i] = j;
        }
        require(in.eof() && !in.bad() && !seen.empty(), "empty or unreadable lane mapping");
        for (int e : touched)
            for (int l : old.edges[e].lanes) require(seen.count(l), "incomplete lane mapping on ", old.edges[e].id);
    }

    Correspondence(const Sim& live, Network& n, const std::string& mapping, std::string* snapshot, Prepared& plan)
        : RoadBinding(live.net, n), links(old.links.size(), -1), movements(old.links.size(), -1) {
        require(old.lefthand == net.lefthand && old.usingInternalLanes == net.usingInternalLanes &&
                old.netVersion == net.netVersion, "incompatible network settings");
        identical = old.edges.size() == net.edges.size() && old.links.size() == net.links.size()
                 && old.junctions.size() == net.junctions.size() && old.lanes.size() == net.lanes.size();
        for (const auto& a : old.edges) edges.push_back(lookup(net.edgeIdx, a.id));
        for (const auto& a : old.lanes) lanes.push_back(lookup(net.laneIdx, a.id));
        for (const Junction& a : old.junctions) {
            const int j = lookup(net.junctionIdx, a.id);
            if (j < 0) { changed.insert(a.id); continue; }
            const auto& b = net.junctions[j];
            if (a.type != b.type || a.foes != b.foes || a.response != b.response || a.cont != b.cont ||
                !sameList(a.incLanes, b.incLanes) || !sameList(a.intLanes, b.intLanes)) changed.insert(a.id);
        }
        for (size_t i = 0; i < edges.size(); ++i) {
            const Edge& a = old.edges[i];
            if (edges[i] < 0) { changed.insert(a.from); changed.insert(a.to); continue; }
            const Edge& b = net.edges[edges[i]];
            require(a.func == b.func && (a.internal || (a.from == b.from && a.to == b.to)),
                    "edge ID reused for another road: ", a.id);
            if (a.priority != b.priority || !sameList(a.lanes, b.lanes) || a.from != b.from || a.to != b.to ||
                    a.roundabout != b.roundabout || (a.bidi < 0 ? -1 : edges[a.bidi]) != b.bidi) {
                changed.insert(a.from);
                changed.insert(a.to);
            }
            if ((a.routingType < 0) != (b.routingType < 0) ||
                (a.routingType >= 0 && old.routingTypes[a.routingType] != net.routingTypes[b.routingType])) {
                stable[i] = false;
                identical = false;
            }
        }
        for (const auto& b : net.edges) if (!old.edgeIdx.count(b.id)) {
            changed.insert(b.from);
            changed.insert(b.to);
        }
        for (size_t i = 0; i < lanes.size(); ++i) {
            const Lane& a = old.lanes[i];
            if (lanes[i] < 0) continue;
            const Lane& b = net.lanes[lanes[i]];
            const Edge& e = old.edges[a.edge];
            require(a.internal || edges[a.edge] == b.edge, "lane ID moved between roads: ", a.id);
            if (a.speed != b.speed) {
                stable[a.edge] = false;
                if (a.isNormal() && !isRailway(a.permissions)) speeds.emplace_back(int(i), b.speed);
                else identical = false;
            }
            if (!sameGeometry(a, b) || a.accel != b.accel || a.stopOffset != b.stopOffset ||
                a.stopOffsetClasses != b.stopOffsetClasses || a.changeLeft != b.changeLeft ||
                a.changeRight != b.changeRight || (a.speedLimits < 0) != (b.speedLimits < 0) ||
                (a.speedLimits >= 0 && old.speedLimits[a.speedLimits] != net.speedLimits[b.speedLimits]) ||
                (a.bidi < 0 ? -1 : lanes[a.bidi]) != b.bidi) {
                stable[a.edge] = false;
                identical = false;
            }
            // The lane can be the receiving end of an already granted turn.
            if (a.permissions != b.permissions || a.index != b.index) changed.insert(e.from);
            if (a.permissions != b.permissions || a.index != b.index || a.links.size() != b.links.size()
                    || (a.internal && !sameGeometry(a, b))) changed.insert(e.to);
            for (size_t p = 0; p < a.links.size(); ++p) {
                const auto& x = old.links[a.links[p]];
                if (p >= b.links.size()) continue;
                auto& y = net.links[b.links[p]];
                if (lanes[x.lane] != y.lane || (x.via < 0 ? y.via >= 0 : lanes[x.via] < 0 || lanes[x.via] != y.via)
                    || !sameController(x.tls, y.tls)
                    || std::tie(x.dir, x.offState, x.tlIndex, x.visibility, x.keepClear, x.indirect) !=
                       std::tie(y.dir, y.offState, y.tlIndex, y.visibility, y.keepClear, y.indirect)) {
                    changed.insert(e.to);
                    continue;
                }
                links[a.links[p]] = b.links[p];
                // Losing a permission must not erase a turn that a driver
                // could already have planned (MSLink::updatePermissions).
                if (old.edgeVersionPermissions) y.permissions |= x.permissions;
                y.state = x.state;
                y.lastGreenState = x.lastGreenState;
                y.lastStateChange = x.lastStateChange;
            }
            // netconvert renumbers internal lanes and re-derives right of way when a
            // speed or shape changes. A fixed-time program can still show the same
            // lights if each controlled turn still exists. The junction remains in
            // `changed`, so guardCommitments refuses it while a vehicle may pass.
            for (int ol : a.links) {
                if (links[ol] >= 0) {
                    movements[ol] = links[ol];
                    continue;
                }
                const Link& x = old.links[ol];
                if (x.tls < 0 || a.internal) continue;
                int match = -1, count = 0;
                for (int nl : b.links) {
                    if (net.links[nl].lane == lanes[x.lane] && net.links[nl].dir == x.dir) {
                        match = nl;
                        ++count;
                    }
                }
                if (count != 1) continue;
                movements[ol] = match;
                Link& y = net.links[match];
                if (sameController(x.tls, y.tls) && y.tlIndex == x.tlIndex) {
                    y.state = x.state;
                    y.lastGreenState = x.lastGreenState;
                    y.lastStateChange = x.lastStateChange;
                }
            }
        }
        signals(live, plan);
        explicitLanes(mapping, snapshot, plan, live.netUpdates.get());
        identical = identical && changed.empty();
        for (size_t i = 0; i < old.edges.size(); ++i) {
            const auto& e = old.edges[i];
            if (edges[i] < 0 || changed.count(e.from) || changed.count(e.to)) stable[i] = false;
            if (edges[i] >= 0 && !stable[i]) retainedRoadsStable = false;
        }
    }
};

// Query-only clients can own private routes without enabling any devices.
// The same guarantees apply to their next search at the same simulated time.
void checkRoutingScope(const Sim& s, const Correspondence& m) {
    require(m.retainedRoadsStable, "routing requires unchanged surviving roads and junctions");
    require(!s.rtTurnTT && !s.rtTurnCount && s.opt.weightsSeparateTurns == 0. && !s.opt.bikeSpeeds,
            "turn or bicycle routing weights");
    // SUMO's random multiplier uses the numeric edge index. Priority
    // normalization uses the range of the whole network.
    require(s.opt.weightsRandomFactor == 1. && s.opt.weightsPriorityFactor == 0.,
            "randomized or priority-based routing weights");
}

void checkScope(const Sim& s, const Correspondence& m, bool liveRoads) {
    const Network& net = m.net;
    require((s.persons.empty() || liveRoads) && s.triggeredWaiting.empty(),
            "persons, containers or triggered departures");
    if (!s.persons.empty()) require(s.imPrefFactor.empty(), "intermodal routing preferences");
    require(!s.railActive && s.railSignals.empty() && s.driveWays.empty(), "railway reservations");
    require(s.parkingAreas.empty(), "parking facilities");
    for (int v : s.transfer)
        require(s.veh.at(v).status == VehStatus::TELEPORTING && !s.veh[v].jumping,
                "parking or jump in progress: ", s.veh[v].id);
    require(!s.edFile, "native edge interval measurements");
    require(!s.hasRerouters() && s.tazs.empty() && s.loadedWeights.empty() &&
            s.preferenceLines.empty() && !s.sceneHasSpeedSigns, "rerouters, external weights, zones or signs");
    if (liveRoads) {
        require(!s.rtTurnTT && !s.rtTurnCount && !s.opt.bikeSpeeds && s.opt.weightsSeparateTurns == 0.,
                "turn or bicycle routing weights");
        require(s.opt.weightsPriorityFactor == 0., "network-wide priority routing weights");
    } else {
        require(!s.netUpdates || !s.netUpdates->live.enabled, "continue live road work with the live policy");
        if (s.rtActive || s.rtAdapt) checkRoutingScope(s, m);
    }
    // Flow templates are expanded into pending vehicles at load (generateFlows)
    // and never read again; those vehicles are remapped like any other.
    for (auto graph : {&s.net, &net}) {
        for (const auto& tls : graph->tls)
            require(tls.type == "static" || tls.type == "actuated" || tls.type == "delay_based",
                "unsupported signal ", tls.id);
        for (const auto& e : graph->edges) {
            require((liveRoads || (!e.isWalkingArea() && !e.isCrossing())) && e.bidi < 0,
                    "pedestrian or bidirectional edge ", e.id);
            require(e.lanes.size() <= MAX_LANES, "too many lanes on ", e.id);
        }
        for (const auto& l : graph->lanes)
            require(l.bidi < 0 && !isRailway(l.permissions), "railway or bidirectional lane ", l.id);
    }
}

// An E1 passage belongs to the detector, not a numeric lane slot. Preserve
// both its counters and the live file handle. Stage just the new indices.
// SaveTLSProgram uses the same signal slots checked by Correspondence::signals.
void preserveMeasurements(const Sim& live, Prepared& plan, const Correspondence& m) {
    // Output membership is fixed when the episode opens, even for the
    // default selection. Keep ordered duplicates but never count a lane
    // twice. Only the two index-based vectors are exchanged at commit.
    auto& pending = plan.next.sensors.means;
    pending.reserve(live.sensors.means.size());
    for (const auto& report : live.sensors.means) {
        auto& staged = pending.emplace_back();
        staged.edges.reserve(report.edges.size());
        staged.sums.resize(m.net.lanes.size());
        for (int edge : report.edges) {
            require(m.stable.at(edge), "changed interval measurements on edge ", m.old.edges.at(edge).id);
            staged.edges.push_back(m.edges[edge]);
            for (int lane : m.old.edges[edge].lanes)
                staged.sums.at(m.lanes[lane]) = report.sums.at(lane);
        }
    }
    if (live.sensors.loops.empty()) return;
    auto& reverse = plan.next.sensors.loopsByLane;
    reverse.resize(m.net.lanes.size());
    plan.sensorLanes.reserve(live.sensors.loops.size());
    for (size_t i = 0; i < live.sensors.loops.size(); ++i) {
        const auto& loop = live.sensors.loops[i];
        const int target = m.lanes.at(loop.lane);
        const auto& a = m.old.lanes.at(loop.lane);
        require(target >= 0 && m.stable.at(a.edge) && a.id == m.net.lanes[target].id,
                "changed induction loop lane at ", loop.id);
        plan.sensorLanes.push_back(target);
        reverse[target].push_back(int(i));
    }
}

// Variable subscriptions resolve by string ID on each step. Keep them in
// the live client, including those with a future start. Never silently
// redirect a subscriber to another lane after a merge.
void checkSubscriptions(const Sim& live, const Sim& next, const Correspondence& m) {
    for (const auto& sub : live.client.subscriptions) {
        if (sub.id.empty() && std::all_of(sub.vars.begin(), sub.vars.end(), [](int var) {
                return var == tc::TRACI_ID_LIST || var == tc::ID_COUNT;
            })) continue;
        switch (sub.domain) {
            case tc::CMD_GET_LANE_VARIABLE: {
                const int old = m.old.laneIdx.at(sub.id);
                const auto& a = m.old.lanes[old];
                const int j = m.lanes[old];
                require(j >= 0 && m.net.lanes[j].id == sub.id && a.index == m.net.lanes[j].index &&
                        m.edges[a.edge] == m.net.lanes[j].edge && (!a.internal || m.stable[a.edge]),
                        "changed subscribed lane ", sub.id);
                break;
            }
            case tc::CMD_GET_EDGE_VARIABLE: {
                const int i = m.old.edgeIdx.at(sub.id);
                require(m.edges[i] >= 0 && m.net.edges[m.edges[i]].id == sub.id &&
                        (!m.old.edges[i].internal || m.stable[i]),
                        "changed subscribed edge ", sub.id);
                break;
            }
            case tc::CMD_GET_ROUTE_VARIABLE:
                require(next.routeIdx.count(sub.id), "retired subscribed route ", sub.id);
                break;
            case tc::CMD_GET_TL_VARIABLE:
                require(next.net.tlsIdx.count(sub.id), "removed subscribed signal ", sub.id);
                break;
            case tc::CMD_GET_SIM_VARIABLE:
            case tc::CMD_GET_VEHICLE_VARIABLE:
            case tc::CMD_GET_INDUCTIONLOOP_VARIABLE:
                break;
            default:
                throw std::runtime_error("unsupported subscription during network replacement");
        }
    }
}

// Roadside stops come from the original additional files, not the new net.
// Keep facility indices and occupancy in their original order. Lane indices
// can change even on an untouched platform when an earlier edge is removed.
void preserveRoadStops(const Sim& live, Sim& next, const Correspondence& m, bool work) {
    if (live.busStops.empty()) return;
    next.busStops = live.busStops;
    next.stopsForbidOvertaking = live.stopsForbidOvertaking;
    next.namedStops = live.namedStops;
    next.busStopIdx = live.busStopIdx;
    for (size_t i = 0; i < next.busStops.size(); ++i) {
        auto& stop = next.busStops[i];
        require(stop.category == 'B' && (work || (stop.accesses.empty() && stop.numWaitingPersons == 0)) &&
                stop.lastParking < 0, "unsupported roadside stop ", stop.id);
        const int lane = m.lane(stop.lane);
        const auto& old = m.old.lanes.at(stop.lane);
        const auto& now = m.net.lanes.at(lane);
        require(old.isNormal() && now.isNormal() && old.id == now.id && old.index == now.index &&
                m.edge(old.edge) == now.edge && sameGeometry(old, now) && old.permissions == now.permissions,
                "changed platform lane at stop ", stop.id);
        for (auto& access : stop.accesses) {
            const auto& prior = m.old.lanes.at(access.lane);
            const int mapped = m.lane(access.lane);
            const auto& path = m.net.lanes.at(mapped);
            // checkAccess uses the first lane's shape for the transfer
            // itself. Pin that anchor as well as the declared access lane.
            const int a = m.old.edges.at(prior.edge).lanes.at(0);
            const int b = m.net.edges.at(path.edge).lanes.at(0);
            require(prior.isNormal() && path.isNormal() && prior.id == path.id &&
                    m.edge(prior.edge) == path.edge && prior.index == path.index &&
                    sameGeometry(prior, path) && prior.permissions == path.permissions &&
                    path.allows(VC_PEDESTRIAN) && m.lane(a) == b &&
                    m.old.lanes[a].id == m.net.lanes[b].id && sameGeometry(m.old.lanes[a], m.net.lanes[b]),
                    "changed pedestrian access at stop ", stop.id);
            access.lane = mapped;
        }
        for (const auto& occupied : stop.endPositions) {
            const int v = occupied.first;
            const auto& x = live.veh.at(v);
            require(x.status == VehStatus::RUNNING && live.kin.at(v).lane == stop.lane &&
                    !x.stops.empty() && x.stops.front().busStop == int(i) && x.stops.front().reached &&
                    !x.stops.front().parking, "unresolved occupancy at stop ", stop.id);
        }
        stop.lane = lane;
    }
}

// TLAREA is stored on the simulation, outside Network. A change to only
// an area must be checked even when the graph qualifies for a fast path.
void preserveSignalAreas(const Sim& live, Sim& next, const Correspondence& m) {
    require(live.signalAreas.size() == next.signalAreas.size(), "custom signal area count changed");
    for (const auto& [id, detector] : live.signalAreas) {
        auto it = next.signalAreas.find(id);
        require(it != next.signalAreas.end(), "lost signal area ", id);
        const auto& a = detector.view;
        auto& b = it->second;
        require(m.lane(a.lane) == b.view.lane && (m.identical || m.stable.at(live.net.lanes[a.lane].edge)) &&
                a.length == b.view.length && a.segments.at(0).second == b.view.segments.at(0).second &&
                detector.haltTime == b.haltTime && detector.haltSpeed == b.haltSpeed &&
                detector.jamGap == b.jamGap && detector.types == b.types, "changed signal area ", id);
        if (!m.identical) {
            b.view.occupants = a.occupants;
            b.halted = detector.halted;
        }
    }
}

// initTLS has already built candidate-local detector names, slots, approach
// lanes and phase membership. A change at the first controller can renumber
// every loop in the city. Carry only the clock and matching observations.
void rebindLocalSignals(const Sim& live, Sim& next, Correspondence& m, std::vector<int>& fresh) {
    m.loopTargets.assign(live.loops.size(), -1);
    for (size_t t = 0; t < next.tlsRT.size(); ++t) {
        auto& b = next.tlsRT[t];
        const int source = m.signalSources[t];
        if (source < 0) {
            for (const auto& y : b.loops) fresh.push_back(y.loop);
            next.setTLSignals(int(t));  // a retimed static program may reuse a physical link
            continue;  // initTLS set this new program's phase at the current time
        }
        const auto& a = live.tlsRT.at(source);
        if (!a.actuated) {
            b = a;
            next.setTLSignals(int(t));
            continue;
        }
        b.step = a.step;
        b.lastSwitch = a.lastSwitch;
        b.lastEnd = a.lastEnd;
        b.nextSwitch = a.nextSwitch;
        b.switchAdjustment = a.switchAdjustment;
        b.lastTrySwitchTime = a.lastTrySwitchTime;
        b.forced = a.forced;
        next.setTLSignals(int(t));
        for (auto& y : b.loops) {
            // A short approach may have its detector on a predecessor.
            // Check both the intended approach and the physical location.
            const auto x = std::find_if(a.loops.begin(), a.loops.end(), [&](const auto& item) {
                return m.lanes.at(item.lane) == y.lane &&
                       m.old.lanes[item.lane].id == m.net.lanes[y.lane].id;
            });
            auto& detector = next.loops.at(y.loop);
            if (x != a.loops.end()) {
                // Green service belongs to the approach and its phases.
                // Moving the loop only invalidates the physical readings.
                if (x->servedPhase == y.servedPhase) y.lastGreenTime = x->lastGreenTime;
                const auto& before = live.loops.at(x->loop);
                const auto& from = m.old.lanes.at(before.lane);
                const auto& to = m.net.lanes.at(detector.lane);
                if (m.lanes.at(before.lane) == detector.lane && from.id == to.id && sameGeometry(from, to) &&
                        before.pos == detector.pos && before.endPos == detector.endPos && before.vTypes == detector.vTypes) {
                    detector.onDet = before.onDet;
                    detector.lastLeaveTime = before.lastLeaveTime;
                    m.loopTargets.at(x->loop) = y.loop;
                    continue;
                }
            }
            fresh.push_back(y.loop);
        }
    }
}

// Removal is a departure from an old sensor, never a through passage.
// Newly placed loops can already be underneath a car at publication.
void refreshLoopOccupancy(Prepared& plan, const std::vector<int>& fresh) {
    auto& s = plan.next;
    const double now = STEPS2TIME(s.now);
    if (!plan.evacuate.empty()) {
        for (auto& loop : s.loops) {
            auto end = std::remove_if(loop.onDet.begin(), loop.onDet.end(),
                    [&](const auto& entry) { return plan.evacuate.count(entry.first); });
            if (end != loop.onDet.end()) {
                loop.onDet.erase(end, loop.onDet.end());
                loop.lastLeaveTime = now;
            }
        }
    }
    for (int index : fresh) {
        auto& loop = s.loops.at(index);
        const int lane = loop.lane;
        for (int v : s.lanes[lane].vehs) occupyEditedLoop(s, index, v);
        for (int v : s.lanes[lane].partials) occupyEditedLoop(s, index, v);
    }
}

// Recreate detector placement on the candidate before transferring history.
// A changed approach can move a loop upstream even with identical TLS XML.
void preserveSignals(const Sim& live, Sim& next, const Correspondence& m) {
    require(live.loops.size() == next.loops.size(), "actuated detector count changed");
    for (size_t i = 0; i < live.loops.size(); ++i) {
        const auto& a = live.loops[i];
        auto& b = next.loops[i];
        require(m.lane(a.lane) == b.lane && sameGeometry(live.net.lanes[a.lane], next.net.lanes[b.lane]) &&
                live.net.lanes[a.lane].id == next.net.lanes[b.lane].id &&
                a.pos == b.pos && a.endPos == b.endPos && a.vTypes == b.vTypes,
                "actuated detector moved on ", live.net.lanes[a.lane].id);
        b.onDet = a.onDet;
        b.lastLeaveTime = a.lastLeaveTime;
    }
    for (size_t t = 0; t < live.tlsRT.size(); ++t) {
        const auto& a = live.tlsRT[t];
        auto& b = next.tlsRT[t];
        const auto& id = live.net.tls[t].id;
        require(a.actuated == b.actuated && a.loops.size() == b.loops.size() &&
                a.loopsForPhase == b.loopsForPhase && a.detectors == b.detectors,
                "actuated signal inputs changed: ", id);
        for (size_t j = 0; j < a.loops.size(); ++j) {
            const auto& x = a.loops[j];
            const auto& y = b.loops[j];
            require(x.loop == y.loop && m.lane(x.lane) == y.lane && x.servedPhase == y.servedPhase &&
                    x.maxGap == y.maxGap && x.jamThreshold == y.jamThreshold,
                    "actuated phase detector changed: ", id);
        }
        b = a;
        for (auto& info : b.loops) info.lane = m.lane(info.lane);
    }
    require(live.arrivalLoops.size() == next.arrivalLoops.size(), "arrival detector count changed");
    for (const auto& [index, ids] : live.arrivalLoops) {
        require(next.arrivalLoops.count(index), "arrival detector binding changed");
        next.arrivalLoops[index] = ids;
    }
    require(live.delaySignals.size() == next.delaySignals.size(), "delay-based controller count changed");
    for (const auto& [t, signal] : live.delaySignals) {
        auto& staged = next.delaySignals.at(t);
        const std::string& id = live.net.tls.at(t).id;
        require(staged.areas.size() == signal.areas.size(), "delay detector count changed: ", id);
        for (size_t i = 0; i < signal.areas.size(); ++i) {
            const auto& a = signal.areas[i];
            auto& b = staged.areas[i];
            require(m.lane(a.lane) == b.lane && a.length == b.length && a.indices == b.indices &&
                    a.segments.size() == b.segments.size(), "delay detector moved: ", id);
            for (size_t j = 0; j < a.segments.size(); ++j) {
                const auto& [l, distance] = a.segments[j];
                const auto& [target, offset] = b.segments[j];
                require(m.lane(l) == target && live.net.lanes[l].id == next.net.lanes[target].id &&
                        sameGeometry(live.net.lanes[l], next.net.lanes[target]) && offset == distance,
                        "delay detector path changed: ", id);
            }
            b.occupants = a.occupants;
        }
    }
    for (const auto& entry : live.client.inactivePrograms)
        require(!entry.second.runtime.actuated, "inactive actuated signal program");
}

const std::string& junction(const Network& n, int lane) {
    return n.edges[n.lanes[lane].edge].to;
}

// A request to pass can be registered far before the point of no
// return. Only a surviving, unsignalized turn on the current approach
// may be replanned. Leave an additional step of travel and a standstill
// gap beyond normal braking distance on both geometries.
bool canReplanApproach(const Sim& s, const Correspondence& m, int v, const Link& turn) {
    const auto& k = s.kin[v];
    if (turn.tls >= 0 || s.isInternal(k.lane) || s.actionStepLength(v) != DELTA_T ||
            k.lane != s.net.normalPredecessorLane(turn.laneBefore)) return false;
    const int from = m.lanes.at(k.lane), to = m.lanes.at(turn.lane);
    if (from < 0 || to < 0) return false;
    const auto& oldLane = s.net.lanes[k.lane];
    const auto& nextLane = m.net.lanes[from];
    const auto vc = s.veh[v].vclass;
    if (!nextLane.allows(vc) || !m.net.lanes[to].allows(vc)) return false;
    const double required = s.cfBrakeGap(v, k.speed) + SPEED2DIST(k.speed) + s.vt(v).minGap;
    if (!(std::min(oldLane.length, nextLane.length) * (1 - k.pos / oldLane.length) > required)) return false;
    for (int i : nextLane.links) {
        const auto& next = m.net.links[i];
        if (next.lane == to && next.tls < 0 && (next.via < 0 || m.net.lanes[next.via].allows(vc))) return true;
    }
    return false;
}

// A driver can already have registered at the next junction while still
// crossing the previous one. Count the unentered approach only when it
// survives and is long enough on both maps. A registration is made before
// motion, so subtract the distance already driven during that step.
bool canStopOnNextApproach(const Sim& s, const Correspondence& m, const Approach& a, const Link& link) {
    const auto& k = s.kin[a.veh];
    const int incoming = s.net.normalPredecessorLane(link.laneBefore);
    const auto& lane = s.net.lanes.at(incoming);
    if (s.routeEdge(a.veh, 1) != lane.edge || s.curEdge(a.veh) == lane.edge ||
            junction(s.net, k.lane) == junction(s.net, incoming) || s.actionStepLength(a.veh) != DELTA_T)
        return false;
    const int next = m.lanes.at(incoming);
    if (next < 0 || m.net.lanes[next].id != lane.id) return false;
    const double margin = s.cfBrakeGap(a.veh, k.speed) + SPEED2DIST(k.speed) + s.vt(a.veh).minGap;
    return std::min(lane.length, m.net.lanes[next].length) > margin &&
           a.dist - std::max(0., s.veh[a.veh].lastStepDist) > margin;
}

void guardCommitments(const Sim& s, const Correspondence& m, Prepared& plan) {
    for (size_t i = 0; i < s.approaching.size(); ++i) {
        const auto& id = junction(s.net, s.net.links[i].laneBefore);
        if (!m.changed.count(id)) continue;
        for (const auto& a : s.approaching[i]) {
            if (!a.willPass || s.veh[a.veh].status != VehStatus::RUNNING) continue;
            if (plan.liveRoads) {
                const auto& k = s.kin[a.veh];
                if ((s.isInternal(k.lane) || s.net.lanes[k.lane].length - k.pos < s.cfBrakeGap(a.veh, k.speed)) &&
                        !canStopOnNextApproach(s, m, a, s.net.links[i]))
                    plan.evacuate.insert(a.veh);
                ++plan.counts.replannedApproaches;
                continue;
            }
            require(plan.construction && canReplanApproach(s, m, a.veh, s.net.links[i]),
                    "committed junction ", id);
            ++plan.counts.replannedApproaches;
        }
    }
    for (int v : s.running) {
        const Kin& k = s.kin[v];
        auto protect = [&](int l) {
            if (plan.liveRoads && s.net.lanes[l].internal && m.changed.count(junction(s.net, l))) {
                plan.evacuate.insert(v);
                return;
            }
            if (s.net.lanes[l].internal)
                require(!m.changed.count(junction(s.net, l)), "occupied internal movement ", s.net.lanes[l].id);
        };
        protect(k.lane);
        for (int l : k.further) protect(l);
        const auto& id = junction(s.net, k.lane);
        if (!m.changed.count(id)) continue;
        const Lane& lane = s.net.lanes[k.lane];
        if (plan.liveRoads && lane.length - k.pos < s.cfBrakeGap(v, k.speed) && s.routeEdge(v, 1) >= 0) {
            plan.evacuate.insert(v);
            continue;
        }
        require(lane.length - k.pos >= s.cfBrakeGap(v, k.speed) || s.routeEdge(v, 1) < 0,
                "cannot brake before changed junction ", id);
    }
}

// Preserve the visited prefix and every surviving waypoint. Stop
// occurrences are remapped here, then again when inserting detour edges.
// No change reaches the live graph unless the full route is connected.
void removeAhead(Prepared& plan, const Correspondence& m, int v) {
    auto& x = plan.next.veh.at(v);
    require(x.status == VehStatus::PENDING || x.status == VehStatus::RUNNING,
            "cannot change the route of a transferred vehicle ", x.id);
    auto& route = plan.next.routes.at(x.route);
    auto& removed = plan.removedAhead[v];
    std::vector<int> index(route.size(), -1);
    size_t kept = 0;
    for (size_t i = 0; i < route.size(); ++i) {
        const int old = route[i];
        const int mapped = m.edges.at(old);
        if (mapped < 0) {
            require(int(i) > x.routeIdx && i + 1 < route.size() && !m.old.edges[old].internal,
                    "removed edge is current, visited or the destination: ", m.old.edges[old].id);
            require(std::find(x.exr().via.begin(), x.exr().via.end(), old) == x.exr().via.end(),
                    "removed edge is a required via: ", m.old.edges[old].id);
            removed.push_back(old);
        } else {
            index[i] = int(kept);
            route[kept++] = mapped;
        }
    }
    for (auto& stop : x.stops) {
        require(index.at(stop.routeIdx) >= 0, "removed edge is a required stop for ", x.id);
        stop.routeIdx = index[stop.routeIdx];
    }
    route.resize(kept);
}

// Only a finished vehicle's own implicit route can be retired. Named
// routes may still receive a TraCI departure. Keep route slots stable
// for checkpoints even when construction forces a private detour.
void remapRoutes(const Sim& live, Prepared& plan, const Correspondence& m) {
    Sim& s = plan.next;
    s.routeIdx = live.routeIdx;
    s.routes = live.routes;
    std::vector<bool> needed(s.routes.size());
    std::vector<int> owner(s.routes.size(), -1);
    const bool removal = plan.construction && std::find(m.edges.begin(), m.edges.end(), -1) != m.edges.end();
    constexpr int unclaimed = -1, shared = -2;
    std::vector<int> privateOwner(removal ? s.routes.size() : 0, unclaimed);
    for (size_t i = 0; i < live.veh.size(); ++i) {
        const Veh& v = live.veh[i];
        if (removal) {
            int& slot = privateOwner.at(v.route);
            slot = slot == unclaimed ? int(i) : shared;
        }
        const bool finished = v.status == VehStatus::ARRIVED || v.status == VehStatus::REMOVED;
        if (finished) owner.at(v.route) = int(i);
        else needed.at(v.route) = true;
    }
    for (const auto& [name, r] : live.routeIdx) {
        if (owner.at(r) < 0 || name != "!" + live.veh[owner[r]].id) needed[r] = true;
        if (removal && privateOwner.at(r) >= 0 && name != "!" + live.veh[privateOwner[r]].id)
            privateOwner[r] = shared;
    }
    // A client can assign this route even if nobody is using it now.
    // The template holds lane/edge names and an unchanged route slot.
    // Keep all lane choices: an edge stop picks the first permitted lane
    // for the future vehicle's class when the client assigns the route.
    for (const auto& [slot, stops] : live.routeStops) {
        needed.at(slot) = true;
        for (const auto& fields : stops)
            require(fields.at(2) != "unsupported", "unsupported stop template on route ", fields.at(1));
        for (int edge : live.routes.at(slot))
            require(m.stable.at(edge), "changed stop template route at ", m.old.edges.at(edge).id);
    }
    for (size_t r = 0; r < s.routes.size(); ++r) {
        auto& route = s.routes[r];
        const bool mayRetire = !needed[r] && owner[r] >= 0;
        const bool affected = (removal || mayRetire) &&
                std::any_of(route.begin(), route.end(), [&](int e) { return m.edges.at(e) < 0; });
        const bool obsolete = mayRetire && affected;
        if (!obsolete && affected && removal && privateOwner[r] >= 0) {
            removeAhead(plan, m, privateOwner[r]);
            continue;
        }
        if (!obsolete) {
            for (int& edge : route) edge = m.edge(edge);
            continue;
        }
        const std::string id = "!" + live.veh[owner[r]].id;
        const auto it = s.routeIdx.find(id);
        require(it != s.routeIdx.end() && it->second == int(r), "cannot retire a shared route ", id);
        if (plan.retired.tellp() > 0) plan.retired << ',';
        plan.retired << "{\"id\":" << json(id) << ",\"edges\":[";
        for (size_t j = 0; j < route.size(); ++j)
            plan.retired << (j ? "," : "") << json(live.net.edges.at(route[j]).id);
        plan.retired << "]}";
        s.routeIdx.erase(it);
        route.clear();
    }
}

// A lane preference is simulation state. Recomputing it mid-edge can
// redraw a tie or forget the queue visible on entering an internal lane.
// Rebind only when the full remaining route and the complete saved view
// still refer to unchanged roads. A route repair invalidates it again.
bool rebindLaneChoices(const Sim& live, const Correspondence& m, int v, Veh& x) {
    if (x.bestLanes.empty() || x.status != VehStatus::RUNNING) return false;
    // A live repair may have removed the driven prefix or allocated a
    // private candidate slot. Only the old slot indexes the old graph.
    const auto& before = live.veh.at(v);
    const auto& route = live.routes.at(before.route);
    for (size_t i = before.routeIdx; i < route.size(); ++i) if (!m.stable.at(route[i])) return false;
    auto stableLane = [&](int l) {
        return l < 0 || (m.lanes.at(l) >= 0 && m.stable.at(m.old.lanes[l].edge));
    };
    if (!stableLane(live.kin[v].lane) || !stableLane(x.lastBestLanesInternalLane) ||
            (x.lastBestLanesEdge >= 0 && !m.stable.at(x.lastBestLanesEdge))) return false;
    for (const auto& level : x.bestLanes) for (const auto& q : level) {
        if (!stableLane(q.lane) || !std::all_of(q.bestContinuations.begin(), q.bestContinuations.end(), stableLane))
            return false;
    }
    if (x.lastBestLanesEdge >= 0) x.lastBestLanesEdge = m.edges[x.lastBestLanesEdge];
    if (x.lastBestLanesInternalLane >= 0) x.lastBestLanesInternalLane = m.lanes[x.lastBestLanesInternalLane];
    for (auto& level : x.bestLanes) for (auto& q : level) {
        if (q.lane >= 0) q.lane = m.lanes[q.lane];
        for (int& l : q.bestContinuations) if (l >= 0) l = m.lanes[l];
    }
    return true;
}

// A uniform horizontal translation preserves every longitudinal offset.
// In particular, it keeps the clock and virtual lane of a teleport, even
// if its last failed re-entry was on a different lane of the same road.
bool translatedLane(const Sim& live, const Correspondence& m, int old, int target, double limit) {
    const auto& a = m.old.lanes.at(old);
    const auto& b = m.net.lanes.at(target);
    if (!a.isNormal() || !b.isNormal() || a.index != b.index || a.length != b.length ||
            a.speed != b.speed || a.width != b.width || a.z != b.z ||
            a.shape.empty() || a.shape.size() != b.shape.size() || !live.laneLoops.at(old).empty()) return false;
    const auto& edge = m.old.edges[a.edge];
    if (m.changed.count(edge.from) || m.changed.count(edge.to)) return false;
    constexpr double tolerance = 1e-6;  // metres
    if (!(a.shape.front().distanceTo2D(b.shape.front()) <= limit + tolerance)) return false;
    const auto shift = b.shape.front() - a.shape.front();
    for (size_t i = 1; i < a.shape.size(); ++i)
        if (!((a.shape[i] + shift).distanceTo2D(b.shape[i]) <= tolerance)) return false;
    return true;
}

struct JourneyProjection {
    int departure = -1;
    std::optional<int> firstBroken;
    bool translated = false;
    bool rebuildTail = false;
    bool cannotBrake = false;
    std::exception_ptr error;
};

// A TraCI trip owns a mutable route slot. This alone installs a control
// block, even if the client has never influenced speed or lane selection.
bool privateRouteOnly(const VehicleControl& c) {
    const VehicleControl defaults;
    return c.privateRoute && !c.privateStopFields && c.privateType == defaults.privateType &&
           c.parameters.empty() && c.color == defaults.color &&
           c.speedMode == defaults.speedMode && c.laneMode == defaults.laneMode &&
           c.speedBegin == defaults.speedBegin && c.speedEnd == defaults.speedEnd &&
           c.speedFrom == defaults.speedFrom && c.speedTo == defaults.speedTo &&
           c.laneEnd == defaults.laneEnd && c.targetLane == defaults.targetLane;
}

// Only the current slot of the isolated candidate is writable here.
// Counters, lane queues and route repairs belong to the ordered pass.
void remapVehicle(const Sim& live, Prepared& plan, const Correspondence& m, int v, double limit,
                  JourneyProjection& projection) {
    Sim& s = plan.next;
    Veh& x = s.veh[v];
    Kin& k = s.kin[v];
    const bool active = x.status == VehStatus::RUNNING;
    const bool pending = x.status == VehStatus::PENDING;
    const bool transferring = x.status == VehStatus::TELEPORTING;
    const auto& extra = x.exr();
    if (const auto* control = x.control()) {
        require(privateRouteOnly(*control), "unsupported vehicle control ", x.id);
        if (!plan.liveRoads && !live.rtActive && !live.rtAdapt) checkRoutingScope(live, m);
    }
    require(k.shadowLane < 0 && k.shadowFurther.empty() && !x.lc.isChangingLanes() && !x.departTriggered && !x.jumpPending &&
            extra.jumpEdge < 0 && extra.dwOldRoute.empty() && extra.fullRoute < 0 &&
            extra.arrivalIdx < 0 && (extra.replacedRoutes.empty() || m.retainedRoadsStable),
            "unsupported vehicle state ", x.id);
    require(!(x.vclass & VC_RAIL_CLASSES) && s.actionStepLength(v) == DELTA_T, "rail or long action step ", x.id);
    if (x.extra.p) {
        for (int& via : x.ex().via) via = m.edge(via);
        // Vehroute output can still name a previously driven alternative.
        // Rebind every occurrence, leaving its position, time and reason intact.
        for (auto& replaced : x.ex().replacedRoutes)
            for (int& edge : replaced.edges) edge = m.edge(edge);
        for (auto& stop : x.ex().stopLog) {
            const int l = m.lane(stop.lane);
            require(l >= 0 && m.old.lanes[stop.lane].id == m.net.lanes[l].id,
                    "cannot relabel completed stop ", x.id);
            stop.lane = l;
        }
    }
    for (Stop& stop : x.stops) {
        require(!stop.collision, "vehicle stopping after collision ", x.id);
        require(stop.lane >= 0 && !stop.parking && !stop.triggered && !stop.containerTriggered &&
                stop.jump < 0 && stop.parkingArea < 0,
                "active or complex stop ", x.id);
        const int l = m.lane(stop.lane);
        if (stop.busStop >= 0)
            require(s.busStops.at(stop.busStop).lane == l, "stop lost its platform ", x.id);
        if (stop.reached)
            require(active && k.lane == stop.lane && m.old.lanes[stop.lane].id == m.net.lanes[l].id,
                    "cannot relocate active stop ", x.id);
        require(sameGeometry(m.old.lanes[stop.lane], m.net.lanes[l]) && m.net.lanes[l].allows(x.vclass) &&
                m.net.lanes[l].edge == s.routes.at(x.route).at(stop.routeIdx), "affected stop ", x.id);
        stop.lane = l;
    }
    x.oldLane = x.jcPassed = -1;
    x.enteredNormal.clear();
    // removeApproaches walks this reverse index, including a client
    // removal before the next step. The one-step clock guarantees a new
    // movement plan before execution. Invalidate any altered junction.
    if (active) {
        for (auto& item : x.lf) item.link = m.previousLink(item.link);
    } else {
        x.lf.clear();
        x.nextDriveItem = 0;
    }
    if (!rebindLaneChoices(live, m, v, x)) {
        x.bestLanes.clear();
        x.lastBestLanesEdge = x.lastBestLanesInternalLane = -1;
        x.currentLaneInBestLanes = 0;
    }
    x.haveStoppedFor = m.previousLink(x.haveStoppedFor);
    x.actionHaveStoppedFor = m.previousLink(x.actionHaveStoppedFor);
    // A teleport can re-enter on a sibling lane and keep the detector
    // reminders of the virtual lane until it exits. Never erase that alias.
    bool translated = false;
    auto reminder = [&](int old) {
        if (old < 0) return old;
        const int lane = m.lane(old);
        const auto& a = m.old.lanes[old];
        const auto& b = m.net.lanes[lane];
        require(a.id == b.id && a.permissions == b.permissions,
                "changed transfer or detector lane ", a.id);
        if (plan.automaticLoops) {
            // Virtual transfers and lane aliases own their original
            // reminders, even when the vehicle has no current body here.
            const auto& before = live.laneLoops.at(old);
            const auto& after = s.laneLoops.at(lane);
            require(before.size() == after.size(), "changed transfer detector set ", a.id);
            for (int loop : before)
                require(std::find(after.begin(), after.end(), m.loopTargets.at(loop)) != after.end(),
                        "changed transfer detector input ", a.id);
        }
        if (!sameGeometry(a, b)) {
            require(plan.construction && translatedLane(live, m, old, lane, limit),
                    "changed transfer or detector lane ", a.id);
            translated = true;
        }
        return lane;
    };
    x.teleportLoopLane = reminder(x.teleportLoopLane);
    x.aliasLane = reminder(x.aliasLane);
    x.aliasLoopLane = reminder(x.aliasLoopLane);
    for (int& l : x.noRem) l = m.lane(l);
    if (x.departNetworkLane >= 0) {
        const int origin = x.departNetworkLane;
        const auto& id = m.old.lanes[origin].id;
        x.departNetworkLane = lookup(m.net.laneIdx, id);
        if (x.departNetworkLane < 0 && (active || transferring)) projection.departure = origin;
    }
    if (plan.liveRoads && transferring && k.lane < 0) {
        require(plan.traffic.trips.at(v).offRoad, "missing displaced vehicle ", x.id);
        return;
    }
    if (transferring) {
        // transferAdd installs reminders on the first lane of this edge.
        // A failed freeInsertion can leave k.lane on a different lane of
        // that same edge. Preserve both identities and the original clock.
        k.lane = reminder(k.lane);
        projection.translated = translated;
        require(k.lane >= 0 && x.teleportLoopLane >= 0 && k.further.empty() &&
                m.net.lanes[k.lane].edge == s.curEdge(v) &&
                m.net.lanes[x.teleportLoopLane].edge == s.curEdge(v), "unresolved vehicle transfer ", x.id);
        // The staged suffix contains only its anchors until the ordered
        // live repair pass after all vehicles have been remapped.
        if (plan.liveRoads && (plan.waiting.count(v) ||
                std::binary_search(plan.changedJourneys.begin(), plan.changedJourneys.end(), v))) return;
        const auto& route = s.routes.at(x.route);
        for (size_t i = x.routeIdx; i + 1 < route.size(); ++i)
            require(m.net.allowedLanes(route[i], route[i + 1], x.vclass) != nullptr,
                    "disconnected transfer ", x.id);
    } else if (!active) {
        k.lane = -1;
        k.further.clear();
    }
    if (active) projection.translated = translated;
    if (!active && !pending && !transferring) return;
    if (plan.liveRoads && pending && plan.traffic.trips.count(v)) return;
    auto ordinal = [&](int old, int i) {
        int l = m.lane(m.old.edges[old].lanes.at(i));
        require(m.net.lanes[l].allows(x.vclass), "requested lane excludes ", x.id);
        return m.net.lanes[l].index;
    };
    if (pending && x.departLane >= 0) x.departLane = ordinal(live.curEdge(v), x.departLane);
    if (x.arrivalLaneMode == AL_GIVEN) {
        // Copy-on-write may have allocated a route only on the candidate.
        const auto& previous = live.routes.at(live.veh.at(v).route);
        require(!previous.empty(), "unresolved arrival lane for ", x.id);
        x.arrivalLane = ordinal(previous.back(), x.arrivalLane);
    }
    s.resolveArrival(v);
    if (!active) return;
    const Lane& before = m.old.lanes[k.lane];
    k.lane = m.lane(k.lane);
    const Lane& after = m.net.lanes[k.lane];
    require(after.allows(x.vclass), "occupied lane excludes ", x.id);
    bool updateTail = false;
    if (!k.further.empty()) {
        updateTail = !sameGeometry(before, after) || before.id != after.id;
        require(!updateTail || plan.construction, "moving a cross-boundary tail: ", x.id);
        for (int& l : k.further) {
            const int dest = m.lane(l);
            const bool changed = m.old.lanes[l].id != m.net.lanes[dest].id ||
                                 !sameGeometry(m.old.lanes[l], m.net.lanes[dest]);
            require(!changed || plan.construction, "changed tail lane ", x.id);
            updateTail |= changed;
            l = dest;
        }
    }
    if (before.length != after.length) k.pos *= after.length / before.length;
    projection.rebuildTail = updateTail || (plan.construction && k.pos < s.vt(v).length && x.routeIdx > 0 &&
                                           !sameGeometry(before, after));
    if (m.changed.count(junction(m.net, k.lane)) && s.routeEdge(v, 1) >= 0)
        projection.cannotBrake = !(after.length - k.pos >= s.cfBrakeGap(v, k.speed));
}

void finishProjection(Prepared& plan, const Correspondence& m, int v, const JourneyProjection& projection) {
    auto& s = plan.next;
    auto& x = s.veh[v];
    auto& k = s.kin[v];
    if (projection.departure >= 0) plan.departureIDs.emplace(v, m.old.lanes[projection.departure].id);
    if (projection.translated) {
        if (x.status == VehStatus::TELEPORTING) ++plan.counts.translatedTransfers;
        else ++plan.counts.translatedAliases;
    }
    if (projection.error) std::rethrow_exception(projection.error);
    if (x.status != VehStatus::RUNNING) return;
    if (projection.rebuildTail) {
        // computeFurtherLanes treats a new insertion as having no
        // reminders on its tail. A surviving tail may already be passing
        // a detector. Keep its reminder until the rear actually leaves.
        const auto previous = std::move(k.further);
        const auto excluded = std::move(x.noRem);
        s.computeFurtherLanes(v);
        x.noRem.erase(std::remove_if(x.noRem.begin(), x.noRem.end(), [&](int lane) {
            return std::find(previous.begin(), previous.end(), lane) != previous.end() &&
                   std::find(excluded.begin(), excluded.end(), lane) == excluded.end();
        }), x.noRem.end());
    }
    require(!projection.cannotBrake, "cannot brake after projection ", x.id);
    s.lanes[k.lane].vehs.push_back(v);
}

struct Front {
    Pos xy;
    double z = 0;
    Front(const Sim& s, int v) : xy(s.vehPosition(v)) {
        const auto& k = s.kin[v];
        const auto& l = s.net.lanes[k.lane];
        double offset;
        l.elevationAtOffset(l.interpolateLanePosToGeometryPos(k.pos), z, offset);
    }
};

struct Following {
    int leader = -1;
    double gap = 0;  // net space after subtracting the follower's minGap
    bool crossLane = false;
};

// Snapshot leaders independently on the old and proposed graphs. Never
// update the live best-lane cache during a preview.
std::vector<Following> leaders(const Sim& s, double limit, ThreadPool& workers) {
    std::vector<Following> seen(s.veh.size());
    // Every running vehicle has exactly one front lane. Other lanes
    // can read its tail, but only its front lane writes seen[v].
    workers.parallel_for(int(s.lanes.size()), [&](int l) {
        const auto& q = s.lanes[l].vehs;
        for (size_t i = 0; i < q.size(); ++i) {
            int v = q[i], cur = int(l), view = 1;
            int leader = i + 1 < q.size() ? q[i + 1] : -1;
            double offset = -s.kin[v].pos;
            if (leader < 0 && !s.lanes[l].partials.empty()) leader = s.lanes[l].partials.front();
            const auto& cont = s.bestContinuation(v);
            const double horizon = s.cfBrakeGap(v, s.kin[v].speed) + s.vt(v).minGap + limit + 10.;
            while (leader < 0 && offset + s.net.lanes[cur].length <= horizon) {
                const int link = s.succLinkSec(v, view, cur, cont);
                if (link < 0) break;
                offset += s.net.lanes[cur].length;
                cur = s.net.links[link].viaOrLane();
                if (!s.isInternal(cur)) ++view;
                leader = s.lastAnyVehicle(cur);
            }
            if (leader >= 0 && leader != v)
                seen[v] = {leader, offset + s.backPositionOnLane(leader, cur) - s.vt(v).minGap, cur != int(l)};
        }
    }, 64);
    return seen;
}

double requiredGap(const Sim& s, int v, int leader, const Following& prior) {
    const double speed = s.kin[v].speed, ahead = s.kin[leader].speed, decel = s.vt(leader).apparentDecel;
    const double model = s.cfSecureGap(v, leader, speed, ahead, decel);
    const double base = cf::getSecureGap(s.vt(v), speed, ahead, decel);
    require(std::isfinite(model) && std::isfinite(base), "non-finite following distance");
    const double gap = std::max(model, base);
    // Preserve an existing deficit only for this exact pair and never let it
    // grow. A queue at a stop line can already be inside minGap (a negative
    // net gap); an unrelated publication must not be refused for that.
    return prior.leader == leader ? std::min(gap, prior.gap) : gap;
}

bool headChanged(const Sim& live, const Sim& next, int v) {
    const auto& a = live.net.lanes[live.kin[v].lane];
    const auto& b = next.net.lanes[next.kin[v].lane];
    return a.id != b.id || !sameGeometry(a, b) || live.kin[v].pos != next.kin[v].pos;
}

bool migrated(const Sim& live, const Sim& next, int v) {
    if (headChanged(live, next, v)) return true;
    const auto& was = live.kin[v].further;
    const auto& now = next.kin[v].further;
    if (was.size() != now.size()) return true;
    for (size_t i = 0; i < was.size(); ++i) {
        const auto& before = live.net.lanes[was[i]];
        const auto& after = next.net.lanes[now[i]];
        if (before.id != after.id || !sameGeometry(before, after)) return true;
    }
    return false;
}

// Preserve the original 17 significant digits without repeatedly entering
// the stream locale machinery for every coordinate, speed and distance.
struct PhysicalValue { double value; };
std::ostream& operator<<(std::ostream& out, PhysicalValue field) {
    char buffer[48];
    auto result = std::to_chars(buffer, buffer + sizeof(buffer), field.value,
                                std::chars_format::general, std::numeric_limits<double>::max_digits10);
    if (result.ec != std::errc{}) throw std::runtime_error("cannot format migration result");
    return out.write(buffer, result.ptr - buffer);
}

void recordPose(Prepared& p, const PhysicalSummary& counts, const Sim& live, const Sim& s, int v,
                const Front& from, const Front& to, double projected, double d,
                double widthExcess, bool newExcess) {
    const auto& k = s.kin[v];
    const auto& before = live.kin[v];
    const auto& a = live.net.lanes[before.lane];
    const auto& b = s.net.lanes[k.lane];
    if (counts.vehicles > 1) p.vehicles << ',';
    p.vehicles << "{\"id\":" << json(s.veh[v].id) << ",\"slot\":" << v
               << ",\"fromLane\":" << json(a.id) << ",\"toLane\":" << json(b.id)
               << ",\"positionBefore\":" << PhysicalValue{before.pos} << ",\"positionAfter\":" << PhysicalValue{k.pos}
               << ",\"xyzBefore\":[" << PhysicalValue{from.xy.x} << ',' << PhysicalValue{from.xy.y} << ',' << PhysicalValue{from.z} << ']'
               << ",\"xyzAfter\":[" << PhysicalValue{to.xy.x} << ',' << PhysicalValue{to.xy.y} << ',' << PhysicalValue{to.z} << ']'
               << ",\"queueAdjustment\":" << PhysicalValue{k.pos - projected} << ",\"displacement\":" << PhysicalValue{d}
               << ",\"speedBefore\":" << PhysicalValue{before.speed} << ",\"speedAfter\":" << PhysicalValue{k.speed}
               << ",\"accelerationBefore\":" << PhysicalValue{before.accel} << ",\"accelerationAfter\":" << PhysicalValue{k.accel};
    if (newExcess) p.vehicles << ",\"newWidthExcess\":" << PhysicalValue{widthExcess};
    else if (widthExcess > NUMERICAL_EPS) p.vehicles << ",\"existingWidthExcess\":" << PhysicalValue{widthExcess};
    p.vehicles << ",\"furtherLanes\":[";
    for (size_t j = 0; j < k.further.size(); ++j)
        p.vehicles << (j ? "," : "") << json(s.net.lanes[k.further[j]].id);
    p.vehicles << "]}";
}

// Each vehicle belongs to one primary queue. Lane order, leader
// dependencies and the arithmetic within each queue stay unchanged.
void placeRange(const Sim& live, Prepared& p, const std::vector<Following>& prior, double limit,
                size_t first, size_t end, PhysicalSummary& counts) {
    Sim& s = p.next;
    for (size_t l = first; l < end; ++l) {
        auto& lane = s.lanes[l];
        auto& q = lane.vehs;
        if (q.empty()) continue;
        std::sort(q.begin(), q.end(), [&](int a, int b) {
            return std::tie(s.kin[a].pos, s.veh[a].id) < std::tie(s.kin[b].pos, s.veh[b].id);
        });
        int leader = -1;
        for (auto it = q.rbegin(); it != q.rend(); ++it) {
            const int v = *it;
            Kin& k = s.kin[v];
            const auto& before = live.kin[v];
            const auto& a = live.net.lanes[before.lane];
            const auto& b = s.net.lanes[l];
            const double projected = k.pos;
            if (!p.construction && leader >= 0) {
                const double bound = s.kin[leader].pos - s.vt(leader).length - s.vt(v).minGap
                                     - requiredGap(s, v, leader, prior[v]);
                if (k.pos > bound + NUMERICAL_EPS) {
                    require(migrated(live, s, v), "packing would move unrelated vehicle ", s.veh[v].id);
                    require(k.further.empty() && !b.internal, "cannot compress across a junction ", s.veh[v].id);
                    k.pos = bound;
                }
            }
            require(k.pos >= 0 && k.pos <= b.length + POSITION_EPS, "insufficient queue space ", s.veh[v].id);
            if (k.further.empty()) {
                k.backPos = k.pos - s.vt(v).length;
                require(p.construction || k.backPos >= 0 || (k.pos == before.pos && a.id == b.id && sameGeometry(a, b)),
                        "unmapped upstream tail ", s.veh[v].id);
            }
            const Front from(live, v), to(s, v);
            const double d = std::hypot(from.xy.distanceTo2D(to.xy), from.z - to.z);
            require(std::isfinite(d), "invalid head position");
            // In the discrete model SUMO can already have a car wider than
            // its lane. Keep it only if its full pose and geometry survived.
            const double widthExcess = 2 * std::abs(k.posLat) + s.vt(v).width - b.width;
            const bool newExcess = widthExcess > NUMERICAL_EPS &&
                !(a.id == b.id && sameGeometry(a, b) && before.pos == k.pos &&
                  before.posLat == k.posLat && d <= NUMERICAL_EPS);
            require(!newExcess || p.construction, "vehicle too wide: ", s.veh[v].id);
            s.veh[v].routeLength += before.pos - k.pos;
            // Validate a whole row before emitting its first character.
            // A rejection can still return all earlier rows as valid JSON.
            if (!std::isfinite(widthExcess) || !std::isfinite(before.pos) || !std::isfinite(projected) ||
                    !std::isfinite(k.speed) || !std::isfinite(k.accel))
                throw std::runtime_error("non-finite vehicle state: " + s.veh[v].id);
            if (migrated(live, s, v)) {
                if (!s.frameSegments.empty()) s.breakVehicleFrame(v);
                if (live.opt.fcdEditEvents) p.frameBreaks.push_back(v);
                if (headChanged(live, s, v)) ++counts.changedHeads;
                else ++counts.changedTailsOnly;
                if (k.backPos < 0) ++counts.overhangs;
            }
            ++counts.vehicles;
            counts.widthExcesses += !newExcess && widthExcess > NUMERICAL_EPS;
            counts.newWidthExcesses += newExcess;
            counts.largestDisplacement = std::max(counts.largestDisplacement, d);
            if (p.detailed) recordPose(p, counts, live, s, v, from, to, projected, d, widthExcess, newExcess);
            if (!(d <= limit + 1e-6))
                throw std::runtime_error("head displacement exceeds " + std::to_string(limit) + " m: " + s.veh[v].id);
            lane.brutto += s.vt(v).lengthWithGap();
            lane.netto += s.vt(v).length;
            leader = v;
        }
    }
}

void placeQueues(const Sim& live, Prepared& p, const std::vector<Following>& prior, double limit,
                 ThreadPool& workers) {
    auto& s = p.next;
    const size_t n = s.lanes.size();
    // Keep the per-vehicle JSON and optional FCD events in output order.
    // Summary clients can reduce the counts of independent lane ranges.
    if (p.detailed || live.opt.fcdEditEvents || !workers.parallelEnabled() || s.running.size() < 512) {
        placeRange(live, p, prior, limit, 0, n, p.counts);
    } else {
        struct Range {
            PhysicalSummary counts;
            std::exception_ptr error;
        };
        const int parts = std::min(int(n), workers.size() * 8);
        std::vector<Range> ranges(parts);
        workers.parallel_for(parts, [&](int i) {
            try {
                placeRange(live, p, prior, limit, n * i / parts, n * (i + 1) / parts, ranges[i].counts);
            } catch (const std::exception&) {
                ranges[i].error = std::current_exception();
            }
        }, 1);
        // A rejected edit reports the same prefix as the sequential sweep.
        auto& sum = p.counts;
        for (const auto& range : ranges) {
            const auto& c = range.counts;
            sum.vehicles += c.vehicles;
            sum.widthExcesses += c.widthExcesses;
            sum.newWidthExcesses += c.newWidthExcesses;
            sum.changedHeads += c.changedHeads;
            sum.changedTailsOnly += c.changedTailsOnly;
            sum.overhangs += c.overhangs;
            sum.largestDisplacement = std::max(sum.largestDisplacement, c.largestDisplacement);
            if (range.error) std::rethrow_exception(range.error);
        }
    }
    s.rebuildPartials();
}

// Checks include unchanged upstream lanes. A different turn is not a leader.
void checkGaps(const Sim& live, const Sim& s, Prepared& p,
               const std::vector<Following>& prior, const std::vector<Following>& after) {
    for (size_t v = 0; v < after.size(); ++v) {
        const auto& f = after[v];
        if (f.leader < 0) continue;
        const double needed = requiredGap(s, int(v), f.leader, prior[v]);
        if (!std::isfinite(f.gap) || !std::isfinite(needed))
            throw std::runtime_error("non-finite following distance: " + s.veh[v].id);
        ++p.counts.gaps;
        if (p.detailed) {
            if (p.counts.gaps > 1) p.gaps << ',';
            p.gaps << "{\"follower\":" << json(s.veh[v].id) << ",\"leader\":" << json(s.veh[f.leader].id)
                   << ",\"followerMigrated\":" << (migrated(live, s, int(v)) ? "true" : "false")
                   << ",\"crossLane\":" << (f.crossLane ? "true" : "false")
                   << ",\"gap\":" << PhysicalValue{f.gap} << ",\"requiredGap\":" << PhysicalValue{needed} << '}';
        }
        if (f.gap + 1e-6 < needed) {
            require(p.construction, "unsafe following distance: ", s.veh[v].id);
            ++p.counts.deficits;
            if (f.gap < -NUMERICAL_EPS) p.contacts.emplace(std::min<int>(v, f.leader), std::max<int>(v, f.leader));
        }
    }
}

// An armed session can publish an equivalent road graph in place. Keep
// the first live publication, policy switches, unresolved journeys, active
// overrides and speed-sample changes on the full migration path. A mixed
// or invalid route must receive the same treatment as a topology edit.
bool retainLiveGraph(const Sim& s, const Correspondence& m, Prepared& p,
                     const NetworkRequest& request, ThreadPool& workers) {
    if (!p.liveRoads || !m.identical || !request.mapping.empty() || !s.netUpdates) return false;
    const auto& history = *s.netUpdates;
    const auto& work = history.live;
    if (!work.enabled || work.roam != request.roam() || work.accessChanged || !work.trips.empty() ||
            !work.dormant.empty() || !history.waiting.empty() || !p.contacts.empty() || !s.transfer.empty() ||
            !s.persons.empty() || !history.originalPermissions.empty() || !history.originalSpeed.empty() ||
            !history.originalShape.empty() || !history.laneOffsets.empty() || !s.routeStops.empty() ||
            !s.busStops.empty() || !s.routingTablesConsistent() ||
            (!m.speeds.empty() && (!s.rtSpeed.empty() || s.rtActive || s.rtAdapt))) return false;
    for (size_t i = 0; i < m.edges.size(); ++i) if (m.edges[i] != int(i)) return false;
    for (size_t i = 0; i < m.lanes.size(); ++i) if (m.lanes[i] != int(i)) return false;
    for (int v : s.running) {
        const auto& k = s.kin[v];
        auto valid = [&](int l) { return s.net.lanes[l].allows(s.veh[v].vclass); };
        if (!valid(k.lane) || !std::all_of(k.further.begin(), k.further.end(), valid)) return false;
    }
    if (!m.speeds.empty()) {
        for (int v = 0; v < int(s.veh.size()); ++v) {
            const auto& x = s.veh[v];
            if (x.status != VehStatus::RUNNING && x.status != VehStatus::PENDING) continue;
            if (firstBrokenTurn(s, v) != int(s.routes.at(x.route).size()) - 1) return false;
        }
    }
    checkSubscriptions(s, s, m);
    // Report the original queue exactly once, including follower checks
    // and width exceptions. The graph and all occupied shapes are fixed.
    const auto prior = leaders(s, request.maxDisplacement, workers);
    for (const auto& lane : s.lanes) {
        for (auto it = lane.vehs.rbegin(); it != lane.vehs.rend(); ++it) {
            const int v = *it;
            const auto& k = s.kin[v];
            const double excess = 2 * std::abs(k.posLat) + s.vt(v).width - s.net.lanes[k.lane].width;
            require(std::isfinite(excess) && std::isfinite(k.speed) && std::isfinite(k.accel) &&
                    std::isfinite(k.pos), "non-finite vehicle state: ", s.veh[v].id);
            ++p.counts.vehicles;
            p.counts.widthExcesses += excess > NUMERICAL_EPS;
            if (p.detailed) {
                const Front position(s, v);
                require(std::isfinite(position.xy.x) && std::isfinite(position.xy.y) &&
                        std::isfinite(position.z), "invalid head position");
                recordPose(p, p.counts, s, s, v, position, position, k.pos, 0, excess, false);
            }
        }
    }
    checkGaps(s, s, p, prior, prior);
    p.speedChanges = m.speeds;
    p.unchanged = p.speedChanges.empty();
    return true;
}

// Sweep the wider axis of the actual vehicle outlines. The bounding boxes
// only discard separated pairs. Keep the original polygon intersection
// predicate, including its conservative treatment of grade separation.
void checkBodies(const Sim& live, Prepared& plan, ThreadPool& workers) {
    const auto& s = plan.next;
    if (s.running.size() < 2 || std::none_of(s.running.begin(), s.running.end(),
            [&](int v) { return migrated(live, s, v); })) return;
    struct Body {
        int v;
        bool moved;
        Shape outline;
        Pos lo, hi;
    };
    std::vector<Body> bodies(s.running.size());
    workers.parallel_for(int(s.running.size()), [&](int i) {
        const int v = s.running[i];
        bodies[i] = {v, migrated(live, s, v), s.vehBoundingPoly(v, 0), {DMAX, DMAX}, {-DMAX, -DMAX}};
    }, 32);
    // Validate in the same order on every worker count.
    Pos low{DMAX, DMAX}, high{-DMAX, -DMAX};
    for (Body& b : bodies) {
        const int v = b.v;
        require(!b.outline.empty(), "missing vehicle outline: ", s.veh[v].id);
        for (const auto& p : b.outline) {
            require(std::isfinite(p.x) && std::isfinite(p.y), "invalid vehicle outline: ", s.veh[v].id);
            b.lo.x = std::min(b.lo.x, p.x);
            b.lo.y = std::min(b.lo.y, p.y);
            b.hi.x = std::max(b.hi.x, p.x);
            b.hi.y = std::max(b.hi.y, p.y);
        }
        low.x = std::min(low.x, b.lo.x);
        low.y = std::min(low.y, b.lo.y);
        high.x = std::max(high.x, b.hi.x);
        high.y = std::max(high.y, b.hi.y);
    }
    const auto axis = high.x - low.x >= high.y - low.y ? &Pos::x : &Pos::y;
    const auto other = axis == &Pos::x ? &Pos::y : &Pos::x;
    std::sort(bodies.begin(), bodies.end(), [&](const Body& a, const Body& b) {
        return std::tie(a.lo.*axis, a.v) < std::tie(b.lo.*axis, b.v);
    });
    for (size_t i = 0; i < bodies.size(); ++i) {
        const auto& a = bodies[i];
        for (size_t j = i + 1; j < bodies.size(); ++j) {
            const auto& b = bodies[j];
            if (b.lo.*axis > a.hi.*axis + POSITION_EPS) break;
            if ((!a.moved && !b.moved) || b.lo.*other > a.hi.*other + POSITION_EPS ||
                    a.lo.*other > b.hi.*other + POSITION_EPS) continue;
            const bool first = a.moved && (!b.moved || a.v < b.v);
            const Body& x = first ? a : b;
            const Body& y = first ? b : a;
            if (!Sim::bodiesOverlap(x.outline, y.outline)) continue;
            if (!plan.construction)
                throw std::runtime_error("vehicle body overlap: " + s.veh[x.v].id + "/" + s.veh[y.v].id);
            ++plan.counts.overlaps;
            plan.contacts.emplace(std::min(x.v, y.v), std::max(x.v, y.v));
        }
    }
}

void initSignalsAndOverrides(const Sim& live, Sim& s, const NetworkRequest& request, Prepared& plan) {
    if (!live.netUpdates) {
        s.initTLS();
        return;
    }
    const auto& history = *live.netUpdates;
    auto retiring = [&](const std::string& id) {
        if (!plan.liveRoads || s.net.laneIdx.count(id)) return false;
        plan.retiredOverrides.insert(id);
        return true;
    };
    // Accept the original or the effective geometry on an unrelated
    // publication. A third shape requires releasing the edit first.
    auto carryShape = [&](const std::string& id, const Shape& original) {
        if (retiring(id)) return;
        const auto target = s.net.laneIdx.find(id);
        require(target != s.net.laneIdx.end(), "missing edited lane ", id);
        const auto& before = live.net.lanes.at(live.net.laneIdx.at(id));
        auto& after = s.net.lanes.at(target->second);
        require(after.isNormal() && before.index == after.index && before.length == after.length &&
                before.width == after.width && before.z == after.z &&
                live.net.edges.at(before.edge).id == s.net.edges.at(after.edge).id &&
                (original == after.shape || before.shape == after.shape), "conflicting geometry on ", id);
        after.shape = before.shape;
        after.lengthGeometryFactor = before.lengthGeometryFactor;
    };
    for (const auto& [id, shift] : history.laneOffsets) carryShape(id, shift.original);
    for (const auto& [id, original] : history.originalShape) carryShape(id, original);
    auto overrideLane = [&](const std::string& id) -> Lane& {
        require(request.mapping.empty() || request.construction(), "lane mapping cannot carry edited attributes");
        const auto target = s.net.laneIdx.find(id);
        require(target != s.net.laneIdx.end(), "missing edited lane ", id);
        const auto& a = live.net.lanes.at(live.net.laneIdx.at(id));
        auto& b = s.net.lanes.at(target->second);
        require(b.isNormal() && sameGeometry(a, b) && a.index == b.index &&
                live.net.edges[a.edge].id == s.net.edges[b.edge].id, "changed edited lane ", id);
        return b;
    };
    // Temporary limits do not move physical loop detectors. Both accepted
    // XML forms (base or effective values) must generate the same layout.
    std::vector<std::pair<Lane*, const Lane*>> speeds, permissions;
    for (const auto& [id, base] : history.originalSpeed) {
        if (retiring(id)) continue;
        auto& b = overrideLane(id);
        const auto& a = live.net.lanes.at(live.net.laneIdx.at(id));
        require(b.speed == base || b.speed == a.speed, "conflicting speed on ", id);
        b.speed = base;
        speeds.emplace_back(&b, &a);
    }
    for (const auto& [id, base] : history.originalPermissions) {
        if (retiring(id)) continue;
        auto& b = overrideLane(id);
        const auto& a = live.net.lanes.at(live.net.laneIdx.at(id));
        require(b.permissions == base || b.permissions == a.permissions, "conflicting permissions on ", id);
        b.origPermissions = b.permissions = base;
        permissions.emplace_back(&b, &a);
    }
    s.initTLS();
    for (const auto& [target, source] : speeds) {
        target->speed = source->speed;
        target->speedModified = source->speedModified;
    }
    for (const auto& [target, source] : permissions)
        target->origPermissions = target->permissions = source->permissions;
    if (!history.originalPermissions.empty()) {
        s.net.edgeVersionPermissions = true;
        for (auto& link : s.net.links)
            link.permissions |= s.net.lanes[link.laneBefore].permissions & s.net.lanes[link.lane].permissions &
                                (link.via < 0 ? VC_ALL : s.net.lanes[link.via].permissions);
        s.net.computeAllowedLanes();
    }
}

void preserveApproaches(const Sim& live, Sim& s, const Correspondence& m) {
    // The next plan reads the previous registrations before replacing them.
    // At a merge leaderInfo treats an unknown foe as passing. A known
    // waiting foe must therefore survive too. Changed junctions have no
    // outstanding commitments (guardCommitments) and must re-plan.
    for (size_t i = 0; i < live.approaching.size(); ++i) {
        if (live.approaching[i].empty()) continue;
        const int link = m.previousLink(int(i));
        if (link < 0) continue;
        auto& target = s.approaching[link];
        for (auto a : live.approaching[i]) {
            if (s.veh[a.veh].status != VehStatus::RUNNING) continue;
            if (!a.willPass && a.lane >= 0 && m.lanes.at(a.lane) < 0) continue;
            a.lane = m.lane(a.lane);
            target.push_back(a);
        }
    }
}

void swapLaneSchedule(Sim& a, Sim& b) noexcept {
    using std::swap;
    swap(a.edgeLevel, b.edgeLevel);
    swap(a.edgesByLevel, b.edgesByLevel);
    swap(a.edgesByColor, b.edgesByColor);
    swap(a.lcEdges, b.lcEdges);
    swap(a.lcCheckOpened, b.lcCheckOpened);
    swap(a.lcEdgeColor, b.lcEdgeColor);
    swap(a.lcColorRank, b.lcColorRank);
    swap(a.lcNbr, b.lcNbr);
}

// Stage edge-indexed state without calling initRouting (which assigns
// devices, allocates route slots and resets clocks). The first adaptation
// may still be pending. An empty table must stay lazy across publication.
void preserveRoutingWeights(const Sim& live, Prepared& plan, const Correspondence& m) {
    auto& s = plan.next;
    require(live.routingTablesConsistent(), "inconsistent routing tables");
    if (live.rtSpeed.empty()) return;
    const size_t steps = size_t(std::max(0, live.rtSteps));
    const size_t count = s.net.edges.size();
    s.rtSpeed.reserve(count);
    auto sameSamples = [&](int prior, int next) {
        if (prior < 0) return false;
        if (m.stable[prior]) return true;
        const auto& a = live.net.edges[prior];
        const auto& b = s.net.edges[next];
        if (a.internal || a.lanes.size() != b.lanes.size()) return false;
        for (size_t k = 0; k < a.lanes.size(); ++k) {
            const auto& from = live.net.lanes[a.lanes[k]];
            const auto& to = s.net.lanes[b.lanes[k]];
            if (from.id != to.id || from.speed != to.speed || from.length != to.length ||
                    from.permissions != to.permissions) return false;
        }
        return true;
    };
    // Search reads the smoothed speed, never the sample ring. With a
    // matching layout retain that ring in place, even through previews.
    plan.keepSpeedHistory = count == live.rtSpeed.size() && steps > 0;
    if (!plan.keepSpeedHistory) s.rtPast.reserve(count * steps);
    for (size_t i = 0; i < count; ++i) {
        const int prior = lookup(live.net.edgeIdx, s.net.edges[i].id);
        const bool keep = sameSamples(prior, int(i));
        if (plan.keepSpeedHistory && (!keep || prior != int(i))) {
            plan.keepSpeedHistory = false;
            s.rtPast.reserve(count * steps);
            s.rtPast.insert(s.rtPast.end(), live.rtPast.begin(), live.rtPast.begin() + i * steps);
        }
        if (!keep) {
            const double speed = s.initialRoutingSpeed(int(i));
            s.rtSpeed.push_back(speed);
            s.rtPast.insert(s.rtPast.end(), steps, speed);
        } else {
            s.rtSpeed.push_back(live.rtSpeed[prior]);
            if (plan.keepSpeedHistory || !steps) continue;
            const auto start = live.rtPast.begin() + prior * steps;
            s.rtPast.insert(s.rtPast.end(), start, start + steps);
        }
    }
}

void prepareRoadTables(const Sim& live, Prepared& plan, const Correspondence& m, ThreadPool& workers) {
    auto& s = plan.next;
    const auto nl = s.net.lanes.size(), ne = s.net.edges.size();
    s.lanes.resize(nl);
    s.edgesRT.resize(ne);
    s.edgeDelayed.resize(ne);
    for (size_t i = 0; i < m.edges.size(); ++i) {
        if (m.edges[i] >= 0) s.edgeDelayed[m.edges[i]] = live.edgeDelayed.at(i);
        if (m.stable[i]) {
            s.edgesRT[m.edges[i]] = live.edgesRT.at(i);
            // initTLS derives this bit from the signal at initial load,
            // which can differ from the color at publication time.
            s.net.edges[m.edges[i]].allowsChanging = live.net.edges[i].allowsChanging;
        }
    }
    s.edgePersons.resize(ne);
    s.laneParkingAreas.resize(nl);
    // laneRerouters stays empty. Its outer vector is the hasRerouters() sentinel.
    s.approaching.resize(s.net.links.size());
    preserveApproaches(live, s, m);
    s.laneActive.resize(nl);
    s.amActive.resize(nl);
    s.bruttoSnap.resize(nl);
    s.bruttoSnapMark.resize(nl);
    s.lcMessages.resize(ne);
    s.lcApproaches.resize(ne);
    s.lcEventsPerEdge.resize(ne);
    s.lcShadowPerEdge.resize(ne);
    s.kinSnap.resize(s.kin.size());
    s.lcSnapStage.assign(s.veh.size(), -1);
    s.maxSpeedFactor = live.maxSpeedFactor;
    s.maxMinGap = live.maxMinGap;
    s.minDecel = live.minDecel;
    s.updateMaxBrakeDist();
    if (!plan.preloaded) s.computeEdgeLevels();
    else if (live.netUpdates && !live.netUpdates->originalPermissions.empty())
        s.refreshLaneChangeChecks(s.lcEdges);
    s.buildRoutingGraph(&workers);
    preserveRoutingWeights(live, plan, m);
}

void publishJourney(Prepared& plan, const Correspondence& m, int v, const JourneyProjection& projection) {
    auto& s = plan.next;
    auto& repairs = plan.repairs;
    finishProjection(plan, m, v, projection);
    if (!projection.firstBroken) return;
    const auto& x = s.veh[v];
    const auto removed = plan.removedAhead.find(v);
    const bool replacement = removed != plan.removedAhead.end();
    auto result = repairRoute(s, v, *projection.firstBroken, replacement);
    if (replacement) {
        require(result != Repair::Waiting, "no detour around removed road for ", x.id);
        if (result == Repair::Valid) {
            // The two surviving roads already connect directly.
            ++s.veh[v].nReroutes;
            result = Repair::Repaired;
        }
    }
    if (result == Repair::Valid) return;
    const bool future = x.status == VehStatus::PENDING && x.depart > s.now;
    if (result == Repair::Waiting)
        plan.waiting.emplace(v, future ? x.depart : s.now + TIME2STEPS(1));
    if (repairs.tellp() > 0) repairs << ',';
    repairs << "{\"id\":" << json(x.id) << ",\"departed\":" << (x.status == VehStatus::RUNNING ? "true" : "false")
            << ",\"detoured\":" << (result == Repair::Repaired ? "true" : "false")
            << ",\"stops\":" << x.stops.size() << ",\"historyEdges\":" << x.routeIdx
            << ",\"arrivalTo\":" << json(s.net.edges[s.routes[x.route].back()].id) << ",\"result\":"
            << json(result == Repair::Repaired ? "repaired" : future ? "deferred" : "waiting");
    if (replacement) {
        repairs << ",\"removedAhead\":[";
        for (size_t i = 0; i < removed->second.size(); ++i)
            repairs << (i ? "," : "") << json(m.old.edges[removed->second[i]].id);
        repairs << ']';
    }
    repairs << ",\"edges\":[";
    bool comma = false;
    for (int e : s.routes[x.route]) {
        if (comma) repairs << ',';
        repairs << json(s.net.edges[e].id);
        comma = true;
    }
    repairs << "]}";
}

void migrateJourneys(const Sim& live, Prepared& plan, const Correspondence& m, double limit, ThreadPool& workers) {
    auto& s = plan.next;
    // A detached edit cannot break or repair a surviving journey. Do not
    // route an endpoint pair before its insertion event or turn an existing
    // permission restriction into an unscheduled detour. Keep retry times.
    const bool checkRoutes = !plan.liveRoads && (!m.retainedRoadsStable || !plan.removedAhead.empty());
    if (!checkRoutes && !plan.liveRoads && live.netUpdates) plan.waiting = live.netUpdates->waiting;
    // Bound speculative work and storage on rejected graphs. Within each
    // batch workers only read route arrays. Repairs after the barrier append
    // new routes or replace one with a proven sole owner (remapRoutes).
    constexpr int limitPerBatch = 4096;
    constexpr int grain = 32;
    const int total = int(s.veh.size());
    auto project = [&](int v) {
        JourneyProjection result;
        try {
            remapVehicle(live, plan, m, v, limit, result);
            const auto status = s.veh[v].status;
            if (checkRoutes && (status == VehStatus::RUNNING || status == VehStatus::PENDING))
                result.firstBroken = firstBrokenTurn(s, v);
        } catch (const std::exception&) {
            // The first error in vehicle order determines the rejection
            // receipt, irrespective of which worker finished first.
            result.error = std::current_exception();
        }
        return result;
    };
    if (!workers.parallelEnabled() || total <= grain) {
        for (int v = 0; v < total; ++v) publishJourney(plan, m, v, project(v));
        return;
    }
    std::vector<JourneyProjection> batch(std::min(total, limitPerBatch));
    for (int start = 0; start < total;) {
        const int count = std::min(total - start, limitPerBatch);
        workers.parallel_for(count, [&](int i) { batch[i] = project(start + i); }, grain);
        for (int i = 0; i < count; ++i) publishJourney(plan, m, start + i, batch[i]);
        start += count;
    }
}

void restoreLaneOccupancy(const Sim& live, Sim& s, const Correspondence& m, ThreadPool& workers) {
    // Keep previously active lanes in relative order within each class.
    // Newly split lanes enter through the usual changedState path.
    if (live.trackActiveList) {
        for (bool changers : {true, false}) for (int l : live.activeList) {
            const int j = m.lanes.at(l);
            if (j >= 0 && !s.amActive[j] && !s.lanes[j].vehs.empty() &&
                    s.net.edges[s.net.lanes[j].edge].hasLaneChanger == changers) {
                s.activeList.push_back(j);
                s.amActive[j] = 1;
            }
        }
    }
    // Preserve the accumulated lengths exactly when the same vehicles
    // occupy an unchanged lane. Seed a real occupancy snapshot for the
    // choices that do require replanning, including internal continuations.
    for (size_t i = 0; i < m.lanes.size(); ++i) {
        if (m.lanes[i] < 0 || !m.stable[live.net.lanes[i].edge]) continue;
        auto& lane = s.lanes[m.lanes[i]];
        if (live.lanes[i].vehs == lane.vehs) {
            lane.brutto = live.lanes[i].brutto;
            lane.netto = live.lanes[i].netto;
        }
    }
    for (size_t i = 0; i < s.lanes.size(); ++i) {
        if (s.lanes[i].vehs.empty()) continue;
        // Queue each newly occupied lane once. Already retained lanes
        // keep their previous relative order, also on the first step.
        if (live.trackActiveList && !s.amActive[i]) s.changedState.push_back(int(i));
        s.bruttoSnap[i] = s.lanes[i].brutto;
        s.markBruttoSnap(int(i));
    }
    auto stochastic = [&](int v) { return s.replay && s.vt(v).lcContRight < 1; };
    workers.parallel_for(int(s.running.size()), [&](int i) {
        const int v = s.running[i];
        if (s.veh[v].bestLanes.empty() && !stochastic(v)) s.updateBestLanes(v, true);
    }, 32);
    if (s.replay) {
        for (int v : s.running)
            if (s.veh[v].bestLanes.empty() && stochastic(v)) s.updateBestLanes(v, true);
    }
}

}  // namespace

Prepared::Prepared(const Sim& live, bool includeDetails)
    : detailed(includeDetails), next(stagingOptions(live)) {}

// A timestamp, size or checkpoint CRC alone cannot establish equality.
// A miss simply runs the normal validation path, including error reporting.
static bool unchangedFile(const std::string& path, const std::string& bytes) {
    std::error_code ec;
    if (!std::filesystem::is_regular_file(path, ec)) return false;
    std::ifstream file(path, std::ios::binary);
    if (!file) return false;
    std::array<char, 32768> buf;
    size_t at = 0;
    while (at < bytes.size()) {
        const size_t n = std::min(buf.size(), bytes.size() - at);
        if (!file.read(buf.data(), n) || bytes.compare(at, n, buf.data(), n) != 0) return false;
        at += n;
    }
    return file.peek() == std::char_traits<char>::eof() && file.eof() && !file.bad();
}

bool Prepared::matches(const Sim& live, const NetworkRequest& r) const {
    if (next.now != live.now || next.step != live.step || previewBase != r.base || construction != r.construction() ||
            liveRoads != r.liveRoads() || (liveRoads && traffic.roam != r.roam()) ||
            previewOccupied != r.migrateOccupied || previewDisplacement != r.maxDisplacement ||
            r.mapping.empty() != previewMap.empty() || sourcePath != std::filesystem::absolute(r.path).string()) return false;
    // Dictionary-based callers can use a different temporary path for
    // every call. Only the validated bytes of the mapping are significant.
    return (r.mapping.empty() || unchangedFile(r.mapping, previewMap)) && unchangedFile(sourcePath, previewText);
}

NetworkDraft::NetworkDraft(const Sim& live)
    : edgeOrder(live.net.edgeIdx), revision(live.net.version), parser(stagingOptions(live)) {
    parser.net.usedClasses = live.net.usedClasses;
    parser.net.usedIgnoring = live.net.usedIgnoring;
    reserveNetwork(parser.net, live.net);
}

bool NetworkDraft::read(const std::string& path, const std::function<bool()>& cancelled) {
    require(source.empty(), "network draft already used");
    source = std::filesystem::absolute(path).string();
    require(std::filesystem::is_regular_file(source), "network preload expects a regular file");
    if (!readNetwork(parser, edgeOrder, source, checksum, &bytes, cancelled) ||
            (cancelled && cancelled())) return false;
    // The conflict graph and edge schedule depend on topology alone.
    // Recheck permissions on the owner if it applies a live overlay.
    parser.computeEdgeLevels();
    complete = !cancelled || !cancelled();
    return complete;
}

bool NetworkDraft::take(const Sim& live, Sim& target, const std::string& path, uint32_t& crc, std::string* snapshot) {
    // Rewinding can restore the same numeric version with a different
    // layout. A freshly built allowed-lane table also depends on demand.
    if (!complete || source != path || revision != live.net.version || edgeOrder != live.net.edgeIdx ||
            parser.net.usedClasses != live.net.usedClasses || parser.net.usedIgnoring != live.net.usedIgnoring ||
            bytes.empty() || !unchangedFile(path, bytes)) return false;
    complete = false;
    target.net = std::move(parser.net);
    target.signalAreas = std::move(parser.signalAreas);
    swapLaneSchedule(parser, target);
    crc = checksum;
    if (snapshot) *snapshot = std::move(bytes);
    return true;
}

void Prepared::prepare(const Sim& live, const NetworkRequest& request, ThreadPool& workers, NetworkDraft* draft) {
    Sim& s = next;
    construction = request.construction();
    liveRoads = request.liveRoads();
    if (liveRoads) {
        if (live.netUpdates) traffic = live.netUpdates->live;
        traffic.roam = request.roam();
    }
    if (live.netUpdates) contacts = live.netUpdates->constructionContacts;
    s.now = live.now;
    s.step = live.step;
    s.net.usedClasses = live.net.usedClasses;
    s.net.usedIgnoring = live.net.usedIgnoring;
    sourcePath = std::filesystem::absolute(request.path).string();
    std::error_code ec;
    const bool keep = request.preview() && std::filesystem::is_regular_file(sourcePath, ec) &&
                      (request.mapping.empty() || std::filesystem::is_regular_file(request.mapping, ec));
    if (keep) {
        previewBase = request.base;
        previewOccupied = request.migrateOccupied;
        previewDisplacement = request.maxDisplacement;
    }
    auto* snapshot = keep ? &previewText : nullptr;
    preloaded = draft && draft->take(live, s, sourcePath, sourceCRC, snapshot);
    if (!preloaded) {
        reserveNetwork(s.net, live.net);
        readNetwork(s, live.net.edgeIdx, sourcePath, sourceCRC, snapshot);
    }
    // initTLS normalizes implicit next phases and places actuated loops. Run
    // it on the candidate only. The live clock is copied after validation.
    for (const auto& tls : s.net.tls)
        require(tls.type == "static" || tls.type == "actuated" || tls.type == "delay_based",
                "unsupported signal ", tls.id);
    initSignalsAndOverrides(live, s, request, *this);
    Correspondence m(live, s.net, request.mapping, keep ? &previewMap : nullptr, *this);
    preserveSignalAreas(live, s, m);
    unchanged = m.identical && m.speeds.empty();
    if (unchanged && !liveRoads) return;
    // An equivalent first live publication still arms the wait policy
    // for future trips. Do not let the speed-only fast path bypass it.
    if (liveRoads) unchanged = false;
    require(request.migrateOccupied || live.running.empty(), "occupied graph requires migrateOccupied");
    if (m.identical && request.mapping.empty() && !liveRoads) {
        // A pure static limit change does not displace a vehicle or move a
        // runtime detector. Even stopped vehicles and transfers keep their slots.
        require(!live.sceneHasSpeedSigns, "variable speed signs control this network");
        speedChanges = std::move(m.speeds);
        return;
    }
    require(!live.sublane, "continuous lane changes or sublanes");
    checkScope(live, m, liveRoads);
    for (const auto& item : live.typeCalibration) {
        const auto found = s.net.edgeIdx.find(item.first);
        require(found != s.net.edgeIdx.end(), "missing type calibrator edge ", item.first);
        const auto& target = s.net.edges.at(found->second);
        require(target.isNormal() && target.lanes.size() == 1 && target.bidi < 0 &&
                !isRailway(s.net.lanes.at(target.lanes.front()).permissions), "changed type calibrator edge ", item.first);
    }
    preserveRoadStops(live, s, m, liveRoads);
    std::vector<int> freshLoops;
    if (m.localSignals) rebindLocalSignals(live, s, m, freshLoops);
    else preserveSignals(live, s, m);
    preserveMeasurements(live, *this, m);
    // Commit swaps the candidate Sim into the live owner. Keep the
    // translated edits there too, with the original cursor and order.
    s.scheduledEdits = live.scheduledEdits;
    for (size_t i = live.nextScheduledEdit; i < s.scheduledEdits.size(); ++i) {
        auto& edit = s.scheduledEdits[i].second;
        const auto& lane = live.net.lanes.at(edit.target);
        const int target = m.lane(edit.target);
        require(lane.id == s.net.lanes[target].id && lane.isNormal() && s.net.lanes[target].isNormal(),
                "future attribute edit lost its lane ", lane.id);
        edit.target = target;
    }
    guardCommitments(live, m, *this);
    if (retainLiveGraph(live, m, *this, request, workers)) return;
    if (live.replay) {
        // A new lane can shift the numeric indices of unrelated roads.
        // Retain stream ownership by stable lane ID and stage the entire
        // replacement index without consuming any random numbers.
        const auto& oldStreams = live.replay->streams;
        // A lane choice may consume a draw before the draft is accepted.
        // A rejection must leave the active stream positions untouched.
        s.replay = std::make_unique<OrderedRandom>(*live.replay);
        auto& streams = s.replay->streams;
        streams.byLane.clear();
        streams.byLane.reserve(s.net.lanes.size());
        if (liveRoads) {
            for (size_t i = 0; i < m.lanes.size(); ++i) if (m.lanes[i] < 0) {
                traffic.retiredStreams[live.net.lanes[i].id] = oldStreams.byLane.at(i);
            }
        }
        for (const auto& lane : s.net.lanes) {
            auto it = live.net.laneIdx.find(lane.id);
            if (it != live.net.laneIdx.end()) streams.byLane.push_back(oldStreams.byLane.at(it->second));
            else if (auto old = traffic.retiredStreams.find(lane.id); old != traffic.retiredStreams.end()) {
                streams.byLane.push_back(old->second);
                traffic.retiredStreams.erase(old);
            } else streams.append();
        }
    }
    if (live.netUpdates) departureIDs = live.netUpdates->departureIDs;
    s.types = live.types;
    s.veh = live.veh;
    s.kin = live.kin;
    s.frameSegments = live.frameSegments;
    s.running = live.running;
    ThreadPool::Batch batch(workers, live.veh.size(), live.opt.parallelMinVehicles, ThreadPool::T_OTHER);
    if (liveRoads) stageLiveRoads(live, *this, m.edges, m.lanes, m.stable);
    else remapRoutes(live, *this, m);
    checkSubscriptions(live, s, m);
    prepareRoadTables(live, *this, m, workers);
    preservePeople(live, *this, m, workers);
    workers.setTag(ThreadPool::T_OTHER);
    migrateJourneys(live, *this, m, request.maxDisplacement, workers);
    if (liveRoads) routeLiveTraffic(*this, workers);
    const auto prior = leaders(live, request.maxDisplacement, workers);
    placeQueues(live, *this, prior, request.maxDisplacement, workers);
    restoreLaneOccupancy(live, s, m, workers);
    if (automaticLoops) refreshLoopOccupancy(*this, freshLoops);
    // Several publications can occur before the next step. Separation
    // on an intermediate graph ends an exception even without motion.
    // Edit only the staged copy, never the live set during a preview.
    if (!contacts.empty()) retireConstructionContacts(s, contacts);
    checkGaps(live, s, *this, prior, leaders(s, request.maxDisplacement, workers));
    checkBodies(live, *this, workers);
}

// A first vehicle frame may be requested between preview and commit.
// The projected cars already exist. Extend the observer counters once,
// retaining every break computed for previously observed slots.
void Prepared::observeNewSlots(const Sim& live) {
    if (unchanged || !speedChanges.empty()) return;  // commit keeps live slots
    require(next.veh.size() == live.veh.size(), "stale preview vehicle slots");
    const auto first = next.frameSegments.size();
    next.frameSegments.resize(live.frameSegments.size());
    for (int v : evacuate) if (size_t(v) >= first) next.breakVehicleFrame(v);
    for (int v : next.running) {
        if (size_t(v) >= first && migrated(live, next, v)) next.breakVehicleFrame(v);
    }
}

void Prepared::commit(Sim& s, NetworkUpdates& state) noexcept {
    // No parsing, lookup, allocation, worker dispatch or callbacks below.
    using std::swap;
    static_assert(std::is_nothrow_swappable_v<Network>);
    const auto version = s.net.version + 1;
    if (!speedChanges.empty()) {
        for (const auto& [lane, limit] : speedChanges) s.setLaneSpeed(lane, limit, false);
    } else if (!unchanged) {
        swap(s.net, next.net);
        swap(s.replay, next.replay);
        swap(s.tlsRT, next.tlsRT);
        swap(s.delaySignals, next.delaySignals);
        swap(s.signalAreas, next.signalAreas);
        swap(s.arrivalLoops, next.arrivalLoops);
        swap(s.loops, next.loops);
        for (size_t i = 0; i < sensorLanes.size(); ++i) s.sensors.loops[i].lane = sensorLanes[i];
        swap(s.sensors.loopsByLane, next.sensors.loopsByLane);
        for (size_t i = 0; i < s.sensors.means.size(); ++i) {
            swap(s.sensors.means[i].edges, next.sensors.means[i].edges);
            swap(s.sensors.means[i].sums, next.sensors.means[i].sums);
        }
        s.sensors.moves.clear();
        swap(s.busStops, next.busStops);
        swap(s.scheduledEdits, next.scheduledEdits);
        swap(s.veh, next.veh);
        swap(s.kin, next.kin);
        swap(s.frameSegments, next.frameSegments);
        swap(s.routes, next.routes);
        swap(s.routeIdx, next.routeIdx);
        if (liveRoads) {
            swap(retiredAccess, state.access);
            state.lastAccess = {};
            state.accessTooLarge = false;
            swap(s.running, next.running);
            swap(s.transfer, next.transfer);
            swap(s.client.routeNames, next.client.routeNames);
            commitPeople(s);
            swap(s.rtIdentity, next.rtIdentity);
            for (const auto& id : retiredOverrides) {
                state.originalPermissions.erase(id);
                state.originalSpeed.erase(id);
                state.laneOffsets.erase(id);
                state.originalShape.erase(id);
            }
            swap(state.live, traffic);
        }
        swap(s.lanes, next.lanes);
        swap(s.edgesRT, next.edgesRT);
        swap(s.edgeDelayed, next.edgeDelayed);
        swap(s.edgePersons, next.edgePersons);
        swap(s.laneLoops, next.laneLoops);
        swap(s.laneRerouters, next.laneRerouters);
        swap(s.laneParkingAreas, next.laneParkingAreas);
        swap(s.activeList, next.activeList);
        swap(s.changedState, next.changedState);
        swap(s.amActive, next.amActive);
        swap(s.laneActive, next.laneActive);
        swap(s.partialLanes, next.partialLanes);
        s.nFurtherOverflow += next.nFurtherOverflow;
        swap(s.laneTouched, next.laneTouched);
        swap(s.approaching, next.approaching);
        s.approachMoved.clear();
        s.approachBuckets.clear();
        s.approachTouchedOf.clear();
        s.approachParts = s.approachNLinks = 0;
        s.activeLanes.clear();
        s.insertFailed.clear();
        s.insertFailedLanes.clear();
        s.insertFailedOnEdge.clear();
        swap(s.kinSnap, next.kinSnap);
        swap(s.lcSnapStage, next.lcSnapStage);
        swap(s.bruttoSnap, next.bruttoSnap);
        swap(s.bruttoSnapMark, next.bruttoSnapMark);
        swap(s.bruttoSnapLanes, next.bruttoSnapLanes);
        swap(s.lcMessages, next.lcMessages);
        swap(s.lcApproaches, next.lcApproaches);
        swap(s.lcEventsPerEdge, next.lcEventsPerEdge);
        swap(s.lcShadowPerEdge, next.lcShadowPerEdge);
        swapLaneSchedule(s, next);
        s.executionSlot.clear();
        s.executionOrder.clear();
        s.lcSchedPos.clear();
        s.lcSched.clear();
        s.lcPending.clear();
        s.lcEdgeMark.clear();
        s.lcWork.clear();
        s.lcOccupied.clear();
        s.lcToAdd.clear();
        swap(s.rtViaSucc, next.rtViaSucc);
        swap(s.rtPenalty, next.rtPenalty);
        swap(s.rtPerm, next.rtPerm);
        swap(s.rtPermOrig, next.rtPermOrig);
        swap(s.rtPref, next.rtPref);
        swap(s.rtPriorityFactor, next.rtPriorityFactor);
        swap(s.rtPriorityRange, next.rtPriorityRange);
        swap(s.rtMinPriority, next.rtMinPriority);
        swap(s.rtHaveExtras, next.rtHaveExtras);
        // The sample cursor and adaptation times remain live. Both event
        // heaps refer to stable vehicle slots. Preserve their exact tie order.
        swap(s.rtSpeed, next.rtSpeed);
        if (!keepSpeedHistory) swap(s.rtPast, next.rtPast);
        swap(state.waiting, waiting);
        swap(state.departureIDs, departureIDs);
    }
    swap(state.sourcePath, sourcePath);
    state.constructionContacts.swap(contacts);
    state.sourceCRC = sourceCRC;
    state.attributeBatches = 0;
    state.published = s.seenNetVersion = s.net.version = version;
    for (int v : evacuate) s.observeTransfer(v, "start", "road-work");
}
}  // namespace ps::updates
