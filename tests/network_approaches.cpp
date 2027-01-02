// Check both halves of a junction registration at a live publication boundary.
// The public grid supplies real requests and lane changes, without private inputs.
#include "net_update.hpp"
#include "road_batch.hpp"
#include "state.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <filesystem>
#include <stdexcept>
#include <tuple>

namespace {
void require(bool condition, const std::string& error) {
    if (!condition) throw std::runtime_error(error);
}

auto fields(const ps::Approach& a) {
    return std::tie(a.veh, a.arrivalTime, a.leavingTime, a.arrivalSpeed, a.leaveSpeed, a.willPass,
                    a.arrivalSpeedBraking, a.waitingTime, a.dist, a.speed, a.lane, a.latOffset);
}

// Insert a detached edge before the grid. Removing it reindexes the lanes.
void writeGrid(const std::string& example) {
    std::ifstream source(example);
    std::ofstream initial("initial.psim2"), candidate("without.network"), extended("with.network");
    bool network = false;
    for (std::string line; std::getline(source, line);) {
        if (line.rfind("NETVERSION ", 0) == 0) network = true;
        if (line.rfind("ROUTE ", 0) == 0) network = false;
        if (network) candidate << line << '\n';
        auto append = [&](const std::string& text) {
            initial << text;
            if (network) extended << text;
        };
        append(line + '\n');
        if (line.rfind("NETVERSION ", 0) == 0) {
            append("EDGE side normal left right -1 -\n"
                   "LANE side_0 side 0 10 20 3.2 8589934591 8589934591 8589934591 0,500;20,500\n");
        }
        if (line.rfind("JUNC A0 ", 0) == 0)
            append("JUNC left dead_end - -\nJUNC right dead_end side_0 -\n");
    }
    initial.close();
    candidate.close();
    extended.close();
    require(source.eof() && initial && candidate && extended, "fixture creation failed");
}

void checkRouting(int steps, double weight) {
    ps::Options opt;
    opt.embedded = opt.sumoMode = true;
    opt.threads = 4;
    opt.parallelMinVehicles = 0;
    opt.rerouteProb = 1;
    opt.reroutePeriod = 2;
    opt.adaptSteps = 5;
    opt.adaptWeight = weight;
    ps::Sim sim(opt);
    sim.load("initial.psim2");
    sim.beginRun();
    for (int i = 0; i < steps; ++i) require(!sim.advance(), "expected ongoing demand");
    require(sim.rtActive && sim.rtAdapt && sim.net.edgeIdx.at("side") == 0, "routing fixture");
    const bool cold = steps == 0;
    require(sim.rtSpeed.empty() == cold, "first weight initialization");
    if (!cold) {
        require(!sim.preRerouteQueue.empty() && !sim.rerouteQueue.empty(), "missing routing events");
        if (!weight) require(sim.rtPastIdx > 0 && sim.rtSteps == 5, "history must cross a ring boundary");
    }
    const auto pre = sim.preRerouteQueue, periodic = sim.rerouteQueue;
    auto clocks = [&] {
        return std::make_tuple(sim.rtActive, sim.rtAdapt, sim.rtEngineFrom, sim.rtEdgeUpdates,
                               sim.rtSteps, sim.rtPastIdx, sim.rtLastAdaptation, sim.rtNextAdaptation);
    };
    const auto before = clocks();
    const auto speeds = sim.rtSpeed, past = sim.rtPast;
    const auto ids = sim.net.edgeIdx;
    auto publish = [&](const std::string& path) {
        ps::NetworkRequest request;
        request.path = path;
        request.base = sim.net.version;
        request.mode = "dryRun";
        ps::updates::Preview preview;
        const auto saved = ps::state::encode(sim);
        const auto trial = ps::updates::publish(sim, request, preview);
        require(trial.find("\"status\":\"preview\"") != std::string::npos, trial);
        require(ps::state::encode(sim) == saved, "routing preview changed the live checkpoint");
        request.mode = "publish";
        const auto reply = ps::updates::publish(sim, request, preview);
        require(reply.find("\"status\":\"published\"") != std::string::npos, reply);
        require(sim.preRerouteQueue == pre && sim.rerouteQueue == periodic && clocks() == before,
                "routing clocks or event order changed");
        require(sim.rtSpeed.size() == (cold ? 0 : sim.net.edges.size()) &&
                sim.rtPast.size() == sim.rtSpeed.size() * sim.rtSteps, "wrong weight table size");
        if (cold) return;
        for (const auto& [name, old] : ids) {
            if (!old) continue;
            const int edge = sim.net.edgeIdx.at(name);
            require(edge == old - 1 && sim.rtSpeed.at(edge) == speeds.at(old), "speed reindex: " + name);
            for (int i = 0; i < sim.rtSteps; ++i)
                require(sim.rtPast.at(edge * sim.rtSteps + i) == past.at(old * sim.rtSteps + i),
                        "speed history reindex: " + name);
        }
    };
    publish("without.network");
    require(!sim.net.edgeIdx.count("side"), "removed edge survived");
    publish("with.network");
    const int side = sim.net.edgeIdx.at("side");
    if (!cold) {
        require(sim.rtSpeed.at(side) == 10, "new edge speed");
        for (int i = 0; i < sim.rtSteps; ++i)
            require(sim.rtPast.at(side * sim.rtSteps + i) == 10, "new edge history");
    }
    require(!sim.advance() && !sim.rtSpeed.empty(), "routing did not resume");
    // A validly encoded checkpoint with a truncated row must fail before
    // replacing the live session. The next permission edit indexes it directly.
    const auto original = ps::state::encode(sim);
    const auto mask = sim.rtPermOrig.back();
    sim.rtPermOrig.pop_back();
    const auto invalid = ps::state::encode(sim);
    sim.rtPermOrig.push_back(mask);
    bool rejected = false;
    try {
        ps::state::restore(sim, invalid, sim.now, ps::state::metadata(sim));
    } catch (const std::runtime_error& e) {
        rejected = std::string(e.what()).find("routing tables") != std::string::npos;
    }
    require(rejected && ps::state::encode(sim) == original, "damaged routing tables accepted or state changed");
    sim.finishRun();
}

// The 1 s grid deliberately uses periods that do not divide a step.
// A due vector is a parallel write set. A slot may appear only once,
// even when an overdue device also has many deadlines in this step.
void checkRoutingDeadlines() {
    ps::Options opt;
    opt.embedded = opt.sumoMode = true;
    opt.rerouteProb = 1;
    opt.reroutePeriod = .037;
    opt.reroutePrePeriod = .026;
    opt.threads = 1;
    ps::Sim sim(opt);
    sim.load("initial.psim2");
    sim.beginRun();
    require(!sim.advance() && sim.now == 1000 && sim.running == std::vector<int>{0}, "deadline fixture");
    auto check = [&](int v, ps::Time first, ps::Time period, ps::Time next) {
        require(sim.rtDue == std::vector<int>{v}, "duplicate vehicle in parallel routing batch");
        ps::Time expected = first;
        while (expected < sim.now + ps::DELTA_T) expected += period;
        require(next == expected, "routing deadline drift");
    };
    const auto due = sim.veh[0].rerouteNext;
    sim.periodicReroutes();
    check(0, due, 37, sim.veh[0].rerouteNext);
    require(sim.rerouteQueue.size() == 1 && sim.rerouteQueue.front().first == sim.veh[0].rerouteNext,
            "incorrect periodic event queue");
    sim.preRerouteQueue.clear();
    sim.veh[1].departLane = ps::DL_BEST;
    sim.pushPreReroute(1, sim.now);
    sim.preInsertionReroutes();
    check(1, sim.now, 26, sim.veh[1].rerouteNextPre);
    require(sim.preRerouteQueue.size() == 1 &&
            sim.preRerouteQueue.front().first == sim.veh[1].rerouteNextPre, "incorrect pre-insertion event queue");
    sim.finishRun();
}

// Common destination, different speeds and multiple internal turns.
// Compare the exact forward predecessor chains, including unreachable
// starts and ties. The detached edge has no connection to the grid.
void checkSharedDestination() {
    ps::Options opt;
    opt.embedded = opt.sumoMode = true;
    opt.rerouteProb = 1;
    opt.threads = 6;
    opt.parallelMinVehicles = 0;
    ps::Sim sim(opt);
    sim.load("initial.psim2");
    sim.beginRun();
    const int goal = sim.net.edgeIdx.at("B1C1");
    struct Query { int from; ps::Sim::RouteProfile profile; std::vector<int> path; };
    std::vector<Query> queries;
    for (int e = 0; e < int(sim.net.edges.size()); ++e) {
        if (e == goal || !sim.net.edges[e].isNormal()) continue;
        for (int k = 0; k < 12; ++k) {
            auto p = sim.routingProfile(0);
            p.mode = 0;
            p.speedFactor = .5 + .125 * k;
            p.maxSpeed = (k % 2 ? 11. : 17.);
            queries.push_back({e, p, {}});
        }
    }
    ps::RoadBatch jobs;
    for (auto& query : queries) jobs.add(sim, query.from, goal, query.profile, true, query.path);
    const auto bounded = jobs.runRepairs(sim, sim.pool);
    require(bounded >= 64 && bounded < queries.size(), "expected bounded and disconnected requests");
    ps::Sim::RouteWS ws;
    ws.staticEffort = true;
    for (const auto& q : queries) {
        std::vector<int> expected;
        sim.routeCompute(q.from, goal, q.profile, expected, ws);
        require(q.path == expected, "shared destination changed the chosen path");
    }
    sim.finishRun();
}

void checkActivationOrder() {
    ps::Options options;
    options.embedded = true;
    ps::Sim sim(options);
    constexpr int count = 1024;
    sim.lanes.resize(count);
    sim.net.lanes.resize(count);
    sim.net.edges.resize(count);
    sim.amActive.assign(count, 0);
    for (int i = 0; i < count; ++i) {
        sim.net.lanes[i].edge = i;
        sim.net.edges[i].hasLaneChanger = i % 3 != 1;
    }
    std::vector<int> expected;
    for (int tick = 0; tick < 13; ++tick) {
        for (int i = count - 1; i >= 0; --i) {
            if ((i + tick) % 5) sim.lanes[i].vehs.assign(1, i);
            else sim.lanes[i].vehs.clear();
            sim.changedState.push_back(i);
            sim.changedState.push_back(i);
        }
        // Reference: one insertion at a time in numeric lane order.
        for (int i = 0; i < count; ++i) {
            if (sim.lanes[i].vehs.empty() || sim.amActive[i]) continue;
            if (sim.net.edges[i].hasLaneChanger) expected.insert(expected.begin(), i);
            else expected.push_back(i);
        }
        sim.activePatch();
        require(sim.changedState.empty() && sim.activeList == expected, "activation order");
        sim.activeRemoveEmpty();
        expected.erase(std::remove_if(expected.begin(), expected.end(),
            [&](int i) { return sim.lanes[i].vehs.empty(); }), expected.end());
        require(expected == sim.activeList, "active removal order");
        for (int i = 0; i < count; ++i)
            require(bool(sim.amActive[i]) == !sim.lanes[i].vehs.empty(), "lane membership");
    }
}

void checkShapeFields() {
    auto load = [](const std::string& points) {
        ps::Network graph;
        graph.loadLine({"EDGE", "e", "normal", "a", "b", "0"}, 1);
        graph.loadLine({"LANE", "e_0", "e", "0", "10", "20", "3", "1", "1", "1", points}, 2);
        return graph.lanes.at(0).shape;
    };
    const auto shape = load("-0,+2.5;0.10000000000000001,-3e-5;123456.78910111213,1e-150");
    require(shape.size() == 3 && std::signbit(shape[0].x) && shape[0].y == 2.5 &&
            shape[1].x == 0.1 && shape[1].y == -3e-5 &&
            shape[2].x == 123456.78910111213 && shape[2].y == 1e-150, "coordinate precision");
    for (const auto* s : {"", "-", "1,", ",1", "1,2;", "1;2,3", "1,2,3", "nan,1", "1,inf",
                          "0,1e999", "+,1", "1,2x", "1,2;;3,4"}) {
        bool rejected = false;
        try {
            load(s);
        } catch (const std::runtime_error&) {
            rejected = true;
        }
        require(rejected, std::string("invalid coordinate accepted: ") + s);
    }
}

void checkDraftOrder(const ps::Sim& live) {
    // The live fixture starts with "side". Delete it, reverse all
    // surviving grid edges and interleave brand new blocks. Even the
    // internal links and the order of their conflicts must survive.
    std::ifstream in("without.network");
    std::string header, tail;
    std::vector<std::string> blocks;
    for (std::string row; std::getline(in, row);) {
        if (row.rfind("EDGE ", 0) == 0) blocks.emplace_back();
        if (blocks.empty()) header += row + "\n";
        else if (tail.empty() && (row.rfind("EDGE ", 0) == 0 || row.rfind("LANE ", 0) == 0))
            blocks.back() += row + "\n";
        else tail += row + "\n";
    }
    require(in.eof() && blocks.size() + 1 == live.net.edges.size() && !tail.empty(), "grid edge blocks");
    auto extra = [](const std::string& id) {
        return "EDGE " + id + " normal left right -1 -\n# preserved source line\n"
               "  LANE " + id + "_0 " + id + " 0 10 20 3.2 8589934591 8589934591 8589934591 0,500;20,500\n";
    };
    const auto path = std::filesystem::absolute("ordered.network").string();
    std::string data = header + extra("new-z");
    for (auto p = blocks.rbegin(); p != blocks.rend(); ++p) data += *p;
    data += extra("new-a") + "JUNC left dead_end - -\nJUNC right dead_end new-z_0,new-a_0 -\n" + tail;
    std::ofstream(path) << data;
    ps::updates::NetworkDraft draft(live);
    ps::Sim target(ps::Options{});
    uint32_t crc = 0;
    std::string snapshot;
    require(draft.read(path) && draft.take(live, target, path, crc, &snapshot), "reordered draft failed");
    require(snapshot == data, "draft did not retain exact input bytes");
    const auto& n = target.net;
    for (size_t i = 0; i < blocks.size(); ++i)
        require(n.edges.at(i).id == live.net.edges[i + 1].id, "survivor order changed");
    require(n.edges.at(blocks.size()).id == "new-a" && n.edges.back().id == "new-z", "new edge order");
    require(n.links.size() == live.net.links.size(), "link count changed");
    size_t conflicts = 0;
    for (size_t i = 0; i < n.links.size(); ++i) {
        const auto& a = live.net.links[i];
        const auto& b = n.links[i];
        require(a.foeLinks == b.foeLinks && a.conflicts.size() == b.conflicts.size(), "conflict count changed");
        for (size_t j = 0; j < a.conflicts.size(); ++j) {
            const auto& x = a.conflicts[j];
            const auto& y = b.conflicts[j];
            require(std::tie(x.flag, x.foeConflictIndex, x.conflictSize, x.lengthBehindCrossing) ==
                    std::tie(y.flag, y.foeConflictIndex, y.conflictSize, y.lengthBehindCrossing), "changed conflict");
            ++conflicts;
        }
    }
    require(conflicts > 0, "missing junction conflicts in fixture");
    for (const auto& repeat : {blocks.front(), extra("new-z"), extra("side")}) {
        std::ofstream(path) << header << repeat << repeat << tail;
        bool rejected = false;
        try {
            ps::updates::NetworkDraft bad(live);
            bad.read(path);
        } catch (const std::runtime_error& e) {
            rejected = std::string(e.what()).find("duplicate candidate edge") != std::string::npos;
        }
        require(rejected, "duplicate edge was not rejected");
    }
}

void checkCancellation(const ps::Sim& live) {
    // Cancel during a read, before the invalid trailer. A current
    // caller must still see that error. No sleeps or thread timing.
    const auto source = std::filesystem::absolute("stale.network").string();
    std::ofstream file(source);
    for (int i = 0; i < 2048; ++i) file << "# unused record\n";
    file << "STEP 0.5\n";
    file.close();
    require(bool(file), "could not write cancellation fixture");
    int calls = 0;
    ps::updates::NetworkDraft obsolete(live);
    require(!obsolete.read(source, [&] { return ++calls >= 2; }) && calls == 2, "read ignored cancellation");
    ps::Sim target(ps::Options{});
    uint32_t crc = 0;
    require(!obsolete.take(live, target, source, crc, nullptr), "cancelled draft was eligible for publication");
    bool refused = false;
    try {
        ps::updates::NetworkDraft current(live);
        current.read(source);
    } catch (const std::runtime_error& error) {
        refused = std::string(error.what()).find("expected network-only") != std::string::npos;
    }
    require(refused, "invalid current candidate accepted");
    const auto good = std::filesystem::absolute("without.network").string();
    ps::updates::NetworkDraft ready(live);
    require(ready.read(good), "uncontested draft cancelled");
    require(ready.take(live, target, good, crc, nullptr), "complete draft not delivered");
    require(!ready.take(live, target, good, crc, nullptr), "draft delivered twice");
}

// A chain longer than a small worker stack can hold recursively. Two
// lanes target the same next edge. Discovery must suppress duplicates.
void checkLongChain() {
    constexpr int count = 12000;
    ps::Sim sim(ps::Options{});
    auto& net = sim.net;
    net.edges.resize(count);
    net.lanes.resize(count * 2);
    for (int i = 0; i < count; ++i) {
        auto& e = net.edges[i];
        e.hasLaneChanger = true;
        for (int lane : {2 * i, 2 * i + 1}) {
            e.lanes.push_back(lane);
            net.lanes[lane].edge = i;
            if (i + 1 == count) continue;
            net.lanes[lane].links.push_back(int(net.links.size()));
            auto& link = net.links.emplace_back();
            link.laneBefore = lane;
            link.lane = lane + 2;
            link.state = ps::LS_MAJOR;
        }
        if (i) e.predecessors.push_back(i - 1);
    }
    sim.computeEdgeLevels();
    require(sim.edgesByColor.size() == 4, "invalid coloring on a corridor");
    for (int i = 0; i < count; ++i)
        require(sim.edgeLevel[i] == count - 1 - i, "invalid corridor dependency level");
    require(sim.lcNbr[0] == std::vector<int>({1, 2, 3}), "duplicate or out-of-order neighbor");
    // Body and shadow reference the same edges. Each pair counts
    // once, including when a long footprint forces the serial path.
    sim.kin.resize(1);
    auto& k = sim.kin.front();
    k.lane = 0;
    k.shadowLane = 1;
    sim.lcSchedPos.assign(count, 0);
    for (int i = 1; i < count; ++i) {
        k.further.push_back(2 * i);
        k.shadowFurther.push_back(2 * i + 1);
    }
    std::vector<std::atomic<bool>> conflicts(2);
    for (auto& item : conflicts) item.store(false);
    sim.checkLCSchedule(0, conflicts);
    require(sim.lcMaxSpanEdges == count && conflicts[0] && !conflicts[1], "oversized footprint stages");
    require(sim.nLcScheduleConflicts == 1LL * count * (count - 1) / 2, "duplicate shadow counts");
    for (int i = 0; i < count; ++i) sim.lcSchedPos[i] = i < 2 ? 1 : -1;
    sim.nLcScheduleConflicts.store(0);
    conflicts[0].store(false);
    sim.checkLCSchedule(0, conflicts);
    require(!conflicts[0] && conflicts[1] && sim.nLcScheduleConflicts == 1, "inactive oversized footprint");
}
}  // namespace

int main(int argc, char** argv) try {
    require(argc == 2, "pass the grid3x3 scene and run in a temporary directory");
    checkActivationOrder();
    checkLongChain();
    checkShapeFields();
    writeGrid(argv[1]);
    checkRouting(0, 0);
    checkRouting(12, 0);
    checkRouting(12, 0.25);
    checkRoutingDeadlines();
    checkSharedDestination();
    ps::Options opt;
    opt.embedded = opt.sumoMode = true;
    opt.threads = 4;
    ps::Sim sim(opt);
    sim.load("initial.psim2");
    checkCancellation(sim);
    checkDraftOrder(sim);
    sim.beginRun();
    int crossing = 0, waiting = 0;
    while (!crossing || !waiting) {
        require(!sim.advance(), "expected passing and waiting registrations in the grid");
        crossing = waiting = 0;
        for (const auto& list : sim.approaching)
            for (const auto& a : list)
                if (sim.veh.at(a.veh).status == ps::VehStatus::RUNNING) ++(a.willPass ? crossing : waiting);
    }
    const auto before = sim.approaching;
    ps::NetworkRequest request;
    request.path = "without.network";
    request.base = sim.net.version;
    request.mode = "dryRun";
    ps::updates::Preview preview;
    auto apply = [&](const std::string& status) {
        const auto reply = ps::updates::publish(sim, request, preview, false);
        require(reply.find("\"status\":\"" + status + "\"") != std::string::npos, reply);
    };
    apply("preview");
    require(sim.net.laneIdx.at("side_0") == 0, "preview changed the live scene");
    request.mode = "publish";
    apply("published");
    require(!sim.net.laneIdx.count("side_0"), "detached lane was not removed");
    // The extra road has no links of its own, so link IDs are unchanged.
    for (int link = 0; link < int(before.size()); ++link) {
        for (auto a : before[link]) {
            if (sim.veh.at(a.veh).status != ps::VehStatus::RUNNING) continue;
            require(a.lane > 0, "unexpected departure lane");
            --a.lane;
            const auto* now = sim.approachOf(link, a.veh);
            require(now && fields(*now) == fields(a), a.willPass ? "lost commitment" : "lost waiting registration");
        }
    }
    // A completed proposal must be reversible even if the receipt sink
    // fails only after building the new allowed lanes and vehicle choices.
    ps::NetworkRequest access;
    access.base = sim.net.version;
    access.permissions = {{"A1B1_0", "bus"}, {"B1C1_0", "none"}};
    const auto original = ps::state::encode(sim);
    access.mode = "dryAccess";
    const auto trial = ps::updates::publish(sim, access, preview);
    require(trial.find("\"status\":\"preview\"") != std::string::npos, trial);
    require(original == ps::state::encode(sim), "preview changed live state");
    access.mode = "access";
    auto& log = sim.netUpdates->receipts;
    log.open("failed-receipts");
    require(log.is_open(), "cannot create failing receipt stream");
    log.setstate(std::ios::badbit);
    bool rejected = false;
    try {
        ps::updates::publish(sim, access, preview);
    } catch (const std::runtime_error& error) {
        rejected = std::string(error.what()).find("receipt") != std::string::npos;
    }
    log.close();
    require(rejected && original == ps::state::encode(sim), "receipt failure changed live state");
    for (int v : sim.running) sim.removeApproaches(v);
    for (const auto& list : sim.approaching) require(list.empty(), "vehicle removal left a stale registration");
    sim.finishRun();
    std::cout << "passing=" << crossing << " waiting=" << waiting << " stale=0\n";
    return 0;
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
}
