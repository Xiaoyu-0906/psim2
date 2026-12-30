// Check both halves of a junction registration at a live publication boundary.
// The public grid supplies real requests and lane changes, without private inputs.
#include "net_update.hpp"

#include <iostream>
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
    std::ofstream initial("initial.psim2"), candidate("without.network");
    bool network = false;
    for (std::string line; std::getline(source, line);) {
        if (line.rfind("NETVERSION ", 0) == 0) network = true;
        if (line.rfind("ROUTE ", 0) == 0) network = false;
        if (network) candidate << line << '\n';
        initial << line << '\n';
        if (line.rfind("NETVERSION ", 0) == 0) {
            initial << "EDGE side normal left right -1 -\n"
                       "LANE side_0 side 0 10 20 3.2 8589934591 8589934591 8589934591 0,500;20,500\n";
        }
        if (line.rfind("JUNC A0 ", 0) == 0)
            initial << "JUNC left dead_end - -\nJUNC right dead_end side_0 -\n";
    }
    initial.close();
    candidate.close();
    require(source.eof() && initial && candidate, "fixture creation failed");
}
}  // namespace

int main(int argc, char** argv) try {
    require(argc == 2, "pass the grid3x3 scene and run in a temporary directory");
    writeGrid(argv[1]);
    ps::Options opt;
    opt.embedded = opt.sumoMode = true;
    opt.threads = 4;
    ps::Sim sim(opt);
    sim.load("initial.psim2");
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
    for (int v : sim.running) sim.removeApproaches(v);
    for (const auto& list : sim.approaching) require(list.empty(), "vehicle removal left a stale registration");
    sim.finishRun();
    std::cout << "passing=" << crossing << " waiting=" << waiting << " stale=0\n";
    return 0;
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
}
