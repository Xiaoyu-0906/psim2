// psim2 command line.
#include <algorithm>
#include <cstdio>
#include <csignal>
#include <cstring>
#include <stdexcept>
#include <string>

#include "options.hpp"
#include "traci.hpp"

int main(int argc, char** argv) {
    auto printUsage = [](FILE* out) {
        std::fprintf(out, "usage: psim2 <scenario> [--seed N] [--threads N] [--begin S] [--end S] [--out PREFIX]\n"
                          "  [--time-to-teleport S] [--ignore-junction-blocker S] [--time-to-impatience S] [--fcd | --fcd-stdout] [--fcd-buffered] [--fcd-events | --fcd-edit-events] [--collision.stoptime S] [--stop-output] [--no-lc-output] [--gzip]\n"
                          "  [--deterministic-speedfactor] [--trace VEH] [--sumo-order | --ordered-parallel | --grouped-parallel]\n"
                          "  [--reference-random] (--sumo-order forces one thread)\n"
                          "  [--device.fcd.begin S] [--device.fcd.period S] [--psim2.net-updates FILE] [--psim2.net-receipts FILE]\n"
                          "  [--edgedata-period S] [--summary-period S (0 = off)] [--edits FILE] [--lc-levels|--lc-single] [--parallel-min-vehicles N]\n"
                          "  [--pedestrian.<SUMO option> VALUE] [--device.rerouting.<option> VALUE] [--weights.minor-penalty S]\n"
                          "  [--save-state.times LIST] [--save-state.files LIST] [--save-state.period S] [--save-state.prefix PATH]\n"
                          "  [--load-state FILE] [--load-state.offset S] [--load-state.remove-vehicles IDS]\n"
                          "  [--weights.turnaround-penalty S]\n");
    };
    if (argc < 2) {
        printUsage(stderr);
        return 1;
    }
    if (std::strcmp(argv[1], "-h") == 0 || std::strcmp(argv[1], "--help") == 0) {
        printUsage(stdout);
        return 0;
    }
    ps::Options o;
    try {
        ps::parseOptions(o, argc - 2, argv + 2);
        // A failed consumer must yield an I/O error, including on the
        // first CSV write. Never change a library host's signal policy.
        if ((o.fcdStdout || o.fcdBuffered) && std::signal(SIGPIPE, SIG_IGN) == SIG_ERR)
            throw std::runtime_error("cannot configure the FCD pipe");
        ps::Sim sim(o);
        sim.load(argv[1]);
        if (o.remotePort) ps::runTraci(sim);
        else sim.run();
    } catch (const std::exception& e) {
        std::fprintf(stderr, "%s: %s\n", o.sumoMode ? "Error" : "error", e.what());
        return 1;
    }
    return 0;
}
