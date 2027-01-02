// Engine argument parsing for both the standalone binary and the optional library.
#include "options.hpp"
#include "scene.hpp"
#include "native_csv.hpp"
#include <fstream>
#include <sstream>

// a list of vehicle classes (comma or space separated)
static ps::SVCPermissions parseClasses(const std::string& s) {
    ps::SVCPermissions p = 0;
    std::string cur;
    for (char c : s + ",") {
        if (c == ',' || c == ' ') {
            if (!cur.empty()) {
                p |= ps::vclassFromName(cur);
            }
            cur.clear();
        } else {
            cur += c;
        }
    }
    return p;
}


static double reportPeriod(const std::string& value, const std::string& option) {
    const double seconds = ps::sceneNumber(value, option.c_str());
    if (!ps::validReportPeriod(seconds))
        throw std::runtime_error(option + " must be disabled or round to a positive millisecond interval");
    return seconds;
}

static void readOptions(ps::Options& o, int argc, const char* const* argv) {
    using namespace ps;
    for (int i = 0; i < argc; ++i) {
        const int first = i;
        const std::string a = argv[i];
        auto next = [&]() {
            if (i + 1 >= argc) {
                throw std::runtime_error("missing value for option " + a);
            }
            return std::string(argv[++i]);
        };
        if (a == "--sumo-mode") o.sumoMode = true;
        else if (a == "--protect-state-input") o.state.inputs.push_back(next());
        else if (a == "--save-state.rng") o.state.rng = true;
        else if (a == "--save-state.transportables") o.state.transportables = true;
        else if (a == "--save-state.constraints") o.state.constraints = true;
        else if (a.rfind("--save-state.", 0) == 0 || a == "--load-state" || a.rfind("--load-state.", 0) == 0)
            o.state.parse(a, next());
        else if (a == "--no-warnings") o.noWarnings = true;
        else if (a == "--parallel-min-vehicles") {
            o.parallelMinVehicles = std::stoi(next());
            if (o.parallelMinVehicles < 0) throw std::runtime_error("negative --parallel-min-vehicles");
        }
        else if (a == "--tripinfo-output") o.xmlTripPath = next();
        else if (a == "--measurement") o.measurements.push_back(next());
        else if (a == "--measurement-file") {
            std::ifstream input(next());
            if (!input) throw std::runtime_error("cannot open measurement definitions");
            for (std::string line; std::getline(input, line);) o.measurements.push_back(line);
            if (!input.eof()) throw std::runtime_error("cannot read measurement definitions");
        }
        else if (a == "--lc-color") o.lcColor = true;
        else if (a == "--statistic-output") o.xmlStatisticsPath = next();
        else if (a == "--trip-statistics") o.tripStatistics = true;
        else if (a == "--emergencydecel.warning-threshold") o.brakingThreshold = std::stod(next());
        else if (a == "--person-summary-output") o.xmlPersonSummaryPath = next();
        else if (a == "--vehroute-output") o.xmlRoutePath = next();
        else if (a == "--vehroute-output.sorted") o.routeSorted = true;
        else if (a == "--vehroute-output.last-route") o.routeLast = true;
        else if (a == "--vehroute-output.intended-depart") o.routeIntended = true;
        else if (a == "--vehroute-output.route-length") o.routeLength = true;
        else if (a == "--vehroute-output.exit-times") o.routeExits = true;
        else if (a == "--vehroute-output.write-unfinished") o.routeUnfinished = true;
        else if (a == "--vehroute-output.skip-ptlines") o.routeSkipPT = true;
        else if (a == "--sumo-stop-output") o.xmlStopPath = next();
        else if (a == "--lanechange-output") o.xmlChangePath = next();
        else if (a == "--time-to-teleport.disconnected") {
            const auto value = next();
            size_t end;
            const double seconds = std::stod(value, &end);
            if (end != value.size() || !std::isfinite(seconds) || std::abs(seconds) > 9e15)
                throw std::runtime_error("invalid --time-to-teleport.disconnected");
            o.disconnectedTimeout = TIME2STEPS(seconds);
        }
        else if (a == "--time-to-teleport.bidi") o.timeToTeleportBidi = std::stod(next());
        else if (a == "--fcd-output") o.xmlFcdPath = next();
        else if (a == "--fcd-output.acceleration") o.xmlFcdAcceleration = true;
        else if (a == "--summary-output") o.xmlSummaryPath = next();
        else if (a == "--sumo-summary-period") o.xmlSummaryPeriod = optionTime(next(), a.c_str());
        else if (a == "--listen-fd") o.listenFd = std::stoi(next());
        else if (a == "--remote-port") {
            o.remotePort = std::stoi(next());
            if (o.remotePort < 0 || o.remotePort > 65535) throw std::runtime_error("invalid --remote-port");
        } else if (a == "--waiting-time-memory") {
            o.waitingMemory = optionTime(next(), a.c_str());
            if (o.waitingMemory < 0) throw std::runtime_error("negative --waiting-time-memory");
        }
        else if (a == "--seed") o.seed = std::stoull(next());
        else if (a == "--threads") o.threads = std::stoi(next());
        else if (a == "--begin") { o.begin = STEPS2TIME(optionTime(next(), a.c_str())); o.state.beginSet = true; }
        else if (a == "--end") o.end = STEPS2TIME(optionTime(next(), a.c_str()));
        else if (a == "--out") o.outPrefix = next();
        else if (a == "--time-to-teleport") o.timeToTeleport = std::stod(next());
        else if (a == "--ignore-junction-blocker") o.ignoreJunctionBlocker = std::stod(next());
        else if (a == "--time-to-impatience") o.timeToImpatience = std::stod(next());
        else if (a == "--fcd") o.fcd = true;
        else if (a == "--fcd-stdout") o.fcdStdout = true;
        else if (a == "--fcd-buffered") o.fcdBuffered = true;
        else if (a == "--fcd-events") o.fcdEvents = true;
        else if (a == "--fcd-edit-events") o.fcdEditEvents = o.fcdEvents = true;
        else if (a == "--device.fcd.begin") o.fcdBegin = optionTime(next(), "FCD begin");
        else if (a == "--device.fcd.period") o.fcdPeriod = optionTime(next(), "FCD period");
        else if (a == "--tripinfo-unfinished") o.tripinfoUnfinished = true;
        else if (a == "--with-taz") o.withTaz = true;
        else if (a == "--stop-output") o.stopOutput = true;
        else if (a == "--railsignal-block-output") o.railsignalBlockOutput = true;
        else if (a == "--deadlock-output") o.deadlockOutput = true;
        else if (a == "--railsignal-vehicle-output") o.railsignalVehicleOutput = true;
        else if (a == "--no-internal-links") {}  // (the converted network has no internal lanes, see psim2net.py)
        else if (a == "--no-lc-output") o.lcOutput = false;
        else if (a == "--gzip") o.gzip = true;
        else if (a == "--deterministic-speedfactor") o.deterministicSpeedFactor = true;
        else if (a == "--trace") o.trace = next();
        else if (a == "--sumo-order" || a == "--ordered-parallel") o.sumoOrder = true;
        else if (a == "--grouped-parallel") o.groupedParallel = o.sumoOrder = true;
        else if (a == "--reference-random") o.referenceRandom = true;
        else if (a == "--step-method.ballistic") {
            ps::BALLISTIC = true;
            if (i + 1 < argc) {
                const std::string value = argv[i + 1];
                if (value == "true" || value == "1" || value == "false" || value == "0") {
                    ps::BALLISTIC = value == "true" || value == "1";
                    ++i;
                }
            }
            o.ballisticSet = true;
        } else if (a == "--default.action-step-length") {
            o.defaultActionStepLength = std::stod(next());
            o.defaultActionStepLengthSet = true;
        }
        else if (a == "--lc-levels") o.lcLevels = true;
        else if (a == "--lc-single") o.lcSingle = true;
        else if (a == "--lc-dyncolor") o.lcDynColor = true;
        else if (a == "--edgedata-period") o.edgedataPeriod = reportPeriod(next(), a);
        else if (a == "--psim2.access-check") {
            const auto mode = next();
            using Mode = Options::AccessCheck;
            if (mode == "auto") o.accessCheck = Mode::Auto;
            else if (mode == "full") o.accessCheck = Mode::Full;
            else if (mode == "indexed") o.accessCheck = Mode::Indexed;
            else if (mode == "verify") o.accessCheck = Mode::Verify;
            else throw std::runtime_error("--psim2.access-check expects auto, full, indexed or verify");
        }
        else if (a == "--psim2.net-updates") o.netUpdatesFile = next();
        else if (a == "--psim2.net-receipts") o.netReceiptsFile = next();
        else if (a == "--edits") o.editsFile = next();
        else if (a == "--extrapolate-departpos") o.extrapolateDepartPos = true;
        else if (a == "--summary-period") o.summaryPeriod = reportPeriod(next(), a);
        else if (a.rfind("--pedestrian.", 0) == 0) o.pedOptions.emplace_back(a.substr(2), next());
        else if (a == "--device.rerouting.probability") o.rerouteProb = std::stod(next());
        else if (a == "--device.rerouting.period") o.reroutePeriod = std::stod(next());
        else if (a == "--device.rerouting.railsignal") o.rerouteRailSignal = true;
        else if (a == "--device.rerouting.explicit") {
            std::stringstream ss(next());
            std::string id;
            while (std::getline(ss, id, ',')) {
                o.rerouteExplicit.push_back(id);
            }
        }
        else if (a == "--device.rerouting.pre-period") o.reroutePrePeriod = std::stod(next());
        else if (a == "--route-steps") o.routeSteps = std::stod(next());
        else if (a == "--device.rerouting.adaptation-interval") o.adaptInterval = std::stod(next());
        else if (a == "--device.rerouting.adaptation-steps") o.adaptSteps = std::stoi(next());
        else if (a == "--device.rerouting.adaptation-weight") o.adaptWeight = std::stod(next());
        else if (a == "--device.rerouting.threshold.factor") o.rerouteThresholdFactor = std::stod(next());
        else if (a == "--device.rerouting.mode") o.routingMode = std::stoi(next());
        else if (a == "--sumo-seed") o.sumoSeed = std::stoi(next());
        else if (a == "--weights.random-factor") o.weightsRandomFactor = std::stod(next());
        else if (a == "--weights.random-factor.dynamic") o.weightsRandomDynamic = true;
        else if (a == "--weights.priority-factor") o.weightsPriorityFactor = std::stod(next());
        else if (a == "--weights.separate-turns") o.weightsSeparateTurns = std::stod(next());
        else if (a == "--device.rerouting.init-with-loaded-weights") o.initWithLoadedWeights = true;
        else if (a == "--device.rerouting.bike-speeds") o.bikeSpeeds = true;
        else if (a == "--device.rerouting.threshold.constant") o.rerouteThresholdTime = std::stod(next());
        else if (a == "--device.rerouting.synchronize") o.rerouteSynchronize = next() == "true";
        else if (a == "--weights.minor-penalty") o.minorPenalty = std::stod(next());
        else if (a == "--ignore-route-errors") o.ignoreRouteErrors = true;
        else if (a == "--emergency-insert") o.emergencyInsert = true;
        else if (a == "--lanechange.overtake-right") o.overtakeRight = true;
        else if (a == "--tls.all-off") o.tlsAllOff = true;
        else if (a == "--tls.delay_based.detector-range") {
            o.tlsDelayRange = sceneNumber(next(), "delay detector range");
            if (o.tlsDelayRange <= 0) throw std::runtime_error("expected a positive delay detector range");
        }
        else if (a == "--tls.actuated.jam-threshold") o.tlsJamThreshold = std::stod(next());
        else if (a == "--tls.actuated.detector-length") o.tlsDetectorLength = std::stod(next());
        else if (a == "--use-stop-started") o.useStopStarted = true;
        else if (a == "--time-to-teleport.remove") o.removeGridlocked = true;
        else if (a == "--lanechange.duration") o.laneChangeDuration = optionTime(next(), a.c_str());
        else if (a == "--lateral-resolution") o.lateralResolution = std::stod(next());
        else if (a == "--max-depart-delay") o.maxDepartDelay = optionTime(next(), a.c_str());
        else if (a == "--max-num-vehicles") o.maxNumVehicles = std::stoi(next());
        else if (a == "--collision.stoptime") {
            o.collisionStopTime = optionTime(next(), "collision stop time");
            if (o.collisionStopTime < 0) throw std::runtime_error("negative --collision.stoptime");
        }
        else if (a == "--collision.mingap-factor") o.collisionMinGapFactor = std::stod(next());
        else if (a == "--collision.check-junctions") o.checkJunctions = true;
        else if (a == "--collision.check-junctions.mingap") o.checkJunctionsMinGap = std::stod(next());
        else if (a == "--startup-wait-threshold") o.startupWaitThreshold = optionTime(next(), a.c_str());
        else if (a == "--persontrip.transfer.car-walk" || a == "--persontrip.transfer.taxi-walk"
                 || a == "--persontrip.transfer.walk-taxi") {
            std::vector<std::string>& list = a == "--persontrip.transfer.car-walk" ? o.carWalk
                                             : (a == "--persontrip.transfer.taxi-walk" ? o.taxiWalk : o.walkTaxi);
            list.clear();
            std::string v = next();
            std::replace(v.begin(), v.end(), ',', ' ');
            std::stringstream ss(v);
            std::string item;
            while (ss >> item) {
                list.push_back(item);
            }
        }
        else if (a == "--persontrip.taxi.waiting-time") o.taxiWait = std::stod(next());
        else if (a == "--persontrip.walkfactor") o.walkFactor = std::stod(next());
        else if (a == "--persontrip.walk-opposite-factor") o.walkOppositeFactor = std::stod(next());
        else if (a == "--persontrip.ride-public-line") o.ridePublicLine = next() == "true";
        else if (a == "--weights.turnaround-penalty") o.turnaroundPenalty = std::stod(next());
        else if (a == "--time-to-teleport.railsignal-deadlock") o.timeToTeleportRSDeadlock = std::stod(next());
        else if (a == "--time-to-teleport.remove-constraint") o.removeConstraint = true;
        else if (a == "--eager-insert") o.eagerInsert = true;
        else if (a == "--insertion-checks") o.insertionChecks = ps::parseInsertionChecks(next());
        else if (a == "--collision.action") {
            o.collisionAction = next();
            if (o.collisionAction != "teleport" && o.collisionAction != "warn" && o.collisionAction != "none") {
                throw std::runtime_error("unsupported collision.action " + o.collisionAction);
            }
        }
        else if (a == "--railsignal.max-block-length") o.railMaxBlockLength = std::stod(next());
        else if (a == "--railsignal.moving-block.max-dist") o.railMovingBlockMaxDist = std::stod(next());
        else if (a == "--railway.max-train-length") o.railMaxTrainLength = std::stod(next());
        else if (a == "--weights.reversal-penalty") o.reversalPenalty = std::stod(next());
        else if (a == "--railsignal-moving-block") o.railMovingBlock = true;
        else if (a == "--railsignal.default-classes") o.railSignalizedClasses = parseClasses(next());
        else if (a == "--railsignal.moving-block.default-classes") o.railMovingBlockClasses = parseClasses(next());
        else {
            throw std::runtime_error("unknown option " + a);
        }
        o.given.emplace_back(argv + first, argv + i + 1);
    }
}

void ps::applyOption(Options& o, const std::vector<std::string>& given) {
    std::vector<const char*> values;
    for (const std::string& value : given) values.push_back(value.c_str());
    readOptions(o, static_cast<int>(values.size()), values.data());
}

void ps::parseOptions(Options& o, int argc, const char* const* argv) {
    // One simulation at a time. Do not inherit timestep or integration mode from a previous episode.
    DELTA_T = 1000;
    TS = 1.;
    BALLISTIC = false;
    readOptions(o, argc, argv);
    // MSFrame::checkOptions sets a default only while the option is still
    // writable. An explicit -1 therefore differs from an omitted origin.
    if (!std::isfinite(o.begin) || std::abs(o.begin) >= STEPS2TIME(TIME_MAX))
        throw std::runtime_error("invalid --begin");
    if (std::none_of(o.given.begin(), o.given.end(), [](const auto& arg) {
            return arg.front() == "--device.fcd.begin";
        })) o.fcdBegin = TIME2STEPS(o.begin);
    if (o.fcdBuffered && ((!o.fcd && !o.fcdStdout) || o.gzip || o.sumoMode))
        throw std::runtime_error("--fcd-buffered requires plain native --fcd or --fcd-stdout");
    if (o.fcdStdout) {
        // Reserve one plain CSV stream. Embedded and SUMO clients own
        // their standard descriptors and have separate XML transports.
        if (o.sumoMode || o.fcd || o.gzip)
            throw std::runtime_error("--fcd-stdout requires native mode without --fcd or --gzip");
        for (const auto& path : {o.xmlFcdPath, o.xmlTripPath, o.xmlSummaryPath, o.xmlStatisticsPath,
                                o.xmlRoutePath, o.xmlChangePath, o.xmlStopPath, o.xmlPersonSummaryPath})
            if (path == "stdout") throw std::runtime_error("--fcd-stdout conflicts with XML on stdout");
        for (const auto& item : o.measurements)
            if (Measurements::destination(item) == "stdout")
                throw std::runtime_error("--fcd-stdout conflicts with measurements on stdout");
    }
    if (!o.netReceiptsFile.empty() && o.netUpdatesFile.empty())
        throw std::runtime_error("--psim2.net-receipts requires --psim2.net-updates");
    if (!o.state.files.empty() && o.state.times.size() != o.state.files.size())
        throw std::runtime_error("Wrong number of state file names!");
    if (o.xmlFcdAcceleration && (o.lateralResolution > 0 || o.laneChangeDuration > 0))
        throw std::runtime_error("--fcd-output.acceleration currently requires discrete lane changes.");
    // MSDevice_Routing::checkOptions
    if (o.adaptInterval < 0) {
        throw std::runtime_error("Negative value for device.rerouting.adaptation-interval!");
    }
    if (o.referenceRandom && !o.sumoOrder)
        throw std::runtime_error("--reference-random requires --sumo-order, --ordered-parallel or --grouped-parallel");
    // Mixing the single-stage and ordered/level sweeps would evaluate
    // the same occupied edges twice. Validate before opening outputs.
    const int schedules = int(o.sumoOrder) + int(o.lcColor) + int(o.lcSingle) + int(o.lcLevels) + int(o.lcDynColor);
    if (schedules > 1) throw std::runtime_error("conflicting lane change schedules");
    if (o.sumoOrder) {
        const auto supplied = [&](const char* name) {
            return std::any_of(o.given.begin(), o.given.end(), [name](const auto& arg) { return arg.front() == name; });
        };
        const bool orderedWorkers = supplied("--ordered-parallel");
        if (int(orderedWorkers) + int(o.groupedParallel) + int(supplied("--sumo-order")) > 1)
            throw std::runtime_error("conflicting lane change schedules");
        if (!orderedWorkers && !o.groupedParallel) o.threads = 1;
    }
    if (o.sumoMode) {
        o.lcOutput = !o.xmlChangePath.empty();
        o.stopOutput = !o.xmlStopPath.empty() || !o.xmlRoutePath.empty();
        o.summaryPeriod = 0;
    }
}
