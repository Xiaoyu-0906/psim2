// Native checkpoints. The scene supplies static routers and output handles.
// Decode and validate all owning data before swapping any live member.
#include "state.hpp"
#include "state_codec.hpp"
#include "options.hpp"
#include <set>
#include <utility>
#include <zlib.h>

namespace ps::state {
namespace {
constexpr uint32_t revision = 3;
void record(Codec& a, Sim& s) {
    uint32_t magic = 0x5053494d, version = revision;
    static_assert(sizeof(int) == 4 && sizeof(size_t) == 8 && sizeof(Time) == 8 && sizeof(double) == 8);
    Time delta = DELTA_T;
    bool ballistic = BALLISTIC;
    uint32_t scene = s.sceneCRC;
    a(magic, version, delta, ballistic, scene);
    require(magic == 0x5053494d, "incompatible format");
    if (version != revision) {
        throw std::runtime_error("state: saved in format " + std::to_string(version) + ", this version of psim2 reads format "
                                 + std::to_string(revision));
    }
    require(delta == DELTA_T && ballistic == BALLISTIC, "step length or integration method differs");
    require(scene == s.sceneCRC, "scene fingerprint mismatch");
    visitOptions([&](auto member) { a(s.opt.*member); });
    visitSim([&](auto member) { a(s.*member); }, &a);
    auto& m = s.sensors;
    a(m.signals, m.means, m.loops, m.loopIdx, m.loopsByLane);
    bool turns = bool(s.rtTurnTT);
    a(turns);
    if (turns) {
        if (a.loading()) {
            s.rtTurnTT.reset(new std::atomic<long long>[s.net.edges.size()]);
            s.rtTurnCount.reset(new std::atomic<long long>[s.net.edges.size()]);
        }
        for (size_t i = 0; i < s.net.edges.size(); ++i) a(s.rtTurnTT[i], s.rtTurnCount[i]);
    }
    a.finish();
}

template<class T> void exchangeValue(T& x, T& y) noexcept {
    static_assert(std::is_nothrow_swappable_v<T>);
    using std::swap;
    swap(x, y);
}
template<class T> void exchangeValue(std::atomic<T>& x, std::atomic<T>& y) noexcept { x.store(y.load()); }

template<class T> void bind(std::vector<T>& next, const std::vector<T>& live) {
    require(next.size() == live.size(), "measurement configuration differs");
    for (size_t i = 0; i < next.size(); ++i) next[i].out = live[i].out;
}

void validate(Sim& x, const Sim& s, Time time) {
    require(x.now == time && x.step >= 0 && x.now >= 0, "clock mismatch");
    const size_t n = x.veh.size();
    require(n == x.kin.size() && x.scheduledVehicles <= n && x.nextToLoad <= x.scheduledVehicles,
            "inconsistent vehicle table");
    require(x.net.lanes.size() == x.lanes.size() && x.net.edges.size() == x.edgesRT.size()
            && x.net.tls.size() == x.tlsRT.size() && x.net.links.size() == x.approaching.size(),
            "inconsistent network tables");
    for (size_t i = 0; i < n; ++i) {
        const auto& v = x.veh[i];
        const auto& k = x.kin[i];
        require(size_t(k.type) < x.types.size() && size_t(v.route) < x.routes.size(), "invalid type or route");
        if (v.status == VehStatus::RUNNING)
            require(size_t(k.lane) < x.lanes.size() && size_t(v.routeIdx) < x.routes[v.route].size(), "invalid running vehicle");
    }
    for (int i : x.running) require(size_t(i) < n, "invalid running index");
    for (int i : x.pending) require(size_t(i) < n, "invalid pending index");
    for (const auto& lane : x.lanes)
        for (int i : lane.vehs) require(size_t(i) < n, "invalid lane occupant");
    auto& m = x.sensors;
    bind(m.loops, s.sensors.loops);
    bind(m.signals, s.sensors.signals);
    bind(m.means, s.sensors.means);
    for (size_t i = 0; i < m.signals.size(); ++i)
        require(m.signals[i].signal == s.sensors.signals[i].signal, "signal definition differs");
    for (size_t i = 0; i < m.loops.size(); ++i) {
        const auto& a = m.loops[i];
        const auto& b = s.sensors.loops[i];
        require(a.id == b.id && a.lane == b.lane && a.pos == b.pos && a.end == b.end
                && a.period == b.period && a.types == b.types, "loop definition differs");
    }
    for (size_t i = 0; i < m.means.size(); ++i) {
        const auto& a = m.means[i];
        const auto& b = s.sensors.means[i];
        require(a.id == b.id && a.edges == b.edges && a.period == b.period && a.lanes == b.lanes
                && a.types == b.types && a.attributes == b.attributes && a.end == b.end
                && a.threshold == b.threshold && a.relative == b.relative && a.minimum == b.minimum
                && a.cap == b.cap && a.defaults == b.defaults && a.exclude == b.exclude,
                "interval definition differs");
    }
}

// The settings given to this run hold after loading, as in SUMO. Settings that were not given come from the
// saved run. Settings that shape the saved vehicles and queues must agree.
void chooseSettings(Sim& x, const Sim& s, bool savedRandom) {
    const Options& run = s.started;
    Options& saved = x.opt;
    std::set<std::string> given;
    for (const auto& option : run.given) given.insert(option.front());
    const uint64_t seed = saved.seed;
    const int sumoSeed = saved.sumoSeed;
    auto take = [&](const char* name, auto member) {
        if (given.count(name)) saved.*member = run.*member;
    };
    if (!savedRandom) {
        take("--seed", &Options::seed);
        take("--sumo-seed", &Options::sumoSeed);
    }
    take("--time-to-teleport", &Options::timeToTeleport);
    take("--time-to-teleport.bidi", &Options::timeToTeleportBidi);
    take("--time-to-teleport.disconnected", &Options::disconnectedTimeout);
    take("--time-to-teleport.railsignal-deadlock", &Options::timeToTeleportRSDeadlock);
    take("--time-to-teleport.remove", &Options::removeGridlocked);
    take("--time-to-teleport.remove-constraint", &Options::removeConstraint);
    take("--time-to-impatience", &Options::timeToImpatience);
    take("--ignore-junction-blocker", &Options::ignoreJunctionBlocker);
    take("--collision.action", &Options::collisionAction);
    take("--collision.mingap-factor", &Options::collisionMinGapFactor);
    take("--collision.check-junctions", &Options::checkJunctions);
    take("--collision.check-junctions.mingap", &Options::checkJunctionsMinGap);
    take("--emergencydecel.warning-threshold", &Options::brakingThreshold);
    take("--startup-wait-threshold", &Options::startupWaitThreshold);
    take("--lanechange.overtake-right", &Options::overtakeRight);
    take("--max-depart-delay", &Options::maxDepartDelay);
    take("--max-num-vehicles", &Options::maxNumVehicles);
    take("--emergency-insert", &Options::emergencyInsert);
    take("--eager-insert", &Options::eagerInsert);
    take("--insertion-checks", &Options::insertionChecks);
    take("--tripinfo-unfinished", &Options::tripinfoUnfinished);
    take("--sumo-summary-period", &Options::xmlSummaryPeriod);
    take("--summary-period", &Options::summaryPeriod);
    const Options unset;
    visitOptions([&](auto member) {
        using Value = std::remove_reference_t<decltype(saved.*member)>;
        if constexpr (std::is_same_v<Value, double>) {
            // --begin only counts with an offset, the edge data period has its own check, the SUMO mode has no summary table
            if (member == &Options::begin || member == &Options::edgedataPeriod || member == &Options::summaryPeriod) return;
        }
        if constexpr (std::is_same_v<Value, uint64_t>) {
            if (member == &Options::seed) return;
        }
        if constexpr (std::is_same_v<Value, int>) {
            if (member == &Options::sumoSeed) return;
        }
        if (run.*member == unset.*member || run.*member == saved.*member) return;
        std::string name = "a setting";
        for (const auto& option : run.given) {
            if (option.front().rfind("--measurement", 0) == 0) continue;
            Options alone;
            applyOption(alone, option);
            if (!(alone.*member == unset.*member)) name = option.front();
        }
        throw std::runtime_error("state: " + name + " differs from the saved run");
    });
    if (saved.seed == seed && saved.sumoSeed == sumoSeed) return;
    // Another seed: the vehicles that are not built yet draw their properties again.
    for (size_t i = 0; i < x.scheduledVehicles; ++i) {
        Veh& v = x.veh[i];
        if (v.status != VehStatus::PENDING || !((i >= x.buildCursor && i < x.fileVehicles) || (v.fromFlow() && i >= x.nextToLoad)))
            continue;
        const VType& type = x.types[x.kin[i].type];
        if (!v.speedFactorGiven && !saved.deterministicSpeedFactor)
            v.speedFactor = sampleSpeedFactor(type, saved.seed, static_cast<int>(i), RP_SPEEDFACTOR);
        v.randomSeed = sumoMurmur3(v.id, saved.sumoSeed);
        x.resolveArrival(static_cast<int>(i));
    }
}

void commit(Sim& s, Sim& x) noexcept {
    visitOptions([&](auto member) { exchangeValue(s.opt.*member, x.opt.*member); });
    visitSim([&](auto member) { exchangeValue(s.*member, x.*member); });
    s.rtTurnTT.swap(x.rtTurnTT);
    s.rtTurnCount.swap(x.rtTurnCount);
    auto& m = s.sensors;
    m.signals.swap(x.sensors.signals);
    m.means.swap(x.sensors.means);
    m.loops.swap(x.sensors.loops);
    m.loopIdx.swap(x.sensors.loopIdx);
    m.loopsByLane.swap(x.sensors.loopsByLane);
    // Worker partition sizes can differ across sessions.
    s.approachParts = s.approachNLinks = 0;
    s.approachBuckets.clear();
    s.approachTouchedOf.clear();
    s.trackAccumulatedWaiting |= s.opt.state.scheduled() || s.opt.interactive();
    // changeLanes sizes the pending queues when rebuilding its edge index.
    // A reset to step zero may have no queues yet, even on the same graph.
    s.lcSched.clear();
    s.lcSchedPos.clear();
    s.lcEdgeMark.clear();
    s.laneLock.clear();
    s.laneTouched.clear();
}
}  // namespace

std::string encode(Sim& s) {
    std::string raw;
    Codec writer(raw);
    record(writer, s);
    uLongf size = compressBound(raw.size());
    std::string compressed(sizeof(uint32_t) + size, '\0');
    const uint32_t length = static_cast<uint32_t>(raw.size());
    std::memcpy(compressed.data(), &length, sizeof(length));
    require(compress2(reinterpret_cast<Bytef*>(compressed.data() + sizeof(length)), &size,
                      reinterpret_cast<const Bytef*>(raw.data()), length, Z_BEST_SPEED) == Z_OK, "compression failed");
    compressed.resize(sizeof(length) + size);
    return compressed;
}

std::string metadata(const Sim& s) {
    return "revision=" + std::to_string(revision) + " network=" + std::to_string(s.net.version)
        + " scene=" + std::to_string(s.sceneCRC);
}

void restore(Sim& s, const std::string& image, Time time, const std::string& header) {
    uint32_t length = 0;
    require(image.size() > sizeof(length), "missing image");
    std::memcpy(&length, image.data(), sizeof(length));
    require(length > 0 && length <= maxImage, "invalid checkpoint size");
    uLongf size = length;
    std::string raw(length, '\0');
    require(uncompress(reinterpret_cast<Bytef*>(raw.data()), &size,
                       reinterpret_cast<const Bytef*>(image.data() + sizeof(length)), image.size() - sizeof(length)) == Z_OK
            && size == length, "damaged checkpoint");
    Options options = s.opt;
    options.threads = 1;
    Sim next(options);
    next.sceneCRC = s.sceneCRC;
    Codec reader(std::as_const(raw));
    record(reader, next);
    const auto expected = metadata(next);
    require(header == expected || header == expected + " counterSeed=" + std::to_string(next.opt.seed),
            "state header does not match image");
    require(next.opt.edgedataPeriod == s.opt.edgedataPeriod, "edge data period differs");
    const Options& o = next.opt;
    require(next.trackActiveList || !(o.sumoOrder || (o.sumoMode && !o.lcColor && !o.lcLevels && !o.lcSingle && !o.lcDynColor)),
            "saved with the lane-change schedule of the native engine");
    chooseSettings(next, s, header != expected);
    install(s, next, time);
}

void install(Sim& s, Sim& next, Time time) {
    validate(next, s, time);
    next.net.computeAllowedLanes();
    if (s.opt.state.offsetSet && s.opt.state.beginSet) next.opt.begin = s.opt.begin;
    adjust(next, time);
    commit(s, next);
}
}  // namespace ps::state
