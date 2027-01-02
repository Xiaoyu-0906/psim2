// Native checkpoints. The scene supplies static routers and output handles.
// Decode and validate all owning data before swapping any live member.
#include "state.hpp"
#include "net_update.hpp"
#include "lane_geometry.hpp"
#include "state_codec.hpp"
#include "options.hpp"
#include "traci.hpp"
#include "native_csv.hpp"
#include <filesystem>
#include <locale>
#include <sstream>
#include <set>
#include <utility>
#include <zlib.h>

namespace ps::state {
inline void fields(Codec& a, RetiredRoad& x) {
    a(x.key, x.from, x.to);
}
inline void fields(Codec& a, SavedItinerary& x) {
    a(x.edges, x.position, x.time, x.reason);
}
inline void fields(Codec& a, LiveTrip& x) {
    a(x.prefix, x.history, x.origin, x.destination, x.junction, x.lane, x.reason, x.interrupted,
      x.downstream, x.lastPosition, x.since, x.resumed, x.position, x.offRoad, x.circulating, x.requireReturn);
}
inline void fields(Codec& a, LiveTraffic& x) {
    a(x.enabled, x.roam, x.nextKey, x.accessChanged, x.displaced, x.reinserted,
      x.cancelled, x.relocationMeters, x.retired, x.retiredStreams, x.programs, x.trips, x.dormant);
}
inline void fields(Codec& a, NetworkRequest& x) {
    a(x.at, x.deadline, x.base, x.mode, x.path, x.mapping, x.sources, x.migrateOccupied, x.maxDisplacement, x.limits);
    if (x.isAccess()) a(x.permissions);
    if (x.isRestore()) a(x.restoreLanes);
    if (x.isOffsets()) a(x.offsets);
    if (x.isReshape()) a(x.shapes);
}

inline void fields(Codec& a, LaneOffset& x) {
    a(x.original, x.offset);
}

namespace {
constexpr uint32_t sceneRevision = 3;
constexpr uint32_t networkRevision = 4;
constexpr uint32_t collisionRevision = 5;
constexpr uint32_t delayRevision = 6;
constexpr uint32_t combinedRevision = 7;
constexpr uint32_t signalObservationRevision = 8;
constexpr uint32_t permissionRevision = 9;
constexpr uint32_t controlRevision = 10;
constexpr uint32_t randomRevision = 11;
constexpr uint32_t constructionRevision = 12;
constexpr uint32_t offsetRevision = 13;
constexpr uint32_t shapeRevision = 14;
constexpr uint32_t groupRevision = 15;
constexpr uint32_t liveRoadRevision = 16;
constexpr uint32_t waitingWalkRevision = 17;

bool hasWaitingWalk(const Sim& s) {
    for (const auto& p : s.persons) for (const auto& leg : p.plan)
        if (leg.waitingForPath()) return true;
    return false;
}

// Keep the complete v16 record layout for every unaffected scene. The
// sparse suffix identifies stages, including walks after a scheduled ride.
void waitingWalks(Codec& a, Sim& s) {
    std::vector<std::pair<std::pair<int, int>, int>> waiting;
    if (!a.loading()) {
        for (int i = 0; i < int(s.persons.size()); ++i) {
            const auto& plan = s.persons[i].plan;
            for (int j = 0; j < int(plan.size()); ++j)
                if (plan[j].waitingForPath()) waiting.push_back({{i, j}, plan[j].heldDirection});
        }
    }
    a(waiting);
    require(!waiting.empty() && s.netUpdates->live.enabled && !s.pedNonInteracting, "invalid waiting walks");
    std::pair<int, int> last{-1, -1};
    auto& missing = s.netUpdates->live.missingWalkGoals;
    size_t retired = 0;
    for (const auto& [entry, direction] : waiting) {
        require(direction == PED_FORWARD || direction == PED_BACKWARD, "invalid waiting orientation");
        const auto [i, j] = entry;
        require(last < entry && size_t(i) < s.persons.size(), "invalid waiting walker");
        last = entry;
        auto& p = s.persons[i];
        require(!p.terminated && j >= p.step && size_t(j) < p.plan.size(), "invalid waiting stage");
        auto& leg = p.plan[j];
        require(leg.kind == PStage::WALKING && leg.currentInternalEdge < 0 && leg.routeStep >= 0 &&
                leg.route.size() == size_t(leg.routeStep) + 1 &&
                size_t(leg.route.back()) < s.net.edges.size() && s.net.edges[leg.route.back()].isNormal(),
                "invalid waiting sidewalk");
        if (leg.destination == -1) {
            require(j + 1 == int(p.plan.size()) && leg.destinationStop < 0, "missing intermediate target");
            std::string name = a.loading() ? std::string{} : missing.at(i);
            a(name);
            require(!s.net.edgeIdx.count(name) && s.netUpdates->live.retired.count(name),
                    "unknown retired walking goal");
            if (a.loading()) missing.emplace(i, std::move(name));
            ++retired;
        } else require(size_t(leg.destination) < s.net.edges.size() &&
                            s.net.edges.at(leg.destination).isNormal(), "invalid walking goal");
        if (j == p.step) {
            require(size_t(leg.pstate) < s.pstates.size(), "missing waiting position");
            const auto& x = s.pstates[leg.pstate];
            require(!x.dead && x.person == i && size_t(x.lane) < s.net.lanes.size() &&
                    s.net.lanes[x.lane].edge == leg.route.back() && x.wap < 0 && x.nli.lane < 0 &&
                    x.nli.link < 0 && x.speed == 0 && x.speedLat == 0 && x.dir == direction &&
                    std::isfinite(x.edgePos) && std::isfinite(x.posLat),
                    "invalid waiting position");
        } else require(leg.pstate < 0 && leg.routeStep == 0, "waiting walk has already started");
        if (a.loading()) leg.heldDirection = direction;
    }
    require(retired == missing.size(), "unbound retired walking goal");
}

uint32_t payloadRevision(const Sim& s) {
    if (s.netUpdates && s.netUpdates->live.enabled && hasWaitingWalk(s)) return waitingWalkRevision;
    if (s.netUpdates && (s.netUpdates->live.enabled ||
            std::any_of(s.netUpdates->requests.begin(), s.netUpdates->requests.end(),
                [](const NetworkRequest& r) { return r.liveRoads(); }))) return liveRoadRevision;
    if (s.netUpdates && (!s.netUpdates->originalShape.empty() ||
            std::any_of(s.netUpdates->requests.begin(), s.netUpdates->requests.end(),
                [](const NetworkRequest& r) { return r.isReshape(); }))) return shapeRevision;
    if (s.netUpdates && (!s.netUpdates->laneOffsets.empty() ||
            std::any_of(s.netUpdates->requests.begin(), s.netUpdates->requests.end(),
                [](const NetworkRequest& r) { return r.isOffsets(); }))) return offsetRevision;
    if (s.netUpdates && (!s.netUpdates->constructionContacts.empty() ||
            std::any_of(s.netUpdates->requests.begin(), s.netUpdates->requests.end(),
                [](const NetworkRequest& r) { return r.construction() || r.isRules(); }))) return constructionRevision;
    if (s.replay) return randomRevision;
    if (!s.programSchedules.empty() || !s.sensors.switches.empty()) return controlRevision;
    for (const auto& r : s.tlsRT) if (r.switchAdjustment) return controlRevision;
    for (const auto& entry : s.client.inactivePrograms)
        if (entry.second.runtime.switchAdjustment) return controlRevision;
    // Applied overrides use the existing ledger. Only unprocessed
    // permission requests need to carry an extra list of class names.
    if (s.netUpdates) {
        bool pendingAccess = false;
        for (const auto& r : s.netUpdates->requests) {
            if (r.isRestore()) return controlRevision;
            pendingAccess |= r.isAccess();
        }
        if (pendingAccess) return permissionRevision;
    }
    if (!s.signalAreas.empty() || !s.arrivalLoops.empty()) return signalObservationRevision;
    if (!s.delaySignals.empty()) return s.opt.collisionStopTime > 0 ? combinedRevision : delayRevision;
    if (s.opt.collisionStopTime > 0) return collisionRevision;
    return s.netUpdates ? networkRevision : sceneRevision;
}

uint32_t revision(const Sim& s) {
    return s.opt.groupedParallel ? groupRevision : payloadRevision(s);
}

uint32_t fingerprintFile(const std::string& path) {
    std::ifstream file(path);
    require(bool(file), "missing network source " + path);
    uint32_t crc = 0;
    for (std::string line; std::getline(file, line);) updates::fingerprint(crc, line);
    require(file.eof(), "cannot read network source " + path);
    return crc;
}

// Only bind a launcher-generated content key found in the schedule for
// this run. Arbitrary native file names and lane maps keep their old paths.
using NetworkFiles = std::map<std::string, std::string>;
NetworkFiles compiledNetworks(const Sim& live) {
    namespace fs = std::filesystem;
    NetworkFiles files;
    const auto generated = [](const fs::path& file, const char* extension) {
        constexpr size_t digestLength = 64;  // hex SHA-256 key from the launcher
        const auto key = file.stem().string();
        return file.extension() == extension && key.size() == digestLength &&
               key.find_first_not_of("0123456789abcdef") == std::string::npos;
    };
    const auto schedule = fs::absolute(live.opt.netUpdatesFile);
    if (!generated(schedule, ".schedule")) return {};
    for (const auto& request : live.netUpdates->requests) {
        if (request.path.empty()) continue;
        const fs::path file(request.path);
        // Native plans may use the same file name in multiple subdirectories.
        // A generated plan always keeps every candidate next to the schedule.
        if (file.parent_path() != schedule.parent_path() || !generated(file, ".network")) return {};
        files.emplace(file.filename().string(), request.path);
    }
    return files;
}

void history(Codec& a, Sim& s, const Sim* live) {
    if (a.loading()) s.netUpdates = std::make_shared<NetworkUpdates>();
    auto& h = *s.netUpdates;
    a(h.published, h.sourcePath, h.sourceCRC, h.scheduled, h.scheduleCRC,
      h.waiting, h.departureIDs, h.requests);
    a(h.attributeBatches, h.originalSpeed, h.originalPermissions);
    require(h.published >= 0 && h.published <= s.net.version && (h.published > 0) == !h.sourcePath.empty(),
            "inconsistent graph revision");
    require(h.attributeBatches >= 0 && h.attributeBatches <= s.net.version - h.published, "invalid edit revision");
    for (const auto& item : h.originalSpeed)
        require(s.net.laneIdx.count(item.first), "missing speed override lane " + item.first);
    for (const auto& item : h.originalPermissions)
        require(s.net.laneIdx.count(item.first), "missing permission override lane " + item.first);
    bool draining = h.drain.has_value();
    a(draining);
    if (draining) {
        if (a.loading()) h.drain.emplace();
        a(*h.drain);
        require(!h.drain->sources.empty(), "missing construction sources");
        for (const auto& id : h.drain->sources)
            require(s.net.edgeIdx.count(id), "missing construction source " + id);
    }
    NetworkFiles files;
    if (a.loading() && h.scheduled) {
        require(live && live->netUpdates && live->netUpdates->scheduled, "network schedule required or unexpected");
        require(live->netUpdates->scheduleCRC == h.scheduleCRC, "network schedule has changed");
        files = compiledNetworks(*live);
    }
    auto rebind = [&](std::string& path) {
        if (files.empty() || path.empty()) return;
        const auto it = files.find(std::filesystem::path(path).filename().string());
        if (it != files.end()) path = it->second;
    };
    if (h.published) {
        rebind(h.sourcePath);
        require(h.sourceCRC == fingerprintFile(h.sourcePath), "published network source has changed");
    }
    for (const auto& entry : h.waiting) require(size_t(entry.first) < s.veh.size(), "invalid held vehicle");
    for (const auto& entry : h.departureIDs) require(size_t(entry.first) < s.veh.size(), "invalid departure lane");
    // Future requests can refer to user-edited network and mapping files.
    // Pin their contents at the cut, without opening a receipt stream.
    std::map<std::string,uint32_t> sources;
    auto collect = [&](NetworkRequest& request) {
        // Preserve the archived keys until every stored checksum is verified.
        const auto key = request.path;
        rebind(request.path);
        if (!key.empty() && !sources.count(key)) sources.emplace(key, fingerprintFile(request.path));
        const auto& map = request.mapping;
        if (!map.empty() && !sources.count(map)) sources.emplace(map, fingerprintFile(map));
    };
    for (auto& r : h.requests) collect(r);
    if (h.drain) collect(*h.drain);
    auto expected = sources;
    a(expected);
    require(sources == expected, "future network or mapping has changed");
}

void referenceState(Codec& a, Sim& s) {
    if (a.loading()) s.replay = std::make_unique<OrderedRandom>(s.opt.sumoSeed);
    auto& rng = *s.replay;
    a(rng.streams.byLane, rng.streams.next);
    require(rng.streams.byLane.size() == s.net.lanes.size() && rng.streams.next < rng.streamCount,
            "invalid lane stream table");
    for (auto group : rng.streams.byLane) require(group < rng.streamCount, "invalid random stream");
    // Persist standard generator text, never implementation-specific
    // object memory. Worker scratch and thread count are local to the run.
    auto transfer = [&](std::mt19937& engine) {
        std::string data;
        if (!a.loading()) {
            std::ostringstream buffer;
            buffer.imbue(std::locale::classic());
            require(bool(buffer << engine), "could not save random stream");
            data = buffer.str();
        }
        a(data);
        if (a.loading()) {
            std::istringstream buffer(data);
            buffer.imbue(std::locale::classic());
            require(bool(buffer >> engine), "invalid random stream");
            require((buffer >> std::ws).eof(), "trailing random stream data");
        }
    };
    transfer(rng.parser);
    transfer(rng.global);
    for (auto& engine : rng.driving) transfer(engine);
}

void record(Codec& a, Sim& s, const Sim* live = nullptr) {
    uint32_t magic = 0x5053494d, version = revision(s);
    static_assert(sizeof(int) == 4 && sizeof(size_t) == 8 && sizeof(Time) == 8 && sizeof(double) == 8);
    Time delta = DELTA_T;
    bool ballistic = BALLISTIC;
    uint32_t scene = s.sceneCRC;
    a(magic, version, delta, ballistic, scene);
    require(magic == 0x5053494d, "incompatible format");
    if (version < sceneRevision || version > waitingWalkRevision) {
        throw std::runtime_error("state: saved in format " + std::to_string(version) + ", this version of psim2 reads formats " +
                                 std::to_string(sceneRevision) + " to " + std::to_string(waitingWalkRevision));
    }
    // Only grouped runs use the wrapper. The nested revision selects
    // the existing payload for sensors, road history and random draws.
    require((version == groupRevision) == s.opt.groupedParallel, "grouped lane-change schedule differs");
    if (version == groupRevision) {
        version = payloadRevision(s);
        a(version);
        require(version >= sceneRevision && version <= waitingWalkRevision && version != groupRevision,
                "invalid grouped checkpoint payload");
    }
    require(delta == DELTA_T && ballistic == BALLISTIC, "step length or integration method differs");
    bool replay = version == randomRevision || (version >= constructionRevision && bool(s.replay));
    if (version >= constructionRevision) a(replay);
    require(replay == s.opt.referenceRandom, "reference random mode differs");
    require(scene == s.sceneCRC, "scene fingerprint mismatch");
    visitOptions([&](auto member) { a(s.opt.*member); });
    require(!s.opt.groupedParallel || s.opt.sumoOrder, "grouped schedule requires ordered movement");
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
    // Legacy v3 and v4 end here or with network history. State extensions
    // follow the same order when both controllers are enabled.
    bool collisionClock = version == collisionRevision || version == combinedRevision;
    bool delayClock = version == delayRevision || version == combinedRevision;
    if (version >= signalObservationRevision) {
        collisionClock = s.opt.collisionStopTime > 0;
        delayClock = !s.delaySignals.empty();
        a(collisionClock, delayClock);
    }
    bool hasNetwork = version == networkRevision;
    if (collisionClock) {
        a(s.opt.collisionStopTime);
        require(s.opt.collisionStopTime > 0, "invalid collision duration");
    } else if (a.loading()) s.opt.collisionStopTime = 0;
    if (delayClock || collisionClock || version >= signalObservationRevision) {
        hasNetwork = bool(s.netUpdates);
        a(hasNetwork);
    }
    if (collisionClock) {
        for (auto& vehicle : s.veh) {
            if (vehicle.extra.p) a(vehicle.ex().collisionImmuneUntil);
            for (auto& stop : vehicle.stops) a(stop.collision);
        }
    }
    if (delayClock) {
        a(s.opt.tlsDelayRange, s.delaySignals);
        require(!s.delaySignals.empty() && std::isfinite(s.opt.tlsDelayRange) && s.opt.tlsDelayRange > 0,
                "invalid delay-based controller settings");
    }
    if (version >= signalObservationRevision) {
        a(s.signalAreas, s.arrivalLoops);
        require(version >= permissionRevision || !s.signalAreas.empty() || !s.arrivalLoops.empty(),
                "missing signal observations");
    }
    if (version >= controlRevision) {
        size_t count = s.programSchedules.size();
        a(m.switches, count);
        auto clock = [&](TLSRT& r) {
            a(r.switchAdjustment);
            require(!r.switchAdjustment || (r.nextSwitch >= 0 && r.switchAdjustment >= -r.nextSwitch &&
                    r.switchAdjustment <= TIME_MAX - r.nextSwitch),
                    "invalid reported signal time");
        };
        for (auto& r : s.tlsRT) clock(r);
        for (auto& entry : s.client.inactivePrograms) clock(entry.second.runtime);
        // The scene CRC fixes all IDs, programs and times. Never use decoded
        // schedule lengths or identifiers to bind to a different controller.
        if (a.loading()) {
            require(live && live->programSchedules.size() == count, "WAUT definitions differ");
            s.programSchedules = live->programSchedules;
        }
        for (auto& plan : s.programSchedules) {
            a(plan.cursor, plan.due, plan.cycleStart, plan.pending);
            require(plan.cycleStart == 0 || (plan.period > 0 && plan.cycleStart > 0 &&
                    plan.cycleStart % plan.period == 0), "invalid WAUT cycle");
            if (plan.cursor == plan.events.size()) {
                require(plan.due == TIME_MAX, "invalid completed WAUT");
            } else {
                require(plan.cursor < plan.events.size() && plan.due >= s.now && plan.due < TIME_MAX,
                        "invalid WAUT cursor");
                const Time offset = plan.due - plan.events[plan.cursor].first;
                require(offset >= plan.cycleStart && offset - plan.cycleStart < DELTA_T, "invalid WAUT clock");
            }
            for (const auto& [event, source] : plan.pending)
                require(plan.procedure != SwitchProcedure::Direct && event < plan.events.size() &&
                        (s.net.tls.at(plan.signal).programID == source ||
                         s.client.inactivePrograms.count({plan.signal, source})), "invalid pending WAUT switch");
        }
        if (a.loading()) s.refreshProgramEvent();
    }
    if (hasNetwork) history(a, s, live);
    if (version >= constructionRevision) {
        require(hasNetwork, "missing construction history");
        a(s.netUpdates->constructionContacts);
        for (const auto& [i, j] : s.netUpdates->constructionContacts)
            require(0 <= i && i < j && size_t(j) < s.veh.size(), "invalid construction contact");
        if (version >= offsetRevision) {
            a(s.netUpdates->laneOffsets);
            for (const auto& [name, saved] : s.netUpdates->laneOffsets) {
                const auto i = s.net.laneIdx.find(name);
                require(i != s.net.laneIdx.end(), "missing translated lane " + name);
                const auto& lane = s.net.lanes.at(i->second);
                require(lane.isNormal() && saved.original.size() == lane.shape.size() &&
                        saved.original.size() >= 2 && saved.offset != Pos{} &&
                        std::isfinite(saved.offset.x) && std::isfinite(saved.offset.y), "invalid lane offset");
                for (size_t j = 0; j < saved.original.size(); ++j) {
                    const auto& p = saved.original[j];
                    require(std::isfinite(p.x) && std::isfinite(p.y) && p + saved.offset == lane.shape[j],
                            "inconsistent translated geometry");
                }
            }
        }
        if (version >= shapeRevision) {
            a(s.netUpdates->originalShape);
            for (const auto& [name, original] : s.netUpdates->originalShape) {
                const auto i = s.net.laneIdx.find(name);
                require(i != s.net.laneIdx.end() && !s.netUpdates->laneOffsets.count(name),
                        "missing or translated reshaped lane " + name);
                const auto& lane = s.net.lanes.at(i->second);
                const updates::LaneCurve saved(original), current(lane.shape);
                require(lane.isNormal() && lane.z.empty() && original != lane.shape &&
                        original.front() == lane.shape.front() && original.back() == lane.shape.back() &&
                        current.scale(lane.length) == lane.lengthGeometryFactor, "invalid reshaped lane " + name);
            }
        }
        if (version >= liveRoadRevision) a(s.rtIdentity, s.netUpdates->live);
        if (version == waitingWalkRevision) waitingWalks(a, s);
        require(payloadRevision(s) == version, "missing construction state");
    }
    if (replay) {
        require(s.opt.sumoOrder, "reference random mode needs ordered movement");
        referenceState(a, s);
    }
    require(version != controlRevision || payloadRevision(s) == controlRevision, "missing schedule or switch state");
    require(version != permissionRevision || (hasNetwork && payloadRevision(s) == permissionRevision),
            "missing scheduled permission change");
    if (s.opt.groupedParallel) require(payloadRevision(s) == version, "inconsistent grouped checkpoint payload");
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
    require(x.programSchedules.size() == s.programSchedules.size(), "WAUT configuration differs");
    require(validReportPeriod(x.opt.summaryPeriod) && validReportPeriod(x.opt.edgedataPeriod),
            "invalid native output period");
    require(x.nextScheduledEdit <= x.scheduledEdits.size(), "invalid edit cursor");
    const size_t n = x.veh.size();
    require(n == x.kin.size() && x.scheduledVehicles <= n && x.nextToLoad <= x.scheduledVehicles,
            "inconsistent vehicle table");
    require(x.net.lanes.size() == x.lanes.size() && x.net.edges.size() == x.edgesRT.size()
            && x.net.tls.size() == x.tlsRT.size() && x.net.links.size() == x.approaching.size(),
            "inconsistent network tables");
    require(x.routingTablesConsistent(), "inconsistent routing tables");
    updates::validateLiveTraffic(x);
    for (const auto* queue : {&x.preRerouteQueue, &x.rerouteQueue})
        for (const auto& event : *queue)
            require(size_t(event.second) < n, "invalid routing event vehicle");
    for (size_t i = 0; i < n; ++i) {
        const auto& v = x.veh[i];
        const auto& k = x.kin[i];
        require(size_t(k.type) < x.types.size() && size_t(v.route) < x.routes.size(), "invalid type or route");
        if (v.status == VehStatus::RUNNING)
            require(size_t(k.lane) < x.lanes.size() && size_t(v.routeIdx) < x.routes[v.route].size(), "invalid running vehicle");
    }
    require(x.signalAreas.size() == s.signalAreas.size() && x.arrivalLoops.size() == s.arrivalLoops.size(),
            "signal observations differ");
    for (const auto& [id, detector] : x.signalAreas) {
        const auto& view = detector.view;
        require(s.signalAreas.count(id) && size_t(view.lane) < x.lanes.size() &&
                view.segments.size() == 1 && view.segments.front().first == view.lane, "invalid signal area");
        const auto& other = s.signalAreas.at(id);
        require(x.net.lanes[view.lane].id == s.net.lanes.at(other.view.lane).id &&
                view.length == other.view.length && view.segments.front().second == other.view.segments.at(0).second &&
                detector.haltTime == other.haltTime && detector.haltSpeed == other.haltSpeed &&
                detector.jamGap == other.jamGap && detector.types == other.types, "signal area definition differs");
        for (const auto& [v, reading] : view.occupants)
            require(size_t(v) < n && std::isfinite(reading.first) && std::isfinite(reading.second) &&
                    reading.second >= 0, "invalid signal area reading");
        for (const auto& [v, ticks] : detector.halted)
            require(view.occupants.count(v) && ticks > 0 && ticks <= TIME_MAX - DELTA_T, "invalid signal area timer");
    }
    for (const auto& [loop, passers] : x.arrivalLoops) {
        require(size_t(loop) < x.loops.size() && s.arrivalLoops.count(loop), "invalid arrival detector");
        for (int v : passers) require(size_t(v) < n, "invalid arrival observation");
    }
    size_t controllers = 0;
    for (size_t t = 0; t < x.net.tls.size(); ++t) {
        const auto& signal = x.net.tls[t];
        if (signal.type != "delay_based") continue;
        ++controllers;
        require(x.delaySignals.count(int(t)), "missing delay-based controller");
        for (const auto& area : x.delaySignals.at(int(t)).areas) {
            require(size_t(area.lane) < x.lanes.size() && !area.segments.empty() &&
                    area.length > 0 && std::isfinite(area.length), "invalid delay detector");
            for (int i : area.indices) require(size_t(i) < signal.lanes.size(), "invalid detector index");
            for (const auto& seg : area.segments)
                require(size_t(seg.first) < x.lanes.size() && std::isfinite(seg.second), "invalid detector lane");
            for (const auto& [v, values] : area.occupants)
                require(size_t(v) < n && std::isfinite(values.first) && std::isfinite(values.second) &&
                        values.second >= 0, "invalid detector record");
        }
    }
    require(controllers == x.delaySignals.size(), "unbound delay-based controller");
    for (int i : x.running) require(size_t(i) < n, "invalid running index");
    for (int i : x.pending) require(size_t(i) < n, "invalid pending index");
    for (const auto& lane : x.lanes)
        for (int i : lane.vehs) require(size_t(i) < n, "invalid lane occupant");
    auto& m = x.sensors;
    bind(m.loops, s.sensors.loops);
    bind(m.signals, s.sensors.signals);
    bind(m.switches, s.sensors.switches);
    for (size_t i = 0; i < m.switches.size(); ++i)
        require(m.switches[i].signal == s.sensors.switches[i].signal, "switch definition differs");
    bind(m.means, s.sensors.means);
    for (size_t i = 0; i < m.signals.size(); ++i)
        require(m.signals[i].signal == s.sensors.signals[i].signal, "signal definition differs");
    // A structural edit can renumber an untouched detector lane. Validate
    // its physical identity against the current episode, not its table slot.
    require(m.loopIdx == s.sensors.loopIdx, "loop IDs differ");
    std::vector<std::vector<int>> byLane(m.loops.empty() ? 0 : x.net.lanes.size());
    for (size_t i = 0; i < m.loops.size(); ++i) {
        const auto& a = m.loops[i];
        const auto& b = s.sensors.loops[i];
        require(size_t(a.lane) < byLane.size(), "invalid loop lane");
        const auto& saved = x.net.lanes[a.lane];
        const auto& current = s.net.lanes.at(b.lane);
        require(a.id == b.id && saved.id == current.id && saved.index == current.index &&
                x.net.edges.at(saved.edge).id == s.net.edges.at(current.edge).id &&
                updates::sameGeometry(saved, current) && a.pos == b.pos && a.end == b.end &&
                a.period == b.period && a.types == b.types, "loop definition differs");
        byLane[a.lane].push_back(int(i));
        for (const auto& hit : a.present) require(size_t(hit.first) < n, "invalid loop occupant");
        for (const auto& hit : a.recent) require(size_t(hit.veh) < n, "invalid loop passage");
    }
    require(m.loopsByLane == byLane, "inconsistent loop index");
    for (size_t i = 0; i < m.means.size(); ++i) {
        const auto& a = m.means[i];
        const auto& b = s.sensors.means[i];
        require(a.id == b.id && a.edges.size() == b.edges.size() && a.period == b.period && a.lanes == b.lanes
                && a.types == b.types && a.attributes == b.attributes && a.end == b.end
                && a.threshold == b.threshold && a.relative == b.relative && a.minimum == b.minimum
                && a.cap == b.cap && a.defaults == b.defaults && a.exclude == b.exclude,
                "interval definition differs");
        require(a.modified == b.modified && a.sums.size() == x.net.lanes.size(), "invalid interval counters");
        for (size_t j = 0; j < a.edges.size(); ++j) {
            const auto& saved = x.net.edges.at(a.edges[j]);
            const auto& current = s.net.edges.at(b.edges[j]);
            require(saved.id == current.id && saved.lanes.size() == current.lanes.size(), "interval edges differ");
            for (size_t k = 0; k < saved.lanes.size(); ++k) {
                const auto& left = x.net.lanes.at(saved.lanes[k]);
                const auto& right = s.net.lanes.at(current.lanes[k]);
                require(left.id == right.id && left.index == right.index &&
                        updates::sameGeometry(left, right), "interval lanes differ");
            }
        }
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
    if (x.replay) {
        require((!given.count("--seed") || run.seed == seed) &&
                (!given.count("--sumo-seed") || run.sumoSeed == sumoSeed),
                "reference random seed differs from saved run");
    }
    auto take = [&](const char* name, auto member) {
        if (given.count(name)) saved.*member = run.*member;
    };
    if (!savedRandom) {
        take("--seed", &Options::seed);
        take("--sumo-seed", &Options::sumoSeed);
    }
    if (!x.delaySignals.empty() && given.count("--tls.delay_based.detector-range") &&
            run.tlsDelayRange != saved.tlsDelayRange)
        throw std::runtime_error("state: --tls.delay_based.detector-range differs from the saved run");
    take("--time-to-teleport", &Options::timeToTeleport);
    take("--time-to-teleport.bidi", &Options::timeToTeleportBidi);
    take("--time-to-teleport.disconnected", &Options::disconnectedTimeout);
    take("--time-to-teleport.railsignal-deadlock", &Options::timeToTeleportRSDeadlock);
    take("--time-to-teleport.remove", &Options::removeGridlocked);
    take("--time-to-teleport.remove-constraint", &Options::removeConstraint);
    take("--time-to-impatience", &Options::timeToImpatience);
    take("--ignore-junction-blocker", &Options::ignoreJunctionBlocker);
    if (given.count("--collision.stoptime") && saved.collisionStopTime &&
            run.collisionStopTime != saved.collisionStopTime)
        throw std::runtime_error("state: --collision.stoptime differs from the saved run");
    take("--collision.stoptime", &Options::collisionStopTime);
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
        // A live edit can temporarily remove even the sole edge of a
        // future departure. Its last surviving anchor need not be its
        // destination. The live repair resolves arrival on reconnection.
        if (x.netUpdates && x.netUpdates->live.enabled && x.netUpdates->waiting.count(int(i))) continue;
        x.resolveArrival(static_cast<int>(i));
    }
}

// Batch runs do not maintain the client's ID index. A checkpoint can
// also cross from a client to batch mode and back with a stale index.
// Reconstruct just the observations, without replaying vehicleBuilt,
// which would run devices or emit another load event.
void restoreClientIndex(Sim& next) {
    if (!next.opt.interactive()) return;
    require(next.scheduledVehicles <= next.fileVehicles && next.fileVehicles <= next.veh.size() &&
            next.buildCursor <= next.fileVehicles && next.nextToLoad <= next.scheduledVehicles,
            "invalid vehicle loading cursor");
    const bool recoverWaiting = !next.client.initialized && next.waitIntervals.empty();
    next.loadedVehicles.clear();
    next.remainingFlowVehicles.clear();
    for (size_t i = 0; i < next.veh.size(); ++i) {
        const Veh& v = next.veh[i];
        if (v.status == VehStatus::ARRIVED || v.status == VehStatus::REMOVED) continue;
        if (v.status == VehStatus::PENDING && i < next.fileVehicles) {
            if (v.fromFlow()) {
                if (i >= next.nextToLoad) {
                    ++next.remainingFlowVehicles[v.id.substr(0, v.id.rfind('.'))];
                    continue;
                }
            } else if (i >= next.buildCursor) continue;
        }
        require(next.loadedVehicles.emplace(v.id, int(i)).second, "duplicate active vehicle ID");
        if (recoverWaiting) {
            // Older batch checkpoints only have ages, newest span last.
            for (const auto& [begin, end] : v.exr().waitIntervals) {
                require(begin >= 0 && end >= begin && end <= TIME_MAX, "invalid waiting interval");
                next.waitIntervals[int(i)].emplace_back(next.now - end, next.now - begin);
            }
        }
    }
    TraciSession session(next);  // initialize route names and inactive signal programs if absent
}

void commit(Sim& s, Sim& x) noexcept {
    visitOptions([&](auto member) { exchangeValue(s.opt.*member, x.opt.*member); });
    visitSim([&](auto member) { exchangeValue(s.*member, x.*member); });
    exchangeValue(s.opt.collisionStopTime, x.opt.collisionStopTime);
    if (x.netUpdates && x.netUpdates->scheduled) {
        // Update the owning data while retaining the new process's output stream.
        static_assert(std::is_nothrow_move_assignable_v<NetworkHistory>);
        static_cast<NetworkHistory&>(*s.netUpdates) = std::move(static_cast<NetworkHistory&>(*x.netUpdates));
        s.netUpdates->access.reset();
        s.netUpdates->lastAccess = {};
        s.netUpdates->accessTooLarge = false;
    } else {
        s.netUpdates.swap(x.netUpdates);
    }
    s.delaySignals.swap(x.delaySignals);
    s.signalAreas.swap(x.signalAreas);
    s.arrivalLoops.swap(x.arrivalLoops);
    exchangeValue(s.opt.tlsDelayRange, x.opt.tlsDelayRange);
    s.rtTurnTT.swap(x.rtTurnTT);
    s.rtIdentity.swap(x.rtIdentity);
    exchangeValue(s.pedRouter, x.pedRouter);
    exchangeValue(s.imNet, x.imNet);
    s.pedSnapOnLane.swap(x.pedSnapOnLane);
    s.pedInWave.swap(x.pedInWave);
    s.pedChanged.swap(x.pedChanged);
    s.rtTurnCount.swap(x.rtTurnCount);
    auto& m = s.sensors;
    m.signals.swap(x.sensors.signals);
    s.programSchedules.swap(x.programSchedules);
    s.replay.swap(x.replay);
    exchangeValue(s.nextProgramEvent, x.nextProgramEvent);
    m.switches.swap(x.sensors.switches);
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
    s.executionSlot.clear();
    s.executionOrder.clear();
    s.lcSchedPos.clear();
    s.lcEdgeMark.clear();
    s.lcWork.clear();
    s.laneTouched.clear();
    s.fcdRank.clear();
    s.fcdSlots.clear();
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
    auto text = "revision=" + std::to_string(revision(s)) + " network=" + std::to_string(s.net.version)
        + " scene=" + std::to_string(s.sceneCRC);
    if (s.netUpdates) {
        const auto& h = *s.netUpdates;
        text += " published=" + std::to_string(h.published) + " sourceCRC=" + std::to_string(h.sourceCRC)
              + " scheduleCRC=" + std::to_string(h.scheduleCRC);
    }
    return text;
}

void restore(Sim& s, const std::string& image, Time time, const std::string& header) {
    // The pre-release network prototype used 3 for a different record layout
    // before the public scene format reached 3. Reject it before deserializing.
    require(header.rfind("revision=3 ", 0) != 0 || header.find(" published=") == std::string::npos,
            "incompatible experimental network checkpoint");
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
    record(reader, next, &s);
    const bool scheduled = next.netUpdates && next.netUpdates->scheduled;
    require(scheduled == bool(s.netUpdates && s.netUpdates->scheduled), "network schedule required or unexpected");
    require(!next.netUpdates || !s.opt.state.offsetSet, "load-state.offset with network updates");
    const auto expected = metadata(next);
    require(header == expected || header == expected + " counterSeed=" + std::to_string(next.opt.seed),
            "state header does not match image");
    require(next.opt.edgedataPeriod == s.opt.edgedataPeriod, "edge data period differs");
    const Options& o = next.opt;
    require(next.trackActiveList || !(o.sumoOrder || (o.sumoMode && !o.lcColor && !o.lcLevels && !o.lcSingle && !o.lcDynColor)),
            "saved with the lane-change schedule of the native engine");
    chooseSettings(next, s, header != expected);
    restoreClientIndex(next);
    install(s, next, time);
}

void install(Sim& s, Sim& next, Time time) {
    validate(next, s, time);
    next.net.computeAllowedLanes();
    if (!next.persons.empty()) {
        next.pedRouter.walkOppositeFactor = next.opt.walkOppositeFactor;
        next.pedRouter.build(next.net);
        next.pedSnapOnLane.resize(next.net.lanes.size());
        next.pedInWave.assign(next.net.lanes.size(), 0);
        next.pedChanged.assign(next.persons.size(), 0);
    }
    if (s.opt.state.offsetSet && s.opt.state.beginSet) next.opt.begin = s.opt.begin;
    adjust(next, time);
    commit(s, next);
}
}  // namespace ps::state
