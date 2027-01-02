// Experimental road network transactions. All mutable state belongs to one Sim.
#pragma once
#include "model.hpp"
#include <fstream>
#include <functional>
#include <memory>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <zlib.h>

namespace ps {

struct NetworkRequest {
    Time at = 0, deadline = 0;
    long long base = 0;
    std::string mode, path, mapping;
    std::vector<std::string> sources;
    bool migrateOccupied = true;
    double maxDisplacement = 10.;
    std::vector<std::pair<std::string, double>> limits;
    std::vector<std::pair<std::string, std::string>> permissions;
    std::vector<std::pair<std::string, Pos>> offsets;
    std::vector<std::pair<std::string, Shape>> shapes;  // empty target restores the original
    std::vector<std::string> restoreLanes;
    bool construction() const { return mode == "build" || mode == "dryBuild"; }
    bool roam() const { return mode == "roam" || mode == "dryRoam"; }
    bool liveRoads() const { return mode == "live" || mode == "dryLive" || roam(); }
    bool isOffsets() const { return mode == "offsets" || mode == "dryOffsets"; }
    bool isReshape() const { return mode == "reshape" || mode == "dryReshape"; }
    bool isGeometry() const { return isOffsets() || isReshape(); }
    bool isRestore() const { return mode == "restore" || mode == "dryRestore"; }
    bool isRules() const { return mode == "rules" || mode == "dryRules"; }
    bool isAccess() const { return mode == "access" || mode == "dryAccess" || isRules(); }
    bool isLimits() const { return mode == "limits" || mode == "dryLimits" || isRules(); }
    bool preview() const {
        return mode == "dryRun" || mode == "dryBuild" || mode == "dryLive" || mode == "dryRoam" || mode == "dryLimits" ||
               mode == "dryAccess" || mode == "dryRestore" || mode == "dryRules" ||
               mode == "dryOffsets" || mode == "dryReshape";
    }
};

using ConstructionContacts = std::set<std::pair<int, int>>;

struct LaneOffset {
    Shape original;
    Pos offset;
};

// Only removed roads need a dictionary entry. Live IDs are resolved by
// Network::edgeIdx and their persistent routing keys by Sim::routeKey.
struct RetiredRoad {
    int key = -1;
    std::string from, to;
};

struct SavedItinerary {
    std::vector<std::string> edges;
    int position = -1;
    Time time = 0;
    std::string reason;
};

struct LiveTrip {
    // Frozen occurrences have no indices into the current graph.
    std::vector<std::string> prefix;
    std::vector<SavedItinerary> history;
    std::string origin, destination, junction, lane, reason, interrupted, downstream;
    Pos lastPosition{};
    Time since = -1;
    Time resumed = -1;  // exclude a construction hold from the ordinary jam timer
    double position = 0;
    bool offRoad = false;
    bool circulating = false;
    bool requireReturn = false;
};

struct LiveTraffic {
    bool enabled = false;
    bool roam = false;
    int nextKey = 0;
    bool accessChanged = false;
    long long displaced = 0, reinserted = 0, cancelled = 0;
    double relocationMeters = 0;
    std::map<std::string, RetiredRoad> retired;
    std::map<std::string, uint8_t> retiredStreams;
    std::vector<SignalProgram> programs;  // input programs, independent of client overrides
    std::map<int, LiveTrip> trips;
    // Only a terminal walk without a mandatory stop may wait for an
    // absent destination. Its ID outlives the compact edge slot.
    std::map<int, std::string> missingWalkGoals;
    // Template slots stay reserved while a road in the template is absent.
    std::map<int, std::pair<std::string, std::vector<std::string>>> dormant;
};

// The open receipt stream belongs to the receiving process.
struct NetworkHistory {
    std::string sourcePath;
    uint32_t sourceCRC = 0, scheduleCRC = 0;
    bool scheduled = false;
    std::deque<NetworkRequest> requests;
    std::optional<NetworkRequest> drain;
    // Vehicle slot -> earliest simulation time to retry a disconnected route.
    std::map<int, Time> waiting;
    // Trip output must keep the historical lane ID even after a merge.
    std::map<int, std::string> departureIDs;
    long long published = 0;
    // Permanent lane overrides survive a graph swap by stable lane ID.
    // Transient rerouter closures and signs never enter this ledger.
    long long attributeBatches = 0;
    std::map<std::string, double> originalSpeed;
    std::map<std::string, SVCPermissions> originalPermissions;
    std::map<std::string, LaneOffset> laneOffsets;  // nonzero absolute shifts from the original shapes
    std::map<std::string, Shape> originalShape;      // fixed-endpoint reshapes, disjoint from laneOffsets
    // Unordered pairs of stable vehicle slots already touching at a
    // construction boundary. Retire each pair at its first separation.
    ConstructionContacts constructionContacts;
    LiveTraffic live;
};

struct AccessIndex;
struct AccessSample {
    Time time = -1;
    size_t slots = 0, inspected = 0, repairs = 0, deferred = 0;
    bool indexed = false, verified = false;
    size_t separated = 0;  // repair searches ruled out by the directed graph
    size_t bounded = 0;    // individual forward searches with a shared cost bound
};

struct NetworkUpdates : NetworkHistory {
    std::ofstream receipts;
    std::string frameEvents;  // writer state for the last committed edit
    // Rebuilt after a graph swap or rewind, never part of logical state.
    std::shared_ptr<AccessIndex> access;
    AccessSample lastAccess;
    bool accessTooLarge = false;
};

namespace updates {
// A congestion transfer has a virtual lane on its current route. A
// construction evacuation has no lane and uses its saved entrance.
inline bool isRoadTransfer(const Sim& s, int v) noexcept {
    const auto& x = s.veh[v];
    return x.status == VehStatus::TELEPORTING && !x.jumping && s.kin[v].lane >= 0 && !isRailway(x.vclass);
}
// Include line boundaries in the fingerprint as in Sim::load.
inline void fingerprint(uint32_t& crc, const std::string& line) {
    crc = crc32(crc, reinterpret_cast<const Bytef*>(line.c_str()), line.size() + 1);
}
inline bool sameGeometry(const Lane& a, const Lane& b) {
    return a.shape == b.shape && a.length == b.length && a.width == b.width && a.z == b.z;
}
std::string json(const std::string& value);
SVCPermissions classMask(const std::string& list);
void validatePaths(const Sim& s);
void retireConstructionContacts(const Sim& s, ConstructionContacts& contacts);
void checkStatePath(const NetworkUpdates& state, const std::string& path);
struct PhysicalSummary {
    size_t vehicles = 0, gaps = 0, widthExcesses = 0;
    size_t overlaps = 0, deficits = 0, newWidthExcesses = 0, overhangs = 0;
    size_t changedHeads = 0, changedTailsOnly = 0;
    size_t replannedApproaches = 0;
    size_t translatedTransfers = 0, translatedAliases = 0;
    double largestDisplacement = 0;
};

// The worker owns an isolated parser and a snapshot of the edge order.
// No vehicle, pending trip, signal clock or reference into the live Sim
// survives the owner-thread capture.
struct NetworkDraft {
    explicit NetworkDraft(const Sim& live);
    // A superseded read may stop between blocks, without producing
    // a usable graph. The cancellation predicate must not touch a Sim.
    bool read(const std::string& path, const std::function<bool()>& cancelled = {});
    bool take(const Sim& live, Sim& target, const std::string& path, uint32_t& crc, std::string* snapshot);
private:
    const std::unordered_map<std::string, int> edgeOrder;
    const long long revision;
    Sim parser;
    uint32_t checksum = 0;
    bool complete = false;
    std::string source, bytes;
};

// Stable-ID bindings used by both occupancy and walking migration. Missing
// roads and unmapped lanes remain -1 until their owner resolves or rejects them.
struct RoadBinding {
    RoadBinding(const Network& prior, Network& target) : old(prior), net(target), stable(old.edges.size(), true) {}
    const Network& old;
    Network& net;
    std::vector<int> edges, lanes;
    std::vector<char> stable;  // old road and both incident junctions survived
    int lane(int i) const {
        if (i < 0) return i;
        if (lanes.at(i) < 0)
            throw std::runtime_error("no replacement for occupied or referenced lane " + old.lanes[i].id);
        return lanes[i];
    }
    int edge(int i) const {
        if (edges.at(i) < 0)
            throw std::runtime_error("removed edge still referenced by demand: " + old.edges[i].id);
        return edges[i];
    }
};

struct Prepared {
    Prepared(const Sim& live, bool includeDetails);
    const bool detailed;
    bool listJourneys = true;
    PhysicalSummary counts;
    Sim next;
    std::string sourcePath;
    uint32_t sourceCRC = 0;
    std::map<int, Time> waiting;
    std::map<int, std::string> departureIDs;
    bool unchanged = false;
    bool construction = false;
    bool liveRoads = false;
    bool automaticLoops = false;  // rebuild generated actuation on this candidate only
    bool keepSpeedHistory = false;
    LiveTraffic traffic;
    std::shared_ptr<AccessIndex> retiredAccess;
    std::set<int> evacuate;
    std::vector<int> changedJourneys;
    std::set<std::string> retiredOverrides;
    size_t searches = 0, sharedSearches = 0, blocked = 0, roaming = 0;
    size_t walkSearches = 0, walkDetours = 0, walkHolds = 0, walkResumed = 0;
    size_t walkShared = 0, walkSeparated = 0;
    bool preloaded = false;
    std::vector<int> frameBreaks;  // stable slots, only for the extended FCD sidecar
    ConstructionContacts contacts;
    std::vector<std::pair<int, double>> speedChanges;  // same topology, static lane limits only
    std::vector<int> sensorLanes;
    std::ostringstream vehicles, gaps, repairs, retired, replacements;
    // Staging only. A sole route owner can lose unvisited, optional
    // intermediate edges if a connected detour is validated now.
    std::map<int, std::vector<int>> removedAhead;
    void prepare(const Sim& live, const NetworkRequest& request, ThreadPool& workers, NetworkDraft* draft = nullptr);
    void observeNewSlots(const Sim& live);
    void commitPeople(Sim& live) noexcept;
    void commit(Sim& live, NetworkUpdates& state) noexcept;
    bool matches(const Sim& live, const NetworkRequest& request) const;
    bool reusable() const { return !previewText.empty(); }
private:
    // Never serialized. Retain only the source bytes the reader actually used.
    std::string previewText, previewMap;
    long long previewBase = -1;
    double previewDisplacement = 0;
    bool previewOccupied = false;
};

// Invalidate before a mutating command. Newly observed slots must
// also have their projection recorded in the retained plan.
using Preview = std::unique_ptr<Prepared>;
void preservePeople(const Sim& live, Prepared& plan, const RoadBinding& binding, ThreadPool& workers);
void occupyEditedLoop(Sim& s, int detector, int vehicle);
Preview stageWalkingPermissions(Sim& live, const std::vector<std::pair<int, SVCPermissions>>& changes);
std::string publish(Sim& live, const NetworkRequest& request, Preview& slot, bool detailed = true,
                    NetworkDraft* draft = nullptr, Preview* retired = nullptr, bool listJourneys = true);

enum class Repair { Valid, Repaired, Waiting };
// The first disconnected turn, the final index if connected, or -1
// when the current road is prohibited. Check before mutating the route.
int firstBrokenTurn(const Sim& s, int v);
Repair repairRoute(Sim& s, int v, int first, bool replacePrivateRoute = false);

void stageLiveRoads(const Sim& live, Prepared& plan, const std::vector<int>& edges,
                    const std::vector<int>& lanes, const std::vector<char>& stable);
void routeLiveTraffic(Prepared& plan, ThreadPool& workers);
void notePermission(NetworkUpdates& state, int edge) noexcept;
void noteRoute(const Sim& s, int v) noexcept;
struct AccessRepairs {
    std::vector<int> vehicles;
    std::vector<char> shared;
};
AccessRepairs checkAccess(Sim& s);
void resumeLiveTraffic(Sim& s);
void waitForRoute(Sim& s, int v);
void reenterRoads(Sim& s, const std::vector<int>& arrivals, std::vector<int>& keep);
std::string roadWorkState(const Sim& s, bool roads, bool diagnostics = false);
const LiveTrip* liveTrip(const Sim& s, int v);
Time jamWaiting(const Sim& s, int v, bool afterMove = false);
void validateLiveTraffic(const Sim& s);
}  // namespace updates
}  // namespace ps
