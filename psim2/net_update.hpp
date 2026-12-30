// Experimental road network transactions. All mutable state belongs to one Sim.
#pragma once
#include "model.hpp"
#include <fstream>
#include <functional>
#include <memory>
#include <optional>
#include <set>
#include <sstream>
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
    bool isOffsets() const { return mode == "offsets" || mode == "dryOffsets"; }
    bool isReshape() const { return mode == "reshape" || mode == "dryReshape"; }
    bool isGeometry() const { return isOffsets() || isReshape(); }
    bool isRestore() const { return mode == "restore" || mode == "dryRestore"; }
    bool isRules() const { return mode == "rules" || mode == "dryRules"; }
    bool isAccess() const { return mode == "access" || mode == "dryAccess" || isRules(); }
    bool isLimits() const { return mode == "limits" || mode == "dryLimits" || isRules(); }
    bool preview() const {
        return mode == "dryRun" || mode == "dryBuild" || mode == "dryLimits" ||
               mode == "dryAccess" || mode == "dryRestore" || mode == "dryRules" ||
               mode == "dryOffsets" || mode == "dryReshape";
    }
};

using ConstructionContacts = std::set<std::pair<int, int>>;

struct LaneOffset {
    Shape original;
    Pos offset;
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
};

struct NetworkUpdates : NetworkHistory {
    std::ofstream receipts;
    std::string frameEvents;  // writer state for the last committed edit
};

namespace updates {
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

struct Prepared {
    Prepared(const Sim& live, bool includeDetails);
    const bool detailed;
    PhysicalSummary counts;
    Sim next;
    std::string sourcePath;
    uint32_t sourceCRC = 0;
    std::map<int, Time> waiting;
    std::map<int, std::string> departureIDs;
    bool unchanged = false;
    bool construction = false;
    bool preloaded = false;
    std::vector<int> frameBreaks;  // stable slots, only for the extended FCD sidecar
    ConstructionContacts contacts;
    std::vector<std::pair<int, double>> speedChanges;  // same topology, static lane limits only
    std::vector<std::pair<Time, Sim::EditRequest>> scheduledEdits;
    std::vector<int> sensorLanes;
    std::ostringstream vehicles, gaps, repairs, retired, replacements;
    // Staging only. A sole route owner can lose unvisited, optional
    // intermediate edges if a connected detour is validated now.
    std::map<int, std::vector<int>> removedAhead;
    void prepare(const Sim& live, const NetworkRequest& request, ThreadPool& workers, NetworkDraft* draft = nullptr);
    void observeNewSlots(const Sim& live);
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
std::string publish(Sim& live, const NetworkRequest& request, Preview& slot, bool detailed = true,
                    NetworkDraft* draft = nullptr, Preview* retired = nullptr);

enum class Repair { Valid, Repaired, Waiting };
// The first disconnected turn, the final index if connected, or -1
// when the current road is prohibited. Check before mutating the route.
int firstBrokenTurn(const Sim& s, int v);
Repair repairRoute(Sim& s, int v, int first, bool replacePrivateRoute = false);
}  // namespace updates
}  // namespace ps
