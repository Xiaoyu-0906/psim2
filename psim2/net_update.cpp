// Single-writer, step-boundary road publication. See docs/NET_UPDATES.md.
#include "net_update.hpp"
#include "lane_geometry.hpp"
#include "permission_batch.hpp"
#include "scene.hpp"

#include <cerrno>
#include <filesystem>
#include <iomanip>
#include <string_view>
#include <sys/stat.h>

namespace ps {
namespace updates {

std::string json(const std::string& value) {
    static constexpr char digits[] = "0123456789abcdef";
    std::string out;
    out.reserve(value.size() + 2);
    out += '"';
    for (unsigned char c : value) {
        if (c < 32) {
            out += "\\u00";
            out += digits[c >> 4];
            out += digits[c & 15];
        } else {
            if (c == '"' || c == '\\') out += '\\';
            out += char(c);
        }
    }
    out += '"';
    return out;
}

static Time seconds(const std::string& text) {
    double t = sceneNumber(text, "network update time");
    if (t < 0 || t > 9e15) throw std::runtime_error("network update time outside range");
    return TIME2STEPS(t);
}

static Shape laneShape(const std::string& value) {
    if (value == "-") return {};
    Shape points;
    size_t first = 0;
    for (;;) {
        const auto end = value.find(';', first);
        const auto pair = value.substr(first, end - first);
        const auto comma = pair.find(',');
        if (comma == pair.npos) throw std::runtime_error("expected X,Y points separated by semicolons");
        points.push_back({sceneNumber(pair.substr(0, comma), "lane x"), sceneNumber(pair.substr(comma + 1), "lane y")});
        if (end == value.npos) break;
        first = end + 1;
    }
    if (points.size() < 2) throw std::runtime_error("a lane curve needs at least two points");
    return points;
}

static NetworkRequest parse(const std::string& line, const std::filesystem::path& directory) {
    std::istringstream in(line);
    NetworkRequest r;
    std::string time, base, extra;
    if (!(in >> time >> base >> r.mode)) throw std::runtime_error("expected TIME VERSION ACTION");
    r.at = seconds(time);
    r.base = sceneInteger<long long>(base, "graph version");
    if (r.base < 0) throw std::runtime_error("negative graph version");
    if (r.mode == "cancel" && !(in >> extra)) return r;
    if (r.isGeometry()) {
        if (!(in >> extra)) throw std::runtime_error("expected maximum lane displacement");
        r.maxDisplacement = sceneNumber(extra, "maximum displacement");
        if (!(r.maxDisplacement > 0 && r.maxDisplacement <= 100))
            throw std::runtime_error("invalid maximum displacement");
        while (in >> std::ws && !in.eof()) {
            std::string lane, x, y;
            if (!(in >> std::quoted(lane) >> x) || lane.empty()) throw std::runtime_error("expected lane and geometry");
            if (r.isReshape()) {
                r.shapes.emplace_back(lane, laneShape(x));
            } else {
                if (!(in >> y)) throw std::runtime_error("expected LANE X Y triples");
                r.offsets.emplace_back(lane, Pos{sceneNumber(x, "x offset"), sceneNumber(y, "y offset")});
            }
        }
        if (r.offsets.empty() && r.shapes.empty()) throw std::runtime_error("missing lane geometry edits");
        return r;
    }
    if (r.isRestore()) {
        while (in >> std::ws && !in.eof()) {
            std::string id;
            if (!(in >> std::quoted(id)) || id.empty()) throw std::runtime_error("expected lane ID to restore");
            r.restoreLanes.push_back(std::move(id));
        }
        if (r.restoreLanes.empty()) throw std::runtime_error("missing lanes to restore");
        return r;
    }
    if (r.isLimits() || r.isAccess()) {
        std::string lane, value;
        while (in >> std::ws && !in.eof()) {
            if (!(in >> std::quoted(lane)) || lane.empty()) throw std::runtime_error("missing lane ID");
            if (r.isLimits()) {
                if (!(in >> value)) throw std::runtime_error("expected LANE SPEED pairs");
                r.limits.emplace_back(lane, sceneNumber(value, "lane speed"));
            }
            if (r.isAccess()) {
                if (!(in >> value)) throw std::runtime_error(r.isRules() ?
                    "expected LANE SPEED CLASSES triples" : "expected LANE CLASSES pairs");
                r.permissions.emplace_back(lane, value);
            }
        }
        if (r.limits.empty() && r.permissions.empty())
            throw std::runtime_error(r.isAccess() ? "missing lane permissions" : "missing lane limits");
        return r;
    }
    if (r.mode != "publish" && r.mode != "dryRun" && r.mode != "drain" && !r.construction() && !r.liveRoads())
        throw std::runtime_error("invalid network action " + r.mode);
    if (!(in >> std::quoted(r.path)) || r.path.empty()) throw std::runtime_error("missing network");
    r.path = (directory / r.path).string();
    in >> std::ws;
    if (!in.eof()) {
        if (!(in >> std::quoted(r.mapping))) throw std::runtime_error("invalid lane mapping path");
        r.mapping = r.mapping == "-" ? "" : (directory / r.mapping).string();
    }
    if ((r.construction() || r.liveRoads()) && (in >> std::ws && !in.eof())) {
        if (!(in >> extra)) throw std::runtime_error("missing displacement limit");
        r.maxDisplacement = sceneNumber(extra, "maximum displacement");
        if (!(r.maxDisplacement > 0 && r.maxDisplacement <= 100))
            throw std::runtime_error("invalid maximum displacement");
    }
    if (r.mode == "drain") {
        while (in >> std::ws && !in.eof()) {
            if (!(in >> std::quoted(extra))) throw std::runtime_error("invalid drain argument");
            r.sources.push_back(extra);
        }
        if (r.sources.size() < 2 || (r.deadline = seconds(r.sources.back())) <= r.at)
            throw std::runtime_error("drain needs source edges and a later deadline");
        r.sources.pop_back();
    }
    if (in >> extra) throw std::runtime_error("unexpected network update fields");
    return r;
}

int firstBrokenTurn(const Sim& s, int v) {
    const auto& x = s.veh[v];
    const auto& route = s.routes.at(x.route);
    if (!s.net.edgeAllows(route.at(x.routeIdx), x.vclass)) return -1;
    int first = x.routeIdx;
    while (first + 1 < int(route.size()) && s.net.allowedLanes(route[first], route[first + 1], x.vclass)) ++first;
    return first;
}

// Preserve every usable segment. Bridge only a broken turn, rejoining as
// early as possible and never skipping a mandatory stop/via occurrence.
Repair repairRoute(Sim& s, int v, int first, bool replacePrivateRoute) {
    if (first < 0) return Repair::Waiting;
    Veh& x = s.veh[v];
    const auto& route = s.routes.at(x.route);
    const int end = int(route.size()) - 1;
    if (first == end) return Repair::Valid;
    if (!replacePrivateRoute && x.status == VehStatus::PENDING && x.depart > s.now) return Repair::Waiting;

    std::set<int> required{end};
    for (const auto& stop : x.stops) required.insert(stop.routeIdx);
    auto cursor = route.begin();
    for (int e : x.exr().via) {
        cursor = std::find(cursor, route.end(), e);
        if (cursor == route.end()) throw std::runtime_error("unresolved via occurrence for " + x.id);
        required.insert(int(cursor++ - route.begin()));
    }
    Sim::RouteWS ws;
    ws.staticEffort = true;
    ws.queryTime = STEPS2TIME(s.now);
    std::vector<int> result(route.begin(), route.begin() + first + 1);
    std::vector<int> occurrence(route.size(), -1);
    for (int i = 0; i <= first; ++i) occurrence[i] = i;
    for (int i = first; i < end;) {
        if (s.net.allowedLanes(route[i], route[i + 1], x.vclass)) {
            result.push_back(route[++i]);
        } else {
            std::vector<int> path;
            // Removing a future road must not silently skip any other
            // surviving section of that vehicle's itinerary.
            const int limit = replacePrivateRoute ? i + 1 : *required.upper_bound(i);
            int j = i + 1;
            for (; j <= limit; ++j) {
                path.clear();
                if (s.routeComputePos(route[i], s.net.edges[route[i]].length, route[j], 0, v, path, ws)
                        && path.size() > 1) break;
            }
            if (j > limit) return Repair::Waiting;
            result.insert(result.end(), path.begin() + 1, path.end());
            i = j;
        }
        occurrence[i] = int(result.size()) - 1;
    }
    if (replacePrivateRoute) {
        // The staging graph proved this is a private route. Keep the
        // slot connected for subsequent edits and route queries too.
        s.routes.at(x.route) = std::move(result);
    } else {
        // Do not mutate shared named routes or another vehicle's future intent.
        s.routes.push_back(std::move(result));
        x.route = int(s.routes.size()) - 1;
    }
    for (Stop& stop : x.stops) stop.routeIdx = occurrence.at(stop.routeIdx);
    noteRoute(s, v);
    ++x.nReroutes;
    x.bestLanes.clear();
    x.lastBestLanesEdge = x.lastBestLanesInternalLane = -1;
    return Repair::Repaired;
}

static std::string report(const Sim& s, const NetworkRequest& r, const std::string& status,
                          const std::string& reason, const Prepared* p = nullptr, bool detailed = true,
                          const GeometryBatch* geometry = nullptr, bool listJourneys = true) {
    std::ostringstream out;
    out << std::setprecision(17)
        << "{\"version\":1,\"timeMs\":" << s.now << ",\"action\":" << json(r.mode)
        << ",\"expectedRevision\":" << r.base << ",\"before\":" << s.net.version
        << ",\"revision\":" << s.net.version + (status == "published")
        << ",\"dryRun\":" << (r.preview() ? "true" : "false")
        << ",\"status\":" << json(status) << ",\"reason\":" << json(reason)
        << ",\"laneLimitCount\":" << (p ? p->speedChanges.size() : r.limits.size());
    if (r.isAccess()) out << ",\"lanePermissionCount\":" << r.permissions.size();
    if (r.isRestore()) out << ",\"laneRestoreCount\":" << r.restoreLanes.size();
    if (r.isOffsets()) out << ",\"laneOffsetCount\":" << r.offsets.size();
    if (r.isReshape()) out << ",\"laneShapeCount\":" << r.shapes.size();
    if (p && p->preloaded) out << ",\"preloaded\":true";
    const bool same = geometry ? geometry->shapes.empty() : p && p->unchanged;
    const char* policy = r.isOffsets() ? "construction-translation" :
                         r.isReshape() ? "construction-reshape" :
                         r.liveRoads() ? "live-safe-reentry" :
                         r.construction() ? "construction-relative-length" : "lane-correspondence-relative-length";
    out << ",\"running\":" << s.running.size() << ",\"vehicles\":" << s.veh.size()
        << ",\"unchanged\":" << (same ? "true" : "false")
        << ",\"physicalMigration\":{\"policy\":\"" << policy << '"'
        << ",\"time\":" << STEPS2TIME(s.now) << ",\"maxDisplacement\":" << r.maxDisplacement
        << ",\"speedPolicy\":\"preserve-at-publication\"";
    if (r.construction()) {
        const auto counts = p ? p->counts : PhysicalSummary{};
        out << ",\"bodyOverlapCount\":" << counts.overlaps
            << ",\"changedHeadCount\":" << counts.changedHeads
            << ",\"changedTailOnlyCount\":" << counts.changedTailsOnly
            << ",\"replannedApproachCount\":" << counts.replannedApproaches
            << ",\"translatedTransferCount\":" << counts.translatedTransfers
            << ",\"translatedAliasCount\":" << counts.translatedAliases
            << ",\"followingDeficitCount\":" << counts.deficits
            << ",\"newWidthExcessCount\":" << counts.newWidthExcesses
            << ",\"upstreamOverhangCount\":" << counts.overhangs
            << ",\"constructionContactCount\":" << (p ? p->contacts.size() : 0);
    }
    if (r.isGeometry()) {
        // No longitudinal gaps change and clipping is explicitly allowed.
        // No polygon sweep is performed on this sparse path.
        out << ",\"bodyOverlapCount\":null,\"followingCheckCount\":0";
        if (geometry) {
            out << ",\"changedLaneCount\":" << geometry->shapes.size()
                << ",\"changedHeadCount\":" << geometry->heads
                << ",\"changedTailOnlyCount\":" << geometry->moved.size() - geometry->heads
                << ",\"largestLaneShift\":" << geometry->largest;
        }
    } else if (detailed) {
        out << ",\"vehicles\":[" << (p ? p->vehicles.str() : "")
            << "],\"followingChecks\":[" << (p ? p->gaps.str() : "") << ']';
    } else {
        const PhysicalSummary counts = p ? p->counts : PhysicalSummary{};
        out << ",\"vehicleCount\":" << counts.vehicles << ",\"followingCheckCount\":" << counts.gaps
            << ",\"existingWidthExcessCount\":" << counts.widthExcesses
            << ",\"largestDisplacement\":" << counts.largestDisplacement;
    }
    out << "},\"demandMigration\":{\"vehicles\":[" << (p && listJourneys ? p->repairs.str() : "")
        << "],\"retiredRoutes\":[" << (p ? p->retired.str() : "") << ']';
    if (r.construction()) out << ",\"replacedEdges\":[" << (p ? p->replacements.str() : "") << ']';
    if (r.liveRoads() && p) {
        out << ",\"journeyDetails\":" << (listJourneys ? "true" : "false")
            << ",\"journeyCount\":" << p->changedJourneys.size();
        out << ",\"searches\":" << p->searches << ",\"waiting\":" << p->blocked
            << ",\"circulating\":" << p->roaming << ",\"displaced\":" << p->evacuate.size();
        if (p->sharedSearches) out << ",\"sharedSearches\":" << p->sharedSearches;
        if (p->walkSearches || p->walkHolds) {
            out << ",\"walks\":{\"searches\":" << p->walkSearches << ",\"detours\":" << p->walkDetours
                << ",\"waiting\":" << p->walkHolds << ",\"resumed\":" << p->walkResumed;
            if (p->walkShared) out << ",\"shared\":" << p->walkShared;
            if (p->walkSeparated) out << ",\"separated\":" << p->walkSeparated;
            out << '}';
        }
        out << ",\"retiredOverrides\":[";
        bool comma = false;
        for (const auto& lane : p->retiredOverrides) {
            out << (comma ? "," : "") << json(lane);
            comma = true;
        }
        out << ']';
    }
    out << "}}";
    return out.str();
}

static std::string record(NetworkUpdates& state, std::string result) {
    if (state.receipts.is_open()) {
        state.receipts << result << '\n' << std::flush;
        if (!state.receipts) throw std::runtime_error("cannot write network update receipt");
    }
    return result;
}

// A sparse transaction does not construct a graph or visit the demand. Allocate
// new overlay keys and validate every target before writing the receipt.
struct Limits {
    std::vector<std::pair<int,double>> changes;
    std::map<std::string,double> originals;

    void prepare(const Sim& s, const NetworkUpdates& state, const NetworkRequest& r) {
        if (r.limits.empty()) throw std::runtime_error("missing lane limits");
        if (s.sceneHasSpeedSigns) throw std::runtime_error("variable speed signs control this network");
        std::set<int> seen;
        changes.reserve(r.limits.size());
        for (const auto& [id, speed] : r.limits) {
            const int i = sceneId(s.net.laneIdx, id, "lane");
            const auto& lane = s.net.lanes[i];
            if (!lane.isNormal()) throw std::runtime_error("not an ordinary road lane: " + id);
            if (!seen.insert(i).second) throw std::runtime_error("duplicate lane limit: " + id);
            if (!std::isfinite(speed) || speed < 0) throw std::runtime_error("invalid speed on " + id);
            if (!state.originalSpeed.count(id)) originals.emplace(id, lane.speed);
            changes.emplace_back(i, speed);
        }
    }

    void apply(Sim& s, NetworkUpdates& state) noexcept {
        // Transfer preallocated nodes. The comparator compares strings only.
        state.originalSpeed.merge(originals);
        for (const auto& [lane, speed] : changes) s.setLaneSpeed(lane, speed, true);
    }
};

// An ordinary graph edit never drops an override. An explicit restore owns
// the full set of changes on each named lane, including a limit whose value
// already equals the original but is still marked as dynamically imposed.
struct RestoreOverrides {
    std::vector<std::pair<int, double>> speeds;

    void prepare(Sim& s, const NetworkUpdates& history, const NetworkRequest& r, PermissionBatch& access) {
        if (r.restoreLanes.empty()) throw std::runtime_error("missing lanes to restore");
        if (s.net.version - history.published != history.attributeBatches)
            throw std::runtime_error("untracked attribute edits cannot be restored");
        if (s.sceneHasSpeedSigns) throw std::runtime_error("variable speed signs control this network");
        std::set<int> seen;
        std::vector<std::pair<int, SVCPermissions>> masks;
        for (const auto& id : r.restoreLanes) {
            const int index = sceneId(s.net.laneIdx, id, "lane");
            if (!seen.insert(index).second) throw std::runtime_error("duplicate lane to restore: " + id);
            const auto limit = history.originalSpeed.find(id);
            const auto rule = history.originalPermissions.find(id);
            if (limit == history.originalSpeed.end() && rule == history.originalPermissions.end())
                throw std::runtime_error("no tracked overrides on " + id);
            if (limit != history.originalSpeed.end()) speeds.emplace_back(index, limit->second);
            if (rule != history.originalPermissions.end()) masks.emplace_back(index, rule->second);
        }
        access.prepareRestoration(s, masks);
    }

    void apply(Sim& s, NetworkUpdates& history, const NetworkRequest& r) noexcept {
        for (const auto& [lane, speed] : speeds) s.setLaneSpeed(lane, speed, false);
        for (const auto& id : r.restoreLanes) {
            history.originalSpeed.erase(id);
            history.originalPermissions.erase(id);
        }
    }
};

// A visible vehicle can be displaced without ever leaving the road.
// Stage these rows before the commit, publish them only after it. A
// reader must observe them before the next movement or sampled frame.
static std::string editEvents(const Sim& live, const Sim& target, const NetworkRequest& r,
                              const std::vector<int>& moved) {
    if (moved.empty()) return {};
    std::ostringstream out;
    out.exceptions(std::ios::failbit | std::ios::badbit);
    out << std::setprecision(17);
    for (int v : moved) {
        const auto& k = target.kin.at(v);
        const auto& before = live.net.lanes.at(live.kin.at(v).lane);
        const auto& lane = target.net.lanes.at(k.lane);
        out << "{\"timeMs\":" << live.now << ",\"revision\":" << live.net.version + 1
            << ",\"event\":\"relocated\",\"kind\":\"network\",\"reason\":" << json(r.mode)
            << ",\"id\":" << json(live.veh.at(v).id) << ",\"fromLane\":" << json(before.id)
            << ",\"lane\":" << json(lane.id) << ",\"pos\":" << k.pos << "}\n";
    }
    return out.str();
}

static void writeEditEvents(Sim& s, NetworkUpdates& state) {
    if (state.frameEvents.empty()) return;
    s.fcdEvents << state.frameEvents;
    if (!s.fcdEvents) throw std::runtime_error("cannot write FCD road edit events");
    state.frameEvents.clear();
}

static std::string attempt(Sim& s, NetworkUpdates& state, const NetworkRequest& r, Preview& slot,
                           bool detailed = true, NetworkDraft* draft = nullptr, Preview* retired = nullptr,
                           bool listJourneys = true) {
    Preview cached = std::move(slot), plan;
    Limits limits;
    GeometryBatch geometry;
    PermissionBatch access;
    RestoreOverrides restore;
    writeEditEvents(s, state);
    std::string result, events;
    try {
        if (r.base != s.net.version) throw std::runtime_error("stale graph version");
        if (state.drain) throw std::runtime_error("construction already active");
        if (!s.pendingEdits.empty()) throw std::runtime_error("pending attribute edits");
        if (r.isGeometry()) {
            geometry.prepare(s, state, r);
        } else if (r.isLimits() || r.isAccess()) {
            if (r.isRules() && (r.limits.size() != r.permissions.size() ||
                    !std::equal(r.limits.begin(), r.limits.end(), r.permissions.begin(),
                        [](const auto& a, const auto& b) { return a.first == b.first; })))
                throw std::runtime_error("speed and access targets differ");
            if (r.isLimits()) limits.prepare(s, state, r);
            if (r.isAccess()) access.prepare(s, state, r.permissions);
        } else if (r.isRestore()) {
            restore.prepare(s, state, r, access);
        } else {
            if (s.net.version - state.published != state.attributeBatches)
                throw std::runtime_error("untracked attribute edits cannot be combined with network replacement");
            if (cached && (!detailed || cached->detailed) &&
                    (!listJourneys || cached->listJourneys) && cached->matches(s, r)) {
                plan = std::move(cached);
            } else {
                cached.reset();
                plan = std::make_unique<Prepared>(s, detailed);
                plan->listJourneys = listJourneys;
                plan->prepare(s, r, s.pool, draft);
            }
        }
        if (s.opt.fcdEditEvents && !r.preview()) {
            if (plan) {
                events = editEvents(s, plan->next, r, plan->frameBreaks);
                for (int v : plan->evacuate) {
                    const auto& lane = s.net.lanes.at(s.kin[v].lane);
                    events += "{\"timeMs\":" + std::to_string(s.now) + ",\"revision\":" +
                        std::to_string(s.net.version + 1) + ",\"event\":\"start\",\"kind\":\"teleport\","
                        "\"reason\":\"road-work\",\"id\":" + json(s.veh[v].id) +
                        ",\"lane\":" + json(lane.id) + ",\"pos\":" + std::to_string(s.kin[v].pos) + "}\n";
                }
            }
            else if (r.isGeometry()) events = editEvents(s, s, r, geometry.moved);
        }
        result = report(s, r, r.preview() ? "preview" : "published", "", plan.get(), detailed,
                        r.isGeometry() ? &geometry : nullptr, listJourneys);
    } catch (const std::exception& error) {
        return record(state, report(s, r, "rejected", error.what(), plan.get(), detailed, nullptr, listJourneys));
    }
    // Even receipt allocation or a failed write must not follow the commit.
    result = record(state, std::move(result));
    if (r.preview()) {
        if (plan && plan->reusable()) slot = std::move(plan);
    } else if (plan) {
        plan->commit(s, state);
        if (retired) *retired = std::move(plan);
    } else {
        // Only validated, non-throwing stores remain. Both attributes
        // become visible at the same step boundary and share one revision.
        if (r.isRestore()) restore.apply(s, state, r);
        if (r.isGeometry()) geometry.apply(s, state);
        if (r.isLimits()) limits.apply(s, state);
        if (r.isAccess() || r.isRestore()) access.apply(s, state);
        ++state.attributeBatches;
        s.seenNetVersion = ++s.net.version;
    }
    state.frameEvents.swap(events);
    return result;
}
}  // namespace updates

void Sim::loadNetworkUpdates() {
    namespace fs = std::filesystem;
    if (opt.interactive()) throw std::runtime_error("network schedules require batch mode");
    std::ifstream in(opt.netUpdatesFile);
    if (!in) throw std::runtime_error("cannot open " + opt.netUpdatesFile);
    auto state = std::make_shared<NetworkUpdates>();
    state->scheduled = true;
    const auto dir = fs::absolute(opt.netUpdatesFile).parent_path();
    int number = 0;
    for (std::string line; std::getline(in, line);) {
        ++number;
        updates::fingerprint(state->scheduleCRC, line);
        const auto start = line.find_first_not_of(" \t\r");
        if (start == line.npos || line[start] == '#') continue;
        try {
            state->requests.push_back(updates::parse(line, dir));
        } catch (const std::exception& e) {
            throw std::runtime_error(opt.netUpdatesFile + ":" + std::to_string(number) + ": " + e.what());
        }
    }
    if (!in.eof()) throw std::runtime_error("network schedule read error");
    std::stable_sort(state->requests.begin(), state->requests.end(),
                     [](const auto& a, const auto& b) { return a.at < b.at; });
    if (opt.netReceiptsFile.empty()) opt.netReceiptsFile = opt.netUpdatesFile + ".jsonl";
    netUpdates = std::move(state);
}

namespace {
namespace fs = std::filesystem;

// A path may not yet exist. Compare its resolved parent and name as well
// as the identity of existing files, including hard links. Build an index
// so a large update plan is not compared pairwise with every output.
struct OutputPaths {
    std::set<fs::path> names;
    std::set<std::pair<dev_t, ino_t>> identities;

    bool add(const std::string& path) {
        if (path.empty()) return true;
        if (!names.insert(fs::weakly_canonical(fs::absolute(path))).second) return false;
        struct stat info{};
        if (::stat(path.c_str(), &info) == 0)
            return identities.emplace(info.st_dev, info.st_ino).second;
        if (errno != ENOENT && errno != ENOTDIR)
            throw std::system_error(errno, std::generic_category(), "cannot inspect " + path);
        return true;
    }

    void checkInput(const std::string& path) const {
        if (path.empty()) return;
        struct stat info{};
        const bool exists = ::stat(path.c_str(), &info) == 0;
        if (!exists && errno != ENOENT && errno != ENOTDIR)
            throw std::system_error(errno, std::generic_category(), "cannot inspect " + path);
        if (names.count(fs::weakly_canonical(fs::absolute(path))) ||
                (exists && identities.count({info.st_dev, info.st_ino})))
            throw std::runtime_error("output conflict: would replace an input " + path);
    }

    void checkSources(const NetworkUpdates& state) const {
        checkInput(state.sourcePath);
        auto check = [&](const NetworkRequest& r) {
            checkInput(r.path);
            checkInput(r.mapping);
        };
        if (state.drain) check(*state.drain);
        for (const auto& r : state.requests) check(r);
    }
};
}  // namespace

void updates::validatePaths(const Sim& s) {
    const auto& o = s.opt;
    OutputPaths outputs;
    auto writer = [&](const std::string& path) {
        if (!outputs.add(path)) throw std::runtime_error("output conflict: multiple writers for " + path);
    };
    for (const auto& f : {o.xmlTripPath, o.xmlFcdPath, o.xmlSummaryPath, o.xmlRoutePath, o.xmlStatisticsPath,
                          o.xmlStopPath, o.xmlChangePath, o.xmlPersonSummaryPath})
        writer(f);
    for (const auto& f : o.state.files) writer(f);
    // Measurements sharing an exact path use a single XmlOutput.
    std::map<std::string, std::string> files;
    for (const auto& definition : o.measurements) {
        std::string root;
        const auto f = Measurements::destination(definition, &root);
        if (f == "NUL") continue;
        auto [it, fresh] = files.emplace(f, root);
        if (fresh) writer(f);
        else if (it->second != root) throw std::runtime_error("output conflict: measurement types differ for " + f);
    }
    if (!o.sumoMode) {
        const std::string suffix = o.gzip ? ".gz" : "";
        writer(o.outPrefix + "tripinfo.csv");
        writer(o.outPrefix + "collisions.csv");
        writer(o.outPrefix + "summary.txt");
        if (o.summaryPeriod > 0) writer(o.outPrefix + "summary.csv");
        if (o.edgedataPeriod > 0) writer(o.outPrefix + "edgedata.csv");
        if (o.lcOutput) writer(o.outPrefix + "lanechange.csv" + suffix);
        if (o.fcd) writer(o.outPrefix + "fcd.csv" + suffix);
        if (!s.persons.empty()) {
            writer(o.outPrefix + "personinfo.csv");
            if (o.fcd || o.fcdStdout) writer(o.outPrefix + "personfcd.csv" + suffix);
        }
        if (o.stopOutput) writer(o.outPrefix + "stopinfo.csv");
        if (o.deadlockOutput) writer(o.outPrefix + "deadlocks.xml");
        if (o.railsignalBlockOutput) writer(o.outPrefix + "railsignal_blocks.xml");
        if (o.railsignalVehicleOutput) writer(o.outPrefix + "railsignal_vehicles.xml");
        // Keep the reserved names for input and receipt checks, including
        // a report that a restored checkpoint may enable.
        for (const auto* name : Options::nativeOutputs)
            if (std::string_view(name) != "fcd-events.jsonl") outputs.add(o.outPrefix + name);
    }
    auto log = [&](const std::string& f) {
        if (!f.empty() && (fs::is_symlink(f) || !outputs.add(f)))
            throw std::runtime_error("update log conflict: would replace an output " + f);
    };
    log(o.netReceiptsFile);
    if (o.fcdEvents) log(o.outPrefix + "fcd-events.jsonl");
    for (const auto& f : {s.stateScene, o.netUpdatesFile, o.editsFile, o.state.load}) outputs.checkInput(f);
    if (s.netUpdates) outputs.checkSources(*s.netUpdates);
}

void updates::checkStatePath(const NetworkUpdates& state, const std::string& path) {
    // Also covers periodic saves and paths supplied by an in-process client.
    OutputPaths outputs;
    outputs.add(path);
    outputs.checkSources(state);
}

void Sim::openUpdateLogs() {
    if (!opt.state.load.empty()) updates::validatePaths(*this);
    const std::string events = opt.fcdEvents ? opt.outPrefix + "fcd-events.jsonl" : "";
    if (netUpdates && netUpdates->scheduled) {
        netUpdates->receipts.open(opt.netReceiptsFile);
        if (!netUpdates->receipts) throw std::runtime_error("cannot open " + opt.netReceiptsFile);
    }
    if (!events.empty()) {
        fcdEvents.open(events);
        if (!fcdEvents) throw std::runtime_error("cannot open " + events);
    }
}

std::string updates::publish(Sim& live, const NetworkRequest& request, Preview& slot, bool detailed,
                             NetworkDraft* draft, Preview* retired, bool listJourneys) {
    if (!request.liveRoads() && !listJourneys) throw std::runtime_error("journey summaries require live roads");
    if (request.isLimits() || request.isAccess() || request.isRestore() || request.isGeometry()) slot.reset();
    auto state = live.netUpdates ? live.netUpdates : std::make_shared<NetworkUpdates>();
    auto result = attempt(live, *state, request, slot, detailed, draft, retired, listJourneys);
    if (!live.netUpdates && (state->published || state->attributeBatches)) live.netUpdates = std::move(state);
    return result;
}

// A request after the last step, or after the run ran out of traffic, would
// otherwise leave no trace in the receipts.
void Sim::finishNetworkUpdates() {
    using namespace updates;
    auto& st = *netUpdates;
    writeEditEvents(*this, st);
    auto seconds = [](Time t) {
        std::ostringstream out;
        out << STEPS2TIME(t) << " s";
        return out.str();
    };
    if (st.drain) {
        record(st, report(*this, *st.drain, "skipped", "simulation ended at " + seconds(now) + " during construction"));
        st.drain.reset();
    }
    for (const auto& r : st.requests)
        record(st, report(*this, r, "skipped", "simulation ended at " + seconds(now) + " before " + seconds(r.at)));
    st.requests.clear();
}

bool Sim::updateHolds(int v) const {
    const auto& d = netUpdates->drain;
    if (netUpdates->waiting.count(v)) return true;
    if (!d || veh[v].status != VehStatus::PENDING) return false;
    const auto& id = net.edges[curEdge(v)].id;
    return std::find(d->sources.begin(), d->sources.end(), id) != d->sources.end();
}

void Sim::processNetworkUpdates() {
    using namespace updates;
    auto& st = *netUpdates;
    // A batch can share a preview only within this single step boundary.
    Preview slot;
    while (!st.requests.empty() && st.requests.front().at <= now) {
        const auto& r = st.requests.front();
        if (r.mode == "cancel" || r.mode == "drain") {
            slot.reset();
            std::string error;
            if (r.base != net.version) error = "stale graph version";
            else if (r.mode == "cancel") {
                if (!st.drain) error = "no construction";
            } else if (st.drain) error = "construction already active";
            else if (net.version - st.published != st.attributeBatches ||
                     nextScheduledEdit < scheduledEdits.size() || !pendingEdits.empty())
                error = "construction cannot overlap attribute edits";
            else if (!transfer.empty() || opt.maxDepartDelay >= 0 || opt.interactive() || !persons.empty() || railActive)
                error = "drain requires batch road traffic without transfers or departure expiry";
            else {
                std::set<int> seen;
                for (const auto& source : r.sources) {
                    const auto edge = net.edgeIdx.find(source);
                    if (edge == net.edgeIdx.end() || !net.edges[edge->second].isNormal()
                            || !net.edges[edge->second].predecessors.empty() || !seen.insert(edge->second).second) {
                        error = "drain requires distinct source edges without incoming traffic: " + source;
                        break;
                    }
                }
            }
            if (!error.empty()) record(st, report(*this, r, "rejected", error));
            else if (r.mode == "cancel") {
                record(st, report(*this, r, "cancelled", ""));
                st.drain.reset();
            } else {
                record(st, report(*this, r, "draining", ""));
                st.drain = r;
            }
        } else attempt(*this, st, r, slot);
        st.requests.pop_front();
    }
    slot.reset();
    if (st.drain) {
        // Hold all entrances together. Restrict the per-step check to their
        // approach lanes, downstream junctions and committed movements.
        bool occupied = false, crossing = false;
        auto busy = [&](int l) { return !lanes[l].vehs.empty() || !lanes[l].partials.empty(); };
        for (const auto& source : st.drain->sources) {
            const auto& edge = net.edges.at(net.edgeIdx.at(source));
            occupied |= std::any_of(edge.lanes.begin(), edge.lanes.end(), busy);
            if (occupied || edge.toJ < 0) continue;
            const auto& j = net.junctions[edge.toJ];
            crossing |= std::any_of(j.intLanes.begin(), j.intLanes.end(), busy);
            for (int lane : j.incLanes) for (int link : net.lanes[lane].links)
                for (const auto& a : approaching[link])
                    crossing |= a.willPass && veh[a.veh].status == VehStatus::RUNNING;
        }
        if (now >= st.drain->deadline || (!occupied && !crossing)) {
            auto r = std::move(*st.drain);
            st.drain.reset();
            if (now >= r.deadline) record(st, report(*this, r, "timeout", ""));
            else attempt(*this, st, r, slot);
        }
    }
    writeEditEvents(*this, st);
    if (st.live.enabled) {
        resumeLiveTraffic(*this);
        return;  // live road holds are event-driven, with no per-tick scan
    }
    for (auto it = st.waiting.begin(); it != st.waiting.end();) {
        const int v = it->first;
        if (it->second > now) { ++it; continue; }
        const auto status = veh[v].status;
        if (status == VehStatus::PENDING || status == VehStatus::RUNNING) {
            if (repairRoute(*this, v, firstBrokenTurn(*this, v)) == Repair::Waiting) {
                it->second = now + TIME2STEPS(1);
                ++it;
                continue;
            }
            if (status == VehStatus::RUNNING) updateBestLanes(v, true);
        }
        it = st.waiting.erase(it);
    }
}

}  // namespace ps
