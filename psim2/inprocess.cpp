// Optional, process-local transport for the TraCI command processor.
// The caller copies the borrowed response before issuing the next command.
#include "../experimental/inprocess/psim2.h"
#include "options.hpp"
#include "net_update.hpp"
#include "traci.hpp"
#include "city_input.hpp"
#include "city_routing.hpp"
#include "city_frame.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>
#include <string_view>
#include <unordered_set>
#include <unistd.h>

namespace {
using Draft = std::unique_ptr<ps::updates::NetworkDraft>;
// An opt-in embedded preloader also has a single retirement slot.
// A retired plan owns the old data after the no-throw graph exchange.
// It never owns the episode's output streams or its worker pool.
class RoadCleanup {
public:
    RoadCleanup() : worker([this] { run(); }) {}
    ~RoadCleanup() {
        {
            std::lock_guard<std::mutex> lock(mutex);
            closing = true;
        }
        changed.notify_one();
        worker.join();
    }

    // No allocation or waiting after the commit. On contention the
    // owner destroys this plan normally. Never queue another graph.
    void offer(ps::updates::Preview& plan) noexcept { retire(plan, pending); }
    void offer(Draft& draft) noexcept { retire(draft, obsolete); }

private:
    template<class T> void retire(T& plan, T& target) noexcept {
        if (!plan || !mutex.try_lock()) return;
        std::lock_guard<std::mutex> lock(mutex, std::adopt_lock);
        if (busy) return;
        busy = true;
        target.swap(plan);
        changed.notify_one();
    }

    void run() {
        std::unique_lock<std::mutex> lock(mutex);
        while (true) {
            changed.wait(lock, [&] { return closing || pending || obsolete; });
            if (!pending && !obsolete) return;
            auto old = std::move(pending);
            auto draft = std::move(obsolete);
            lock.unlock();
            old.reset();
            draft.reset();
            lock.lock();
            busy = false;
        }
    }
    std::mutex mutex;
    std::condition_variable changed;
    ps::updates::Preview pending;
    Draft obsolete;
    bool busy = false;
    bool closing = false;
    std::thread worker;
};

struct Episode {
    explicit Episode(const ps::Options& options) : sim(options) {}
    ps::Sim sim;
    std::unique_ptr<ps::TraciSession> session;
    ps::wire::Writer reply;
    // Inspecting a road between preview and commit uses reply, leaving
    // the last encoded vehicle frame available in a separate buffer.
    ps::wire::Writer vehicleReply;
    struct FrameKey {
        ps::Time time;
        long long revision;
        uint64_t epoch;
        bool clipped;
        std::array<double, 4> bounds;
    };
    std::optional<FrameKey> lastFrame;
    std::vector<ps::Sim::FramePoint> framePoints;
    std::vector<ps::wire::Writer> frameBlocks;
    std::string receipt;
    ps::city::Catalog catalog;
    ps::updates::Preview preview;
    std::unique_ptr<RoadCleanup> cleanup;
    void clearPreview() {
        if (cleanup) cleanup->offer(preview);
        preview.reset();
    }
    const std::thread::id owner = std::this_thread::get_id();
    const pid_t pid = getpid();
    bool failed = false;
};

std::mutex accessMutex;
std::unique_ptr<Episode> current;
uint64_t lastFrameEpoch = 0;  // protected by accessMutex
thread_local char diagnostic[2048];

// One pending or completed graph per process. The worker has no session
// pointer and never takes the access lock. Never hold this lock during a
// parse, an exchange, a join or destruction of a large graph.
struct Preload {
    std::mutex mutex;
    // Only the build entry point takes reader. Do not make an owner
    // step or cancellation wait for file parsing or graph construction.
    std::mutex reader;
    std::atomic<uint64_t> generation{0};
    Draft pending, ready;

    Draft reset(uint64_t ticket = 0) {
        std::lock_guard<std::mutex> lock(mutex);
        if (ticket && generation != ticket) return {};
        ++generation;
        // These slots are mutually exclusive. Destruction belongs to
        // the caller and always occurs after releasing the mutex.
        return pending ? std::move(pending) : std::move(ready);
    }
} preload;

// Native drafts are bound to their reservation revision. Closing an
// editor or publishing a different revision retires the draft without
// waiting for the reader. The public XML conversion can still finish.
void discardDraft(Episode& e) {
    if (!e.cleanup) return;
    auto stale = preload.reset();
    e.cleanup->offer(stale);
}

void publishLocal(Episode& e, const ps::NetworkRequest& request, const char** result) {
    const auto version = e.sim.net.version;
    e.clearPreview();
    e.receipt = ps::updates::publish(e.sim, request, e.preview);
    if (version != e.sim.net.version) discardDraft(e);
    *result = e.receipt.c_str();
}

// The C boundary must never unwind through Python. Return a thread-local
// error for exceptional failures. Normal TraCI errors travel in the reply.
template<class F> const char* boundary(F action) noexcept {
    try {
        action();
        return nullptr;
    } catch (const std::exception& e) {
        std::snprintf(diagnostic, sizeof(diagnostic), "%s", e.what());
    } catch (...) {
        std::snprintf(diagnostic, sizeof(diagnostic), "unknown native exception in psim2");
    }
    return diagnostic;
}

template<class F> const char* guarded(F action) noexcept {
    return boundary([&] {
        std::lock_guard<std::mutex> lock(accessMutex);
        action();
    });
}

Episode& episode() {
    if (!current) throw std::runtime_error("no active psim2 episode");
    if (current->owner != std::this_thread::get_id() || current->pid != getpid())
        throw std::runtime_error("psim2 requires its creating process and thread");
    return *current;
}
}

extern "C" const char* psim2_start(int count, const char* const* args) noexcept {
    return guarded([&] {
        if (current) throw std::runtime_error("a psim2 episode is already active");
        if (count < 1 || !args) throw std::runtime_error("missing psim2 scene");
        for (int i = 0; i < count; ++i) if (!args[i]) throw std::runtime_error("null psim2 argument");
        ps::Options options;
        ps::cfOwner = ps::lcOwnEdge = ps::execTaskOrder = ps::execTaskLane = -1;
        ps::execTaskSeq = 0;
        ps::cfComputeLC = false;
        ps::Sim::rsSpec = nullptr;
        ps::parseOptions(options, count - 1, args + 1);
        if (!options.sumoMode || options.remotePort || options.listenFd >= 0)
            throw std::runtime_error("embedded mode requires a SUMO scene without a remote port");
        options.embedded = true;
        auto next = std::make_unique<Episode>(options);
        next->sim.load(args[0]);
        next->sim.beginRun();
        next->sim.transferLog.resize(4096);
        next->session = std::make_unique<ps::TraciSession>(next->sim);
        current = std::move(next);
    });
}

// These scalar view queries in TraciSession::get use existing state.
// In particular this excludes link decisions and subscription changes.
static bool viewField(int domain, int field) {
    using namespace ps::tc;
    if (domain == CMD_GET_SIM_VARIABLE)
        return field == VAR_TIME || field == VAR_TIME_STEP || field == VAR_DELTA_T;
    if (domain == CMD_GET_LANE_VARIABLE)
        return field == TRACI_ID_LIST || field == ID_COUNT || field == VAR_SHAPE ||
               field == VAR_LENGTH || field == VAR_MAXSPEED || field == LANE_EDGE_ID ||
               field == LANE_ALLOWED || field == LANE_DISALLOWED || field == LANE_LINK_NUMBER;
    if (domain == CMD_GET_TL_VARIABLE)
        return field == TRACI_ID_LIST || field == ID_COUNT || field == TL_RED_YELLOW_GREEN_STATE ||
               field == TL_CURRENT_PHASE || field == TL_CURRENT_PROGRAM || field == TL_PHASE_DURATION ||
               field == TL_NEXT_SWITCH || field == TL_SPENT_DURATION || field == VAR_NAME;
    if (domain == CMD_GET_VEHICLE_VARIABLE)
        return field == TRACI_ID_LIST || field == ID_COUNT || field == VAR_SPEED || field == VAR_POSITION ||
               field == VAR_ANGLE || field == VAR_ROAD_ID || field == VAR_LANE_ID || field == VAR_LANE_INDEX ||
               field == VAR_LANEPOSITION || field == VAR_TYPE || field == VAR_LENGTH;
    return false;
}

// A read can precede a rewind or same-clock edit in the same packet.
// Require every command to have just a field and an object ID.
static bool readsView(ps::wire::Reader commands) {
    if (!commands.left() || commands.left() > ps::TraciSession::maxMessage - 4) return false;
    while (commands.left()) {
        auto body = commands.command();
        if (body.left() < 6) return false;
        const int domain = body.byte();
        if (!viewField(domain, body.byte())) return false;
        const int length = body.integer();
        if (length < 0 || size_t(length) != body.left()) return false;
    }
    return true;
}

extern "C" const char* psim2_exchange(const uint8_t* data, size_t length, const uint8_t** result, size_t* size) noexcept {
    return guarded([&] {
        auto& e = episode();
        if (!data || !result || !size || e.failed) throw std::runtime_error("invalid or failed psim2 exchange");
        e.failed = true;
        // A command can change vehicle state, load a checkpoint at the
        // very same time and revision, or step. Invalidate before dispatch.
        const ps::wire::Reader commands(data, length);
        if ((e.preview || e.lastFrame || !e.framePoints.empty()) && !readsView(commands)) {
            e.clearPreview();
            e.lastFrame.reset();
            e.framePoints.clear();
        }
        const auto version = e.sim.net.version;
        e.reply = e.session->dispatch(commands);
        if (version != e.sim.net.version) discardDraft(e);
        if (e.reply.data.size() > ps::TraciSession::maxMessage - 4)
            throw std::runtime_error("response too large");
        *result = e.reply.data.data();
        *size = e.reply.data.size();
        e.failed = false;
    });
}

extern "C" const char* psim2_reserve_network(uint64_t* ticket) noexcept {
    return guarded([&] {
        auto& e = episode();
        if (!ticket || e.failed) throw std::runtime_error("invalid network preload");
        if (!e.cleanup) e.cleanup = std::make_unique<RoadCleanup>();
        auto request = std::make_unique<ps::updates::NetworkDraft>(e.sim);
        discardDraft(e);
        std::lock_guard<std::mutex> lock(preload.mutex);
        *ticket = preload.generation;
        preload.pending = std::move(request);
    });
}

extern "C" const char* psim2_build_network(uint64_t ticket, const char* path) noexcept {
    return boundary([&] {
        if (!ticket || !path) throw std::runtime_error("invalid network preload arguments");
        const auto superseded = [ticket] { return ticket != preload.generation.load(std::memory_order_acquire); };
        if (superseded()) return;
        // Bound native parse memory when an editor queues several
        // candidates at once. Late workers recheck after acquiring reader.
        std::lock_guard<std::mutex> oneReader(preload.reader);
        Draft job;
        {
            std::lock_guard<std::mutex> lock(preload.mutex);
            if (ticket != preload.generation) return;  // superseded or closed
            if (!preload.pending) throw std::runtime_error("network preload already started");
            job.swap(preload.pending);
        }
        if (!job->read(path, superseded)) return;
        std::lock_guard<std::mutex> lock(preload.mutex);
        if (ticket == preload.generation) preload.ready = std::move(job);
    });
}

extern "C" const char* psim2_drop_network(uint64_t ticket) noexcept {
    return boundary([&] {
        if (!ticket) throw std::runtime_error("invalid network preload ticket");
        preload.reset(ticket);
    });
}

extern "C" const char* psim2_discard_network_preparation() noexcept {
    return guarded([] {
        auto& e = episode();
        if (e.failed) throw std::runtime_error("failed psim2 session");
        e.clearPreview();
        discardDraft(e);
    });
}

// The same ownership and lifetime rules as psim2_exchange apply.
extern "C" const char* psim2_publish_network_policy(const char* path, const char* mapping, long long base,
                                                    int preview, int migrate, double limit, int detailed,
                                                    int construction, const char** result) noexcept {
    return psim2_publish_network_flags(path, mapping, base, preview, migrate, limit, detailed ? 3 : 2,
                                       construction, result);
}

extern "C" const char* psim2_publish_network_flags(const char* path, const char* mapping, long long base,
                                                   int preview, int migrate, double limit, int details,
                                                   int construction, const char** result) noexcept {
    return guarded([&] {
        auto& e = episode();
        if (!path || !mapping || !result || e.failed) throw std::runtime_error("invalid network publication");
        if (details < 0 || details > 3 || (construction < 2 && !(details & 2)))
            throw std::runtime_error("invalid network detail flags");
        if (!(limit > 0 && limit <= 100)) throw std::runtime_error("invalid maximum displacement");
        ps::NetworkRequest request;
        request.at = e.sim.now;
        request.base = base;
        switch (construction) {
            case 0: request.mode = preview ? "dryRun" : "publish"; break;
            case 1: request.mode = preview ? "dryBuild" : "build"; break;
            case 2: request.mode = preview ? "dryLive" : "live"; break;
            case 3: request.mode = preview ? "dryRoam" : "roam"; break;
            default: throw std::runtime_error("invalid construction mode");
        }
        request.path = path;
        request.mapping = mapping;
        request.migrateOccupied = migrate != 0 || construction != 0;
        request.maxDisplacement = limit;
        Draft draft;
        if (base == e.sim.net.version) {
            std::lock_guard<std::mutex> lock(preload.mutex);
            draft.swap(preload.ready);
        }
        ps::updates::Preview retired;
        const auto version = e.sim.net.version;
        e.receipt = ps::updates::publish(e.sim, request, e.preview, details & 1, draft.get(), &retired, details & 2);
        if (version != e.sim.net.version) e.framePoints.clear();
        if (e.cleanup) e.cleanup->offer(retired);
        if (version != e.sim.net.version) discardDraft(e);
        *result = e.receipt.c_str();
    });
}

extern "C" const char* psim2_submit_trips(long long base, size_t count, const psim2_trip* trips,
                                           const char** result) noexcept {
    return guarded([&] {
        auto& e = episode();
        if (!result || e.failed || !count || count > 65536 || !trips)
            throw std::runtime_error("invalid demand batch");
        if (base != e.sim.net.version) throw std::runtime_error("stale demand revision");
        e.clearPreview();
        e.lastFrame.reset();
        e.framePoints.clear();
        if (!e.sim.frameEpoch) e.sim.frameEpoch = ++lastFrameEpoch;
        // Invalid commands have individual receipts. An unexpected engine
        // failure during admission invalidates the session, as for exchange.
        e.failed = true;
        e.receipt = ps::city::submit(e.sim, e.catalog, count, trips);
        *result = e.receipt.c_str();
        e.failed = false;
    });
}

extern "C" const char* psim2_plan_routes(long long base, size_t count, const psim2_trip* trips,
                                         const char** result) noexcept {
    return guarded([&] {
        auto& e = episode();
        auto& s = e.sim;
        if (!result || e.failed || !count || count > 4096 || !trips)
            throw std::runtime_error("invalid route batch");
        if (base != s.net.version) throw std::runtime_error("stale route revision");
        if (!s.netUpdates || !s.netUpdates->live.enabled || s.rtViaSucc.empty())
            throw std::runtime_error("activate live roads before planning routes");
        if (!s.frameEpoch) s.frameEpoch = ++lastFrameEpoch;
        e.receipt = ps::city::planRoutes(s, s.pool, count, trips);
        *result = e.receipt.c_str();
    });
}

extern "C" const char* psim2_mobility_clock(int64_t* time, long long* revision, uint64_t* epoch) noexcept {
    return guarded([&] {
        auto& e = episode();
        if (!time || !revision || !epoch || e.failed) throw std::runtime_error("invalid mobility clock request");
        if (!e.sim.frameEpoch) e.sim.frameEpoch = ++lastFrameEpoch;
        *time = e.sim.now;
        *revision = e.sim.net.version;
        *epoch = e.sim.frameEpoch;
    });
}

extern "C" const char* psim2_transfer_events(uint64_t after, uint64_t epoch, const char** result) noexcept {
    return guarded([&] {
        auto& e = episode();
        auto& s = e.sim;
        if (!result || e.failed || after > s.transferSequence) throw std::runtime_error("invalid transfer cursor");
        if (!s.frameEpoch) s.frameEpoch = ++lastFrameEpoch;
        if ((epoch && epoch != s.frameEpoch) || (after && !epoch))
            throw std::runtime_error("missing or stale transfer epoch");
        e.receipt = ps::city::transfers(s, after);
        *result = e.receipt.c_str();
    });
}

static void observeFrameSlots(Episode& e) {
    auto& s = e.sim;
    if (s.frameSegments.size() != s.veh.size()) {
        // A preview preceding the first observation must learn about
        // the same slots, or be abandoned if allocation fails.
        auto plan = std::move(e.preview);
        s.frameSegments.resize(s.veh.size());
        if (plan) plan->observeNewSlots(s);
        e.preview = std::move(plan);
    }
    if (!s.frameEpoch) s.frameEpoch = ++lastFrameEpoch;
}

extern "C" const char* psim2_mobility_details(int64_t time, long long revision, uint64_t epoch, int flags,
                                               size_t nv, const int* cars, size_t np, const int* people,
                                               const char** result) noexcept {
    return guarded([&] {
        auto& e = episode();
        auto& s = e.sim;
        if (!result || e.failed || (flags & ~(1 | 8 | 16)) || nv > 65536 || np > 65536 - nv ||
                (nv && !cars) || (np && !people))
            throw std::runtime_error("invalid activity selection");
        if (!epoch || epoch != s.frameEpoch || time != s.now || revision != s.net.version)
            throw std::runtime_error("stale activity selection");
        if (nv) observeFrameSlots(e);
        const ps::city::Selection selected{cars, nv, people, np};
        e.receipt = ps::city::frame(s, flags, &selected);
        *result = e.receipt.c_str();
    });
}

extern "C" const char* psim2_mobility_frame(int flags, const char** result) noexcept {
    return guarded([&] {
        auto& e = episode();
        if (!result || e.failed || flags < 0 || flags > 31) throw std::runtime_error("invalid mobility frame");
        observeFrameSlots(e);
        e.receipt = ps::city::frame(e.sim, flags);
        *result = e.receipt.c_str();
    });
}

extern "C" const char* psim2_road_work_state(int roads, const char** result) noexcept {
    return psim2_road_work_state_ex(roads == 0 || roads == 1 ? roads : -1, result);
}

extern "C" const char* psim2_road_work_state_ex(int flags, const char** result) noexcept {
    return guarded([&] {
        auto& e = episode();
        if (!result || e.failed || flags < 0 || flags > 3) throw std::runtime_error("invalid road status query");
        if (!e.sim.frameEpoch) e.sim.frameEpoch = ++lastFrameEpoch;
        e.receipt = ps::updates::roadWorkState(e.sim, flags & 1, flags & 2);
        *result = e.receipt.c_str();
    });
}

extern "C" const char* psim2_publish_network_ex(const char* path, const char* mapping, long long base,
                                                int preview, int migrate, double limit, int detailed,
                                                const char** result) noexcept {
    return psim2_publish_network_policy(path, mapping, base, preview, migrate, limit, detailed, 0, result);
}

// Existing native clients keep the original ABI and all physical rows.
extern "C" const char* psim2_publish_network(const char* path, const char* mapping, long long base,
                                             int preview, int migrate, double limit, const char** result) noexcept {
    return psim2_publish_network_ex(path, mapping, base, preview, migrate, limit, 1, result);
}

static void encodeVehicle(const ps::Sim& s, int v, ps::wire::Writer& out) {
    const auto& x = s.veh[v];
    const auto& k = s.kin[v];
    const bool parked = x.status == ps::VehStatus::PARKING;
    const auto p = s.visiblePosition(v);
    out.integer(v);
    out.unsigned64(s.frameSegments[v]);
    out.real(p.x);
    out.real(p.y);
    out.real(ps::traciVehicleAngle(s, v, &p));
    out.real(k.speed);
    out.real(k.pos);
    const std::string_view lane = parked ? std::string_view{} : std::string_view(s.net.lanes[k.lane].id);
    const std::string_view names[] = {x.id, lane, s.vt(v).id};
    for (const auto name : names) out.integer(int(name.size()));
    for (const auto name : names)
        if (!name.empty()) out.data.insert(out.data.end(), name.begin(), name.end());
}

static void encodeFrame(Episode& e, const std::vector<int>& vehicles) {
    auto& s = e.sim;
    auto& out = e.vehicleReply;
    if (!s.pool.parallelEnabled() || vehicles.size() < 1024) {
        for (int v : vehicles) encodeVehicle(s, v, out);
        return;
    }
    // Variable label lengths make row offsets unknown. Encode disjoint
    // ranges in private buffers, then concatenate in vehicle ID order.
    const int blocks = std::min(int(vehicles.size() / 128), s.pool.size() * 4);
    if (int(e.frameBlocks.size()) < blocks) e.frameBlocks.resize(blocks);
    s.pool.setTag(ps::ThreadPool::T_OTHER);
    s.pool.parallel_for(blocks, [&](int i) {
        auto& part = e.frameBlocks[i];
        part.data.clear();
        const size_t end = vehicles.size() * (i + 1) / blocks;
        for (size_t j = vehicles.size() * i / blocks; j < end; ++j)
            encodeVehicle(s, vehicles[j], part);
    }, 1);
    size_t size = out.data.size();
    for (int i = 0; i < blocks; ++i) size += e.frameBlocks[i].data.size();
    out.data.reserve(size);
    for (int i = 0; i < blocks; ++i) out.append(e.frameBlocks[i]);
}

// Private memory transport. Header and fixed-width row fields use
// network byte order. Copy the borrowed reply before the next command.
extern "C" const char* psim2_vehicle_frame_ex(const double* bounds, const uint8_t** result, size_t* length) noexcept {
    return guarded([&] {
        auto& e = episode();
        if (!result || !length || e.failed) throw std::runtime_error("invalid vehicle frame request");
        ps::geom::Boundary window;
        if (bounds) {
            window.xmin = bounds[0];
            window.ymin = bounds[1];
            window.xmax = bounds[2];
            window.ymax = bounds[3];
            if (!std::isfinite(window.xmin) || !std::isfinite(window.ymin) ||
                    !std::isfinite(window.xmax) || !std::isfinite(window.ymax) ||
                    window.xmin > window.xmax || window.ymin > window.ymax)
                throw std::runtime_error("invalid vehicle frame bounds");
        }
        auto& s = e.sim;
        observeFrameSlots(e);
        auto& out = e.vehicleReply;
        const Episode::FrameKey key{s.now, s.net.version, s.frameEpoch, bounds != nullptr,
            bounds ? std::array<double, 4>{bounds[0], bounds[1], bounds[2], bounds[3]} : std::array<double, 4>{}};
        const auto& old = e.lastFrame;
        if (!old || old->time != key.time || old->revision != key.revision || old->epoch != key.epoch ||
                old->clipped != key.clipped || old->bounds != key.bounds) {
            e.lastFrame.reset();
            const auto vehicles = s.fcdVehicles(bounds ? &window : nullptr, bounds ? &e.framePoints : nullptr);
            out.data.clear();
            out.unsigned64(s.now);
            out.unsigned64(s.net.version);
            out.unsigned64(s.frameEpoch);
            out.integer(int(vehicles.size()));
            encodeFrame(e, vehicles);
            e.lastFrame = key;
        }
        *result = out.data.data();
        *length = out.data.size();
    });
}

extern "C" const char* psim2_vehicle_frame(const uint8_t** result, size_t* length) noexcept {
    return psim2_vehicle_frame_ex(nullptr, result, length);
}

// A lane query never starts vehicle-segment tracking and cannot change
// or consume a staged road. The first observation after a rewind assigns
// the same epoch regardless of which frame the caller reads first.
extern "C" const char* psim2_lane_geometry(size_t count, const char* const* ids,
                                           const uint8_t** result, size_t* length) noexcept {
    return guarded([&] {
        auto& e = episode();
        auto& s = e.sim;
        if (!result || !length || e.failed || (count && !ids) || count > s.net.lanes.size())
            throw std::runtime_error("invalid lane geometry request");
        std::vector<int> lanes;
        if (count) {
            lanes.reserve(count);
            std::unordered_set<int> selected;
            for (size_t i = 0; i < count; ++i) {
                if (!ids[i] || !*ids[i]) throw std::runtime_error("missing lane ID");
                auto it = s.net.laneIdx.find(ids[i]);
                if (it == s.net.laneIdx.end()) throw std::runtime_error(std::string("unknown lane: ") + ids[i]);
                if (!selected.insert(it->second).second) throw std::runtime_error("duplicate lane ID");
                lanes.push_back(it->second);
            }
        } else if (s.netUpdates) {
            // Disjoint sets by construction. Return a full replacement for
            // the local overlay, so missed edits and undo need no event log.
            for (const auto& item : s.netUpdates->laneOffsets) lanes.push_back(s.net.laneIdx.at(item.first));
            for (const auto& item : s.netUpdates->originalShape) lanes.push_back(s.net.laneIdx.at(item.first));
            std::sort(lanes.begin(), lanes.end(), [&](int a, int b) { return s.net.lanes[a].id < s.net.lanes[b].id; });
        }
        if (!s.frameEpoch) s.frameEpoch = ++lastFrameEpoch;
        auto& out = e.reply;
        out.data.clear();
        out.unsigned64(s.now);
        out.unsigned64(s.net.version);
        out.unsigned64(s.frameEpoch);
        out.unsigned64(s.netUpdates ? s.netUpdates->published : 0);
        out.integer(int(lanes.size()));
        for (int l : lanes) {
            const auto& lane = s.net.lanes.at(l);
            if (lane.shape.size() > size_t(std::numeric_limits<int>::max()) ||
                    lane.id.size() > size_t(std::numeric_limits<int>::max()))
                throw std::runtime_error("lane geometry field too large");
            out.string(lane.id);
            out.real(lane.length);
            out.real(lane.width);
            out.integer(int(lane.shape.size()));
            for (const auto& point : lane.shape) {
                out.real(point.x);
                out.real(point.y);
            }
        }
        *result = out.data.data();
        *length = out.data.size();
    });
}

extern "C" const char* psim2_network_revision(long long* result) noexcept {
    return guarded([&] {
        auto& e = episode();
        if (!result || e.failed) throw std::runtime_error("invalid revision query");
        *result = e.sim.net.version;
    });
}

// The arrays are borrowed only for the duration of this owner-thread call.
static const char* laneAttributes(const char* mode, long long base, size_t count, const char* const* ids,
                                  const double* speeds, const char* const* classes, const char** result) noexcept {
    return guarded([&] {
        auto& e = episode();
        ps::NetworkRequest request;
        request.at = e.sim.now;
        request.base = base;
        request.mode = mode;
        const bool limits = request.isLimits(), access = request.isAccess();
        if (!result || !ids || e.failed || (limits && !speeds) || (access && !classes))
            throw std::runtime_error("invalid lane attribute arrays");
        if (limits) request.limits.reserve(count);
        if (access) request.permissions.reserve(count);
        for (size_t i = 0; i < count; ++i) {
            if (!ids[i]) throw std::runtime_error("null lane ID");
            if (limits) request.limits.emplace_back(ids[i], speeds[i]);
            if (access) {
                if (!classes[i]) throw std::runtime_error("null lane permission field");
                request.permissions.emplace_back(ids[i], classes[i]);
            }
        }
        publishLocal(e, request, result);
    });
}

extern "C" const char* psim2_lane_limits(long long base, int preview, size_t count,
                                         const char* const* ids, const double* speeds, const char** result) noexcept {
    return laneAttributes(preview ? "dryLimits" : "limits", base, count, ids, speeds, nullptr, result);
}

extern "C" const char* psim2_lane_permissions(long long base, int preview, size_t count,
                                              const char* const* ids, const char* const* classes,
                                              const char** result) noexcept {
    return laneAttributes(preview ? "dryAccess" : "access", base, count, ids, nullptr, classes, result);
}

extern "C" const char* psim2_lane_rules(long long base, int preview, size_t count, const char* const* ids,
                                       const double* speeds, const char* const* classes, const char** result) noexcept {
    return laneAttributes(preview ? "dryRules" : "rules", base, count, ids, speeds, classes, result);
}

extern "C" const char* psim2_lane_offsets(long long base, int preview, size_t count,
                                         const char* const* ids, const double* xy, double limit,
                                         const char** result) noexcept {
    return guarded([&] {
        auto& e = episode();
        if (!result || !ids || !xy || !(limit > 0 && limit <= 100) ||
                (preview != 0 && preview != 1) || e.failed)
            throw std::runtime_error("invalid lane offsets");
        ps::NetworkRequest request;
        request.at = e.sim.now;
        request.base = base;
        request.mode = preview ? "dryOffsets" : "offsets";
        request.maxDisplacement = limit;
        request.offsets.reserve(count);
        for (size_t i = 0; i < count; ++i) {
            if (!ids[i]) throw std::runtime_error("null lane ID");
            request.offsets.emplace_back(ids[i], ps::Pos{xy[2 * i], xy[2 * i + 1]});
        }
        publishLocal(e, request, result);
    });
}

extern "C" const char* psim2_lane_shapes(long long base, int preview, size_t count, const char* const* ids,
                                        const size_t* sizes, size_t points, const double* xy, double limit,
                                        const char** result) noexcept {
    return guarded([&] {
        auto& e = episode();
        if (!result || !ids || !sizes || (points && !xy) || points > SIZE_MAX / 2 ||
                !(limit > 0 && limit <= 100) || (preview != 0 && preview != 1) || e.failed)
            throw std::runtime_error("invalid lane shapes");
        ps::NetworkRequest request;
        request.at = e.sim.now;
        request.base = base;
        request.mode = preview ? "dryReshape" : "reshape";
        request.maxDisplacement = limit;
        request.shapes.reserve(count);
        size_t start = 0;
        for (size_t i = 0; i < count; ++i) {
            const size_t n = sizes[i];
            if (!ids[i] || n == 1 || n > points - start) throw std::runtime_error("invalid lane shape size or ID");
            ps::Shape shape;
            shape.reserve(n);
            for (size_t j = start; j < start + n; ++j) shape.push_back({xy[2 * j], xy[2 * j + 1]});
            request.shapes.emplace_back(ids[i], std::move(shape));
            start += n;
        }
        if (start != points) throw std::runtime_error("extra lane shape points");
        publishLocal(e, request, result);
    });
}

extern "C" const char* psim2_restore_lane_overrides(long long base, int preview, size_t count,
                                                     const char* const* ids, const char** result) noexcept {
    return guarded([&] {
        auto& e = episode();
        if (!result || !ids || e.failed) throw std::runtime_error("invalid lane restoration");
        ps::NetworkRequest request;
        request.at = e.sim.now;
        request.base = base;
        request.mode = preview ? "dryRestore" : "restore";
        request.restoreLanes.reserve(count);
        for (size_t i = 0; i < count; ++i) {
            if (!ids[i]) throw std::runtime_error("null lane ID to restore");
            request.restoreLanes.emplace_back(ids[i]);
        }
        publishLocal(e, request, result);
    });
}

extern "C" const char* psim2_finish() noexcept {
    return guarded([] {
        if (!current) return;
        episode();
        // Drop the instance even when closing a requested output fails.
        auto done = std::move(current);
        preload.reset();
        done->session.reset();
        if (!done->failed) done->sim.finishRun();
    });
}
