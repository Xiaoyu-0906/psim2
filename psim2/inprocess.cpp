// Optional, process-local transport for the TraCI command processor.
// The caller copies the borrowed response before issuing the next command.
#include "../experimental/inprocess/psim2.h"
#include "options.hpp"
#include "net_update.hpp"
#include "traci.hpp"
#include <array>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>
#include <string_view>
#include <unistd.h>

namespace {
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
    void offer(ps::updates::Preview& plan) noexcept {
        if (!plan || !mutex.try_lock()) return;
        std::lock_guard<std::mutex> lock(mutex, std::adopt_lock);
        if (busy) return;
        busy = true;
        pending.swap(plan);
        changed.notify_one();
    }

private:
    void run() {
        std::unique_lock<std::mutex> lock(mutex);
        while (true) {
            changed.wait(lock, [&] { return closing || pending; });
            if (!pending) return;
            auto old = std::move(pending);
            lock.unlock();
            old.reset();
            lock.lock();
            busy = false;
        }
    }
    std::mutex mutex;
    std::condition_variable changed;
    ps::updates::Preview pending;
    bool busy = false;
    bool closing = false;
    std::thread worker;
};

struct Episode {
    explicit Episode(const ps::Options& options) : sim(options) {}
    ps::Sim sim;
    std::unique_ptr<ps::TraciSession> session;
    ps::wire::Writer reply;
    // reply can hold one complete frame. All TraCI commands invalidate
    // it, including same-clock vehicle edits and checkpoint rewinds.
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
    using Draft = std::unique_ptr<ps::updates::NetworkDraft>;
    std::mutex mutex;
    uint64_t generation = 0;
    Draft pending, ready;

    void reset(uint64_t ticket = 0) {
        Draft stale, built;
        std::lock_guard<std::mutex> lock(mutex);
        if (ticket && generation != ticket) return;
        ++generation;
        stale.swap(pending);
        built.swap(ready);
    }
} preload;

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
        next->session = std::make_unique<ps::TraciSession>(next->sim);
        current = std::move(next);
    });
}

extern "C" const char* psim2_exchange(const uint8_t* data, size_t length, const uint8_t** result, size_t* size) noexcept {
    return guarded([&] {
        auto& e = episode();
        if (!data || !result || !size || e.failed) throw std::runtime_error("invalid or failed psim2 exchange");
        e.failed = true;
        // A command can change vehicle state, load a checkpoint at the
        // very same time and revision, or step. Invalidate before dispatch.
        e.clearPreview();
        e.lastFrame.reset();
        e.framePoints.clear();
        e.reply = e.session->dispatch(ps::wire::Reader(data, length));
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
        preload.reset();
        std::lock_guard<std::mutex> lock(preload.mutex);
        *ticket = preload.generation;
        preload.pending = std::move(request);
    });
}

extern "C" const char* psim2_build_network(uint64_t ticket, const char* path) noexcept {
    return boundary([&] {
        if (!ticket || !path) throw std::runtime_error("invalid network preload arguments");
        Preload::Draft job;
        {
            std::lock_guard<std::mutex> lock(preload.mutex);
            if (ticket != preload.generation) return;  // superseded or closed
            if (!preload.pending) throw std::runtime_error("network preload already started");
            job.swap(preload.pending);
        }
        job->read(path);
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

// The same ownership and lifetime rules as psim2_exchange apply.
extern "C" const char* psim2_publish_network_policy(const char* path, const char* mapping, long long base,
                                                    int preview, int migrate, double limit, int detailed,
                                                    int construction, const char** result) noexcept {
    return guarded([&] {
        auto& e = episode();
        if (!path || !mapping || !result || e.failed) throw std::runtime_error("invalid network publication");
        if (!(limit > 0 && limit <= 100)) throw std::runtime_error("invalid maximum displacement");
        ps::NetworkRequest request;
        request.at = e.sim.now;
        request.base = base;
        if (construction != 0 && construction != 1) throw std::runtime_error("invalid construction mode");
        request.mode = construction ? (preview ? "dryBuild" : "build") : (preview ? "dryRun" : "publish");
        request.path = path;
        request.mapping = mapping;
        request.migrateOccupied = migrate != 0 || construction != 0;
        request.maxDisplacement = limit;
        Preload::Draft draft;
        if (base == e.sim.net.version) {
            std::lock_guard<std::mutex> lock(preload.mutex);
            draft.swap(preload.ready);
        }
        ps::updates::Preview retired;
        const auto version = e.sim.net.version;
        e.receipt = ps::updates::publish(e.sim, request, e.preview, detailed != 0, draft.get(), &retired);
        if (version != e.sim.net.version) e.framePoints.clear();
        if (e.cleanup) e.cleanup->offer(retired);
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
    auto& out = e.reply;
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
        // A frame never advances the clock or sends a TraCI command.
        // The first observation can allocate continuity counters not in
        // the staged graph. Later full and clipped reads are read-only.
        if (!s.frameEpoch || s.frameSegments.size() != s.veh.size()) e.clearPreview();
        if (!s.frameEpoch) s.frameEpoch = ++lastFrameEpoch;
        s.frameSegments.resize(s.veh.size());
        auto& out = e.reply;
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
        e.receipt = ps::updates::publish(e.sim, request, e.preview);
        *result = e.receipt.c_str();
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
        e.clearPreview();
        e.receipt = ps::updates::publish(e.sim, request, e.preview);
        *result = e.receipt.c_str();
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
        e.clearPreview();
        e.receipt = ps::updates::publish(e.sim, request, e.preview);
        *result = e.receipt.c_str();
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
        e.receipt = ps::updates::publish(e.sim, request, e.preview);
        *result = e.receipt.c_str();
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
