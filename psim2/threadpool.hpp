// Persistent worker pool with a blocking parallel_for over [0, n).
// Work items are claimed dynamically in chunks so heterogeneous cores
// (performance + efficiency) stay busy. Callers must only write data owned
// by the item index; results are therefore independent of the thread count.
//
// Synchronization: a parallel region publishes its job under a new region number; chunks are claimed from a
// counter that carries the region number (a worker that wakes up late cannot claim items of a later region),
// and the region ends when all items are done. The calling thread does not wait for workers that did not take
// part (on a busy machine a descheduled idle worker would otherwise stall every region). Waiting threads spin
// for a short while before they block on a condition variable, so the many short regions of a step
// (lane-changing stages) do not pay a kernel wake-up each.
#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <exception>
#include <functional>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>

#if defined(__APPLE__)
#include <pthread.h>
#include <sys/qos.h>
#endif

namespace ps {

class ThreadPool {
public:
    explicit ThreadPool(int nThreads, bool configureCaller = true) : myN(nThreads < 1 ? 1 : nThreads) {
        try {
            for (int i = 1; i < myN; ++i) {
                myWorkers.emplace_back([this] { workerLoop(); });
            }
        } catch (...) {
            stopWorkers();
            throw;
        }
        // An embedding application owns the caller's scheduling policy.
        if (configureCaller) setQoS();
    }

    ~ThreadPool() { stopWorkers(); }

    int size() const { return myN; }
    bool parallelEnabled() const { return myN > 1 && !mySerial; }
    // Only the submitting thread reads this flag, between completed regions.
    void setSerial(bool enabled) { mySerial = enabled; }

    // Elapsed seconds, not CPU time. A serial call occupies only the
    // caller. The remaining capacity also includes synchronization,
    // load imbalance and any configured workers left idle deliberately.
    enum Tag { T_PLAN, T_APPROACH, T_EXEC, T_INTEGRATE, T_PARTIALS, T_LC_SNAP, T_LC, T_LC_PUBLISH, T_PED, T_COLLISION, T_OTHER, T_DEPART, T_ROUTE, T_NUM };
    // The regular step may be small even when a large batch arrives
    // in an empty city. Only the owner may enter a scope, between jobs.
    class Batch {
        ThreadPool& pool;
        bool serial;
        Tag previous;
    public:
        Batch(ThreadPool& p, size_t count, int threshold, Tag tag)
                : pool(p), serial(p.mySerial), previous(p.myTag) {
            if (count >= size_t(threshold)) p.mySerial = false;
            p.myTag = tag;
        }
        Batch(const Batch&) = delete;
        Batch& operator=(const Batch&) = delete;
        ~Batch() {
            pool.mySerial = serial;
            pool.myTag = previous;
        }
    };
    struct Stat {
        long long calls = 0, serialCalls = 0;
        double wall = 0, busy = 0, serialWall = 0;
    };
    void setTag(Tag t) { myTag = t; }
    const Stat& stat(int t) const { return myStats[t]; }
    static const char* tagName(int t) {
        static const char* names[] = {"plan", "approach", "exec", "integrate", "partials", "lcSnap", "lc", "lcPublish", "ped", "collision", "other", "depart", "route"};
        return names[t];
    }

    // Runs f(i) for i in [0, n). grain = items claimed per fetch.
    void parallel_for(int n, const std::function<void(int)>& f, int grain = 16) {
        if (n <= 0) {
            return;
        }
        if (grain <= 0) throw std::invalid_argument("parallel_for requires a positive grain");
        Stat& st = myStats[myTag];
        const auto t0 = std::chrono::steady_clock::now();
        if (!parallelEnabled() || n <= grain) {
            for (int i = 0; i < n; ++i) {
                f(i);
            }
            const double d = seconds(t0);
            st.serialCalls++;
            st.wall += d;
            st.busy += d;
            st.serialWall += d;
            return;
        }
        // (the previous region was closed: its counter can no longer be claimed with the new item count)
        const uint64_t region = ++myRegion;
        myJob.store(&f, std::memory_order_relaxed);
        myJobN.store(n, std::memory_order_relaxed);
        myGrain.store(grain, std::memory_order_relaxed);
        myDone.store(0, std::memory_order_relaxed);
        myBusyNs.store(0, std::memory_order_relaxed);
        myClaim.store(region << 32, std::memory_order_release);
        myGeneration.fetch_add(1);  // seq_cst: pairs with the sleeper count of the workers
        if (mySleepers.load() > 0) {
            std::lock_guard<std::mutex> lk(myMutex);
            myCv.notify_all();
        }
        runChunks();
        // wait for the items claimed by the workers: spin, yield, then block
        bool done = false;
        for (int i = 0; i < SPIN + YIELDS && !done; ++i) {
            done = myDone.load(std::memory_order_acquire) == n;
            if (!done) {
                if (i < SPIN) {
                    relax();
                } else {
                    std::this_thread::yield();
                }
            }
        }
        if (!done) {
            std::unique_lock<std::mutex> lk(myMutex);
            myMainWaiting.store(true);
            myDoneCv.wait(lk, [&] { return myDone.load() == n; });
            myMainWaiting.store(false);
        }
        myClaim.store((region << 32) | CLOSED, std::memory_order_release);
        // Every claimed chunk has published its completion. Only now may
        // the owner unwind and release the job and its captures.
        if (myFailure) {
            auto failure = myFailure;
            myFailure = nullptr;
            std::rethrow_exception(failure);
        }
        st.calls++;
        st.wall += seconds(t0);
        st.busy += 1e-9 * double(myBusyNs.load(std::memory_order_relaxed));
    }

private:
    void stopWorkers() {
        myStop.store(true);
        {
            std::lock_guard<std::mutex> lk(myMutex);
            myGeneration.fetch_add(1);
        }
        myCv.notify_all();
        for (auto& t : myWorkers) t.join();
    }

    static constexpr int SPIN = 4000;   // pause instructions (a few microseconds)
    static constexpr int YIELDS = 32;
    static constexpr uint64_t CLOSED = 0x7fffffffULL;  // claim counter of a finished region

    static double seconds(const std::chrono::steady_clock::time_point& t0) {
        return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    }

    static inline void relax() {
#if defined(__aarch64__)
        asm volatile("yield");
#elif defined(__x86_64__)
        __builtin_ia32_pause();
#endif
    }

    static void setQoS() {
#if defined(__APPLE__)
        // prefer performance cores for simulation threads
        pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);
#endif
    }

    // A successful claim keeps its region open until the participant
    // reports all its work. A late worker with no claim publishes nothing.
    void runChunks() {
        uint64_t c = myClaim.load(std::memory_order_acquire);
        const uint64_t region = c >> 32;
        const int n = myJobN.load(std::memory_order_relaxed);
        const int g = myGrain.load(std::memory_order_relaxed);
        int completed = 0;
        std::chrono::steady_clock::time_point first;
        while (true) {
            if ((c >> 32) != region) {
                break;  // a later region
            }
            const int start = (int)(c & 0xffffffffULL);
            if (start >= n) {
                break;
            }
            // Clamp before adding: the final chunk can straddle INT_MAX.
            const int end = start + std::min(g, n - start);
            if (!myClaim.compare_exchange_weak(c, c + (uint64_t)(end - start), std::memory_order_acq_rel, std::memory_order_acquire)) {
                continue;  // (c was reloaded)
            }
            // the region cannot end before these items are done: the job is still the claimed one
            if (completed == 0) first = std::chrono::steady_clock::now();
            const std::function<void(int)>& f = *myJob.load(std::memory_order_relaxed);
            try {
                for (int i = start; i < end; ++i) f(i);
            } catch (...) {
                // Keep the first error. A worker exception must reach the
                // caller, including when psim2 runs inside another process.
                std::lock_guard<std::mutex> lk(myMutex);
                if (!myFailure) myFailure = std::current_exception();
            }
            completed += end - start;
            c = myClaim.load(std::memory_order_acquire);
        }
        if (completed == 0) return;
        // Publish elapsed time before completion so it cannot be
        // lost or charged to another phase. One update per participant.
        const auto elapsed = std::chrono::steady_clock::now() - first;
        myBusyNs.fetch_add(std::chrono::duration_cast<std::chrono::nanoseconds>(elapsed).count(),
                           std::memory_order_relaxed);
        // seq_cst pairs with myMainWaiting.store(true) before myDoneCv.wait
        if (myDone.fetch_add(completed, std::memory_order_seq_cst) + completed == n && myMainWaiting.load()) {
            std::lock_guard<std::mutex> lk(myMutex);
            myDoneCv.notify_one();
        }
    }

    void workerLoop() {
        setQoS();
        uint64_t seen = 0;
        while (true) {
            // wait for the next region: spin, then block
            uint64_t g = myGeneration.load(std::memory_order_acquire);
            for (int i = 0; i < SPIN + YIELDS && g == seen; ++i) {
                if (i < SPIN) {
                    relax();
                } else {
                    std::this_thread::yield();  // an overloaded machine: let the descheduled threads run
                }
                g = myGeneration.load(std::memory_order_acquire);
            }
            if (g == seen) {
                std::unique_lock<std::mutex> lk(myMutex);
                mySleepers.fetch_add(1);
                myCv.wait(lk, [&] { return myGeneration.load() != seen; });
                mySleepers.fetch_sub(1);
                g = myGeneration.load();
            }
            seen = g;
            if (myStop.load()) {
                return;
            }
            runChunks();
        }
    }

    int myN;
    bool mySerial = false;
    std::vector<std::thread> myWorkers;
    std::mutex myMutex;
    std::exception_ptr myFailure;
    std::condition_variable myCv;
    std::condition_variable myDoneCv;
    std::atomic<const std::function<void(int)>*> myJob{nullptr};
    std::atomic<int> myJobN{0};
    std::atomic<int> myGrain{16};
    uint64_t myRegion = 0;                // (main thread only)
    std::atomic<uint64_t> myClaim{0};     // region << 32 | next item
    std::atomic<int> myDone{0};           // items done in the current region
    std::atomic<uint64_t> myGeneration{0};
    std::atomic<int> mySleepers{0};
    std::atomic<bool> myMainWaiting{false};
    std::atomic<bool> myStop{false};
    std::atomic<long long> myBusyNs{0};
    Tag myTag = T_OTHER;
    Stat myStats[T_NUM];
};

}  // namespace ps
