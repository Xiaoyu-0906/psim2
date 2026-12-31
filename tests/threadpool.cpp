// Exercise a failed region from any of the participating threads and reuse the pool.
#include "../psim2/threadpool.hpp"
#include <array>
#include <cassert>
#include <limits>
#include <stdexcept>
#include <string>

int main() {
    ps::ThreadPool pool(4);
    // Counts must stay with the submitting phase, including on
    // immediate reuse. Only the owner works in a serial region.
    pool.setTag(ps::ThreadPool::T_PLAN);
    pool.setSerial(true);
    std::atomic<int> serialVisits{0};
    pool.parallel_for(200, [&](int) { ++serialVisits; }, 1);
    assert(serialVisits == 200);
    const auto solo = pool.stat(ps::ThreadPool::T_PLAN);
    assert(solo.serialCalls == 1 && solo.calls == 0);
    assert(solo.wall == solo.busy && solo.wall == solo.serialWall);
    // A burst may use workers before there is a single car on the road.
    // Unwinding the batch must restore the serial mode and the host tag.
    pool.setTag(ps::ThreadPool::T_DEPART);
    bool batchError = false;
    try {
        ps::ThreadPool::Batch batch(pool, 128, 64, ps::ThreadPool::T_ROUTE);
        pool.parallel_for(128, [](int) {}, 1);
        pool.parallel_for(128, [](int i) {
            if (i == 78) throw std::runtime_error("invalid route");
        }, 1);
    } catch (const std::runtime_error& error) {
        batchError = std::string(error.what()) == "invalid route";
    }
    assert(batchError);
    assert(pool.stat(ps::ThreadPool::T_ROUTE).calls == 1);
    pool.parallel_for(128, [](int) {}, 1);
    assert(pool.stat(ps::ThreadPool::T_DEPART).serialCalls == 1);
    pool.setTag(ps::ThreadPool::T_OTHER);
    for (bool serial : {false, true, false}) {
        pool.setSerial(serial);
        bool failed = false;
        try {
            pool.parallel_for(200, [](int i) {
                if (i % 5 == 0) throw std::runtime_error("injected error");
            }, 1);
        } catch (const std::runtime_error& error) {
            failed = std::string(error.what()) == "injected error";
        }
        assert(failed);
        std::atomic<int> sum{0};
        pool.parallel_for(1000, [&](int i) { sum.fetch_add(i); }, 3);
        assert(sum == 999 * 500);
    }
    // Late arrivals, partially filled chunks and immediate reuse of the
    // captured buffer. Every visit must be visible before the next call.
    for (int step = 0; step < 1500; ++step) {
        const auto tag = step % 2 ? ps::ThreadPool::T_EXEC : ps::ThreadPool::T_LC;
        pool.setTag(tag);
        const int n = (step * 73) % 257 + 1;
        const int grain = step % 11 + 1;
        std::array<std::atomic<int>, 257> hits;
        for (auto& count : hits) count.store(0, std::memory_order_relaxed);
        std::array<int, 257> data{};
        pool.parallel_for(n, [&](int i) {
            assert(i >= 0 && i < n);
            const int old = hits[i].fetch_add(1, std::memory_order_relaxed);
            if (!old) data[i] = step + 1;
        }, grain);
        for (int i = 0; i < 257; ++i) {
            assert(hits[i].load() == (i < n));
            assert(data[i] == (i < n ? step + 1 : 0));
        }
        const auto& times = pool.stat(tag);
        assert(times.calls + times.serialCalls == step / 2 + 1);
        assert(times.busy >= times.serialWall && times.serialWall <= times.wall);
        assert(times.busy <= times.wall * pool.size() + 1e-9);
    }
    assert(pool.stat(ps::ThreadPool::T_PLAN).busy == solo.busy);
    pool.setTag(ps::ThreadPool::T_OTHER);
    // Two claims near the end of the int range. Throw on the first
    // item of each claim to run this boundary test in constant time.
    constexpr int end = std::numeric_limits<int>::max();
    std::atomic<int> calls{0};
    bool propagated = false;
    try {
        pool.parallel_for(end, [&](int i) {
            assert(i == 0 || i == end - 1);
            ++calls;
            throw std::runtime_error("stop this chunk");
        }, end - 1);
    } catch (const std::runtime_error& error) {
        propagated = std::string(error.what()) == "stop this chunk";
    }
    assert(propagated && calls == 2);
    pool.parallel_for(30, [&](int) { ++calls; }, 2);
    assert(calls == 32);
    for (int grain : {-1, 0}) {
        bool failed = false;
        try {
            pool.parallel_for(1, [](int) {}, grain);
        } catch (const std::invalid_argument&) {
            failed = true;
        }
        assert(failed);
    }
}
