// Exercise a failed region from any of the participating threads and reuse the pool.
#include "../psim2/threadpool.hpp"
#include <array>
#include <cassert>
#include <limits>
#include <stdexcept>
#include <string>

int main() {
    ps::ThreadPool pool(4);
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
    }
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
