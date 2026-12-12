// Exercise a failed region from any of the participating threads and reuse the pool.
#include "../psim2/threadpool.hpp"
#include <cassert>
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
}
