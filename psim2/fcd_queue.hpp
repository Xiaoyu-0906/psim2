// One producer and one I/O thread. Only copied CSV bytes cross the boundary.
#pragma once
#include <algorithm>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string_view>
#include <thread>
#include "fcd_output.hpp"

namespace ps {

class FcdQueue {
public:
    // 512 ordinary 64 KiB batches. A slow reader applies backpressure once
    // the buffer fills. Even one unusually long row can be split safely.
    static constexpr size_t capacity = 512 * fcdBatchBytes;

    explicit FcdQueue(FILE* output)
        : file(output), data(new char[capacity]), worker([this] { writeBlocks(); }) {}
    ~FcdQueue() { finish(); }

    void append(std::string_view bytes) {
        while (!bytes.empty()) {
            std::unique_lock<std::mutex> lock(mutex);
            writable.wait(lock, [&] { return used < capacity || failed || closing; });
            if (failed || closing) throw std::runtime_error("cannot write buffered FCD");
            const size_t tail = (head + used) % capacity;
            const size_t size = std::min({bytes.size(), capacity - used, capacity - tail});
            std::memcpy(data.get() + tail, bytes.data(), size);
            bytes.remove_prefix(size);
            used += size;
            lock.unlock();
            readable.notify_one();
        }
    }

    // Called only by the producer. Join before reading the stream error
    // flags or closing the FILE. Also release the worker during unwinding.
    bool finish() {
        if (worker.joinable()) {
            {
                std::lock_guard<std::mutex> lock(mutex);
                closing = true;
            }
            readable.notify_one();
            worker.join();
        }
        return !failed;
    }

private:
    FILE* const file;  // borrowed, owned by Sim
    const std::unique_ptr<char[]> data;
    size_t head = 0, used = 0;
    bool failed = false, closing = false;
    std::mutex mutex;
    std::condition_variable writable, readable;
    std::thread worker;

    void writeBlocks() {
        std::unique_lock<std::mutex> lock(mutex);
        for (;;) {
            readable.wait(lock, [&] { return used || closing; });
            if (!used) return;
            // The in-flight range remains part of 'used' until the write
            // finishes. The producer may fill only the complementary range.
            const size_t size = std::min({used, capacity - head, fcdBatchBytes});
            const auto* bytes = data.get() + head;
            lock.unlock();
            const bool ok = std::fwrite(bytes, 1, size, file) == size && std::fflush(file) == 0;
            lock.lock();
            if (!ok) {
                failed = true;
                writable.notify_one();
                return;
            }
            head = (head + size) % capacity;
            used -= size;
            writable.notify_one();
        }
    }
};

}  // namespace ps
