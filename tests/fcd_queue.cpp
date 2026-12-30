// Turn over the ring multiple times and close a reader while the producer
// has more bytes than the ring can hold. No timing assumptions or sleeps.
#include "../psim2/fcd_queue.hpp"
#include <cassert>
#include <csignal>
#include <unistd.h>

int main() {
    FILE* target = std::tmpfile();
    assert(target);
    const size_t count = 1153;
    std::string block(ps::fcdBatchBytes + 7, 'a');
    {
        ps::FcdQueue writer(target);
        for (size_t i = 0; i < count; ++i) {
            std::fill(block.begin(), block.end(), char(i % 127));
            writer.append(block);
        }
        assert(writer.finish());
        assert(writer.finish());
    }
    std::rewind(target);
    for (size_t i = 0; i < count; ++i) {
        assert(std::fread(block.data(), 1, block.size(), target) == block.size());
        for (char c : block) assert(c == char(i % 127));
    }
    assert(std::fgetc(target) == EOF && !std::ferror(target));
    assert(std::fclose(target) == 0);

    int ends[2];
    assert(pipe(ends) == 0);
    assert(std::signal(SIGPIPE, SIG_IGN) != SIG_ERR);
    FILE* sink = fdopen(ends[1], "wb");
    assert(sink);
    {
        ps::FcdQueue writer(sink);
        writer.append("first");
        char start[5];
        assert(read(ends[0], start, sizeof start) == 5);
        assert(std::string(start, sizeof start) == "first");
        assert(close(ends[0]) == 0);
        bool failed = false;
        try {
            for (size_t i = 0; i < count; ++i) writer.append(block);
        } catch (const std::runtime_error& e) {
            failed = std::string(e.what()) == "cannot write buffered FCD";
        }
        assert(failed && !writer.finish());
    }
    assert(std::ferror(sink));
    std::fclose(sink);
}
