// TraCI command framing and typed fields. Integers and IEEE-754 doubles use network byte order.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>
#include "traci_constants.hpp"

namespace ps::wire {
using Bytes = std::vector<uint8_t>;
struct Error : std::runtime_error { using std::runtime_error::runtime_error; };

class Reader {
public:
    Reader(const uint8_t* p, size_t n) : data(p), size(n) {}
    explicit Reader(const Bytes& bytes) : Reader(bytes.data(), bytes.size()) {}
    size_t left() const { return size - cursor; }
    Reader take(size_t n) {
        if (n > left()) throw Error("Incomplete TraCI field");
        Reader r(data + cursor, n);
        cursor += n;
        return r;
    }
    int byte() { return *take(1).data; }
    int integer() {
        const auto p = take(4).data;
        return static_cast<int32_t>((uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | p[3]);
    }
    double real() {
        const auto p = take(8).data;
        uint64_t bits = 0;
        for (size_t i = 0; i < 8; ++i) bits = (bits << 8) | p[i];
        double d;
        std::memcpy(&d, &bits, 8);
        if (!std::isfinite(d)) throw Error("Non-finite TraCI value");
        return d;
    }
    int count() {
        const int n = integer();
        if (n < 0 || static_cast<size_t>(n) > left()) throw Error("Invalid TraCI item count");
        return n;
    }
    std::string string() {
        const auto r = take(count());
        return std::string(reinterpret_cast<const char*>(r.data), r.size);
    }
    void type(int expected) { if (byte() != expected) throw Error("Unexpected TraCI field type"); }
    int typedInt() { type(tc::TYPE_INTEGER); return integer(); }
    double typedDouble() { type(tc::TYPE_DOUBLE); return real(); }
    std::string typedString() { type(tc::TYPE_STRING); return string(); }
    int compound() { type(tc::TYPE_COMPOUND); return count(); }
    void compound(int n) { if (compound() != n) throw Error("Unexpected TraCI compound size"); }
    Reader command() {
        int n = byte(), header = 1;
        if (n == 0) { n = integer(); header = 5; }
        if (n <= header) throw Error("Invalid TraCI command length");
        return take(static_cast<size_t>(n - header));
    }
    void end() const { if (left()) throw Error("Unexpected trailing TraCI fields"); }
private:
    const uint8_t* data;
    size_t size, cursor = 0;
};

struct Writer {
    Bytes data;
    void byte(int v) { data.push_back(static_cast<uint8_t>(v)); }
    void integer(int v) {
        for (int n = 24; n >= 0; n -= 8) byte(static_cast<uint32_t>(v) >> n);
    }
    void unsigned64(uint64_t bits) {
        for (int n = 56; n >= 0; n -= 8) byte((bits >> n) & 255);
    }
    void real(double v) {
        uint64_t bits;
        std::memcpy(&bits, &v, 8);
        unsigned64(bits);
    }
    void string(const std::string& s) {
        integer(static_cast<int>(s.size()));
        data.insert(data.end(), s.begin(), s.end());
    }
    void typedInt(int v) { byte(tc::TYPE_INTEGER); integer(v); }
    void typedDouble(double v) { byte(tc::TYPE_DOUBLE); real(v); }
    void typedString(const std::string& s) { byte(tc::TYPE_STRING); string(s); }
    void strings(const std::vector<std::string>& values) {
        byte(tc::TYPE_STRINGLIST); integer(static_cast<int>(values.size()));
        for (const auto& s : values) string(s);
    }
    void compound(int n) { byte(tc::TYPE_COMPOUND); integer(n); }
    void append(const Writer& w) { data.insert(data.end(), w.data.begin(), w.data.end()); }
    void command(int id, const Writer& payload) {
        const int n = static_cast<int>(payload.data.size()) + 2;
        if (n <= 255) byte(n);
        else { byte(0); integer(n + 4); }
        byte(id);
        append(payload);
    }
};
}  // namespace ps::wire
