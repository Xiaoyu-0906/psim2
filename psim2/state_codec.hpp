// Typed records for trusted local checkpoints. Never persist object bytes,
// pointers, allocation capacities or C++ library representations.
#pragma once
#include "model.hpp"
#include <type_traits>

namespace ps::state {
// Lengths travel through int and uint32_t (zlib, the image header). The whole of Berlin takes 564 MiB.
constexpr size_t maxImage = 2047u << 20;

inline void require(bool condition, const std::string& why) {
    if (!condition) throw std::runtime_error("state: " + why);
}

class Codec {
public:
    explicit Codec(std::string& output) : data(output), reading(false) {}
    explicit Codec(const std::string& input) : data(sink), reading(true), src(input.data()), left(input.size()) {}
    template<class... T> void operator()(T&... x) { (one(x), ...); }
    void finish() const { require(!left, "unexpected trailing data"); }
    bool loading() const { return reading; }

private:
    std::string sink;
    std::string& data;
    bool reading;
    const char* src = nullptr;
    size_t left = 0, budget = maxImage * 3;
    void bytes(char* p, size_t n) {
        if (reading) {
            if (n > left) throw std::runtime_error("state: truncated record");
            std::memcpy(p, src, n);
            src += n;
            left -= n;
        } else {
            if (n > maxImage - data.size()) throw std::runtime_error("state: checkpoint exceeds 2047 MiB");
            data.append(p, n);
        }
    }
    template<class T> void one(T& x) {
        if constexpr (std::is_same_v<T,bool>) {
            uint8_t b = reading ? 0 : (x ? 1 : 0);
            one(b);
            if (b > 1) throw std::runtime_error("state: invalid flag");
            if (reading) x = b != 0;
        } else if constexpr (std::is_arithmetic_v<T> || std::is_enum_v<T>) {
            // Scalar widths and byte order are checked in the envelope.
            bytes(reinterpret_cast<char*>(&x), sizeof(T));
        } else {
            fields(*this, x);
        }
    }
    template<class T> void one(std::atomic<T>& x) {
        T value = reading ? T{} : x.load();
        one(value);
        if (reading) x.store(value);
    }
    template<class T, class U> void one(std::pair<T,U>& x) { (*this)(x.first, x.second); }
    template<class T, size_t N> void one(T (&v)[N]) { for (auto& x : v) one(x); }
    template<class T, size_t N> void one(std::array<T,N>& v) { for (auto& x : v) one(x); }
    template<class C> size_t count(const C& xs) {
        if (xs.size() > maxImage) throw std::runtime_error("state: too many records");
        uint32_t n = static_cast<uint32_t>(xs.size());
        one(n);
        if (reading) {
            if (n > left || n > budget / sizeof(typename C::value_type))
                throw std::runtime_error("state: invalid collection length");
            budget -= n * sizeof(typename C::value_type);
        }
        return n;
    }
    void one(std::string& s) {
        const size_t n = count(s);
        if (reading) s.resize(n);
        if (n) bytes(s.data(), n);
    }
    template<class T> void one(std::vector<T>& v) {
        const size_t n = count(v);
        if (reading) v.resize(n);
        if constexpr (std::is_same_v<T,bool>) {
            for (size_t i = 0; i < n; ++i) {
                bool b = v[i];
                one(b);
                if (reading) v[i] = b;
            }
        } else if constexpr (std::is_arithmetic_v<T>) {
            if (n) bytes(reinterpret_cast<char*>(v.data()), n * sizeof(T));
        } else {
            for (auto& x : v) one(x);
        }
    }
    template<class T> void one(std::deque<T>& v) {
        const size_t n = count(v);
        if (reading) v.resize(n);
        for (auto& x : v) one(x);
    }
    template<class T, class Compare> void one(std::set<T,Compare>& v) {
        const size_t n = count(v);
        if (reading) {
            v.clear();
            for (size_t i = 0; i < n; ++i) {
                T value{};
                one(value);
                v.insert(std::move(value));
            }
        } else {
            for (auto value : v) one(value);
        }
    }
    template<class C> void mapping(C& v) {
        const size_t n = count(v);
        if (reading) {
            v.clear();
            for (size_t i = 0; i < n; ++i) {
                typename C::key_type k{};
                typename C::mapped_type val{};
                (*this)(k, val);
                v.emplace_hint(v.end(), std::move(k), std::move(val));
            }
            require(v.size() == n, "duplicate key");
        } else {
            for (auto& entry : v) {
                auto key = entry.first;
                (*this)(key, entry.second);
            }
        }
    }
    template<class K, class V> void one(std::map<K,V>& v) { mapping(v); }
    template<class K, class V> void one(std::multimap<K,V>& v) { mapping(v); }
    template<class K, class V> void one(std::unordered_map<K,V>& v) {
        if (reading) return mapping(v);
        count(v);
        std::vector<K> keys;
        keys.reserve(v.size());
        for (auto& kv : v) keys.push_back(kv.first);
        std::sort(keys.begin(), keys.end());
        for (auto& k : keys) (*this)(k, v.at(k));
    }
    template<class T> void one(std::unique_ptr<T>& p) {
        bool present = bool(p);
        one(present);
        if (reading) p = present ? std::make_unique<T>() : nullptr;
        if (p) one(*p);
    }
    template<class T> void one(std::shared_ptr<T>& p) {
        bool present = bool(p);
        one(present);
        if (!present) { if (reading) p.reset(); return; }
        if (reading) {
            auto value = std::make_shared<std::remove_const_t<T>>();
            one(*value);
            p = std::move(value);
        } else if constexpr (std::is_const_v<T>) {
            auto value = *p;
            one(value);
        } else one(*p);
    }
};
#include "state_fields.inc"
}  // namespace ps::state
