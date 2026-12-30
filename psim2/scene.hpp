// Checked primitive fields in the line-oriented scene format.
#pragma once

#include "common.hpp"
#include <cerrno>
#include <charconv>
#include <cmath>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace ps {

inline bool sceneSpace(char c) { return c == ' ' || (c >= '\t' && c <= '\r'); }

// The sizing pass and the record reader must count the same vehicle
// rows. In particular, their indices also address the demand draw arrays.
inline std::string_view sceneTag(std::string_view line) {
    size_t start = 0;
    while (start < line.size() && sceneSpace(line[start])) ++start;
    size_t end = start;
    while (end < line.size() && !sceneSpace(line[end])) ++end;
    return line.substr(start, end - start);
}

// Scene records use whitespace-delimited tokens. Escaped characters are
// decoded by the record parser, after splitting. Keep allocations for fields
// at the same position on successive rows (notably LANE geometry).
inline void splitSceneRecord(const std::string& line, std::vector<std::string>& out) {
    size_t n = 0;
    for (size_t i = 0; i < line.size();) {
        while (i < line.size() && sceneSpace(line[i])) ++i;
        const size_t first = i;
        while (i < line.size() && !sceneSpace(line[i])) ++i;
        if (i == first) break;
        if (n < out.size()) out[n].assign(line, first, i - first);
        else out.emplace_back(line, first, i - first);
        ++n;
    }
    out.resize(n);
}

inline double sceneNumber(const std::string& s, const char* field = "number") {
    char* end = nullptr;
    errno = 0;
    const double value = std::strtod(s.c_str(), &end);
    if (end == s.c_str() || *end || errno == ERANGE || !std::isfinite(value)) {
        throw std::runtime_error(std::string("invalid ") + field + " '" + s + "'");
    }
    return value;
}

// SUMO times accept seconds or [days:]hours:minutes:seconds. Round once in milliseconds.
inline Time optionTime(std::string value, const char* field) {
    double factor = 1, result = 0;
    const bool negative = !value.empty() && value.front() == '-';
    if (negative) value.erase(0, 1);
    for (int i = 0; ; ++i) {
        const size_t colon = value.rfind(':');
        double v = sceneNumber(value.substr(colon == std::string::npos ? 0 : colon + 1), field);
        if (i > 3 || v < 0) throw std::runtime_error(std::string("invalid ") + field);
        result += v * factor;
        if (colon == std::string::npos) break;
        factor *= i == 2 ? 24 : 60;
        value.resize(colon);
    }
    if (!(result <= 9e12)) throw std::runtime_error(std::string(field) + " out of range");
    return TIME2STEPS(negative ? -result : result);
}

template<class T = int>
T sceneInteger(const std::string& s, const char* field = "integer") {
    T value{};
    const char* end = s.data() + s.size();
    const auto result = std::from_chars(s.data() + (!s.empty() && s[0] == '+'), end, value);
    if (result.ec != std::errc{} || result.ptr != end) {
        throw std::runtime_error(std::string("invalid ") + field + " '" + s + "'");
    }
    return value;
}

// Scene writers percent-encode '%' and whitespace in tokens that SUMO allows to
// contain spaces, such as traffic light IDs and parameters.
inline std::string sceneToken(const std::string& token) {
    if (token == "%00") return {};
    if (token.find('%') == std::string::npos) return token;
    std::string out;
    out.reserve(token.size());
    for (size_t i = 0; i < token.size(); ++i) {
        if (token[i] != '%') {
            out.push_back(token[i]);
            continue;
        }
        auto hex = [&](char c) -> int {
            if (c >= '0' && c <= '9') return c - '0';
            if (c >= 'A' && c <= 'F') return c - 'A' + 10;
            if (c >= 'a' && c <= 'f') return c - 'a' + 10;
            return -1;
        };
        const int hi = i + 2 < token.size() ? hex(token[i + 1]) : -1;
        const int lo = hi >= 0 ? hex(token[i + 2]) : -1;
        const int code = hi * 16 + lo;
        if (lo < 0 || (code != 9 && code != 10 && code != 13 && code != 32 && code != 37 && code != 45))
            throw std::runtime_error("invalid percent escape in '" + token + "'");
        out.push_back(static_cast<char>(code));
        i += 2;
    }
    return out;
}

template<class Map>
const typename Map::mapped_type& sceneId(const Map& map, const std::string& id, const char* field) {
    const auto it = map.find(id);
    if (it == map.end()) {
        throw std::runtime_error(std::string("unknown ") + field + " ID '" + id + "'");
    }
    return it->second;
}

}  // namespace ps
