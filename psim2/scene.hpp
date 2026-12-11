// Checked primitive fields in the line-oriented scene format.
#pragma once

#include <cerrno>
#include <charconv>
#include <cmath>
#include <cstdlib>
#include <stdexcept>
#include <string>

namespace ps {

inline double sceneNumber(const std::string& s, const char* field = "number") {
    char* end = nullptr;
    errno = 0;
    const double value = std::strtod(s.c_str(), &end);
    if (end == s.c_str() || *end || errno == ERANGE || !std::isfinite(value)) {
        throw std::runtime_error(std::string("invalid ") + field + " '" + s + "'");
    }
    return value;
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

template<class Map>
const typename Map::mapped_type& sceneId(const Map& map, const std::string& id, const char* field) {
    const auto it = map.find(id);
    if (it == map.end()) {
        throw std::runtime_error(std::string("unknown ") + field + " ID '" + id + "'");
    }
    return it->second;
}

}  // namespace ps
