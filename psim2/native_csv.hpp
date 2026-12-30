// Native CSV records retained across steps and in checkpoints.
#pragma once
#include "common.hpp"
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>

namespace ps {
// Keep the legacy whole-second spelling without collapsing adjacent ticks.
inline int reportTimePrecision(Time ms) {
    return ms % 10 != 0 ? 3 : (ms % 1000 != 0 ? 2 : 0);
}

inline bool validReportPeriod(double seconds) {
    // Match the time range in optionTime. Nonpositive periods leave the file disabled.
    return std::isfinite(seconds) && (seconds <= 0 ||
        (seconds > 0 && seconds <= 9e12 && TIME2STEPS(seconds) > 0));
}

// Keep short records on the stack. Long identifiers can exceed a fixed
// buffer and would otherwise lose the rest of the row, including its newline.
template<class... Args>
std::string csvRow(const char* format, Args... args) {
    char local[512];
    const int n = std::snprintf(local, sizeof local, format, args...);
    if (n < 0) throw std::runtime_error("cannot format CSV record");
    if (size_t(n) < sizeof local) return std::string(local, size_t(n));
    std::string row(size_t(n), '\0');
    if (std::snprintf(row.data(), row.size() + 1, format, args...) != n)
        throw std::runtime_error("cannot finish CSV record");
    return row;
}
}  // namespace ps
