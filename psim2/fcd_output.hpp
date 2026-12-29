// Frame writers share the same precision and write-error checks.
#pragma once
#include <charconv>
#include <cstdio>
#include <stdexcept>
#include <string>

namespace ps {
constexpr size_t fcdBatchBytes = 64 * 1024;

inline void flushFcd(FILE* file, std::string& bytes, const char* name) {
    if (bytes.empty()) return;
    if (std::fwrite(bytes.data(), 1, bytes.size(), file) != bytes.size())
        throw std::runtime_error(std::string("cannot write ") + name);
    bytes.clear();
}

// As with %.*f, a negative precision selects the default of six digits.
inline void appendFixed(std::string& out, double value, int precision) {
    char field[64];
    auto result = std::to_chars(field, field + sizeof(field), value, std::chars_format::fixed,
                                precision < 0 ? 6 : precision);
    if (result.ec == std::errc{}) {
        out.append(field, result.ptr);
        return;
    }
    // Preserve unusually long native precision settings without truncation.
    const int size = std::snprintf(nullptr, 0, "%.*f", precision, value);
    if (size < 0) throw std::runtime_error("cannot format FCD number");
    const size_t pos = out.size();
    out.resize(pos + size);
    std::snprintf(out.data() + pos, size_t(size) + 1, "%.*f", precision, value);
}
}  // namespace ps
