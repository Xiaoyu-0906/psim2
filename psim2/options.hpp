// Shared command-line and embedded engine options. Arguments exclude the program and scene.
#pragma once
#include "model.hpp"

namespace ps {
void parseOptions(Options& options, int count, const char* const* values);
// One entry of Options::given applied to other options.
void applyOption(Options& options, const std::vector<std::string>& given);
}
