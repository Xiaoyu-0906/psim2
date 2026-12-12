// Shared command-line and embedded engine options. Arguments exclude the program and scene.
#pragma once
#include "model.hpp"

namespace ps {
void parseOptions(Options& options, int count, const char* const* values);
}
