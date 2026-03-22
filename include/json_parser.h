#pragma once

#include "types.h"
#include <string>

namespace planner {

/// Parse a test-case JSON file and return a PlannerInput.
/// Throws std::runtime_error on malformed input.
PlannerInput parseInputFile(const std::string& filepath);

}  // namespace planner
