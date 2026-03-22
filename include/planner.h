#pragma once

#include "types.h"
#include "visibility_graph.h"

#include <vector>

namespace planner {

/// Result of A* search: ordered list of node indices from start to goal,
/// plus the total path cost.
struct AStarResult {
    bool found = false;
    std::vector<int> path;      // node indices in the visibility graph
    double cost = 0.0;          // total path length in metres
};

/// Run A* search on the visibility graph from start_idx to goal_idx.
/// Heuristic: Euclidean distance to goal (admissible + consistent).
AStarResult astar(const VisibilityGraph& vg);

/// Full planning pipeline: parse, project, inflate, build graph, search,
/// and return the result in geographic coordinates.
/// When \p visualize is true, intermediate polygon data and the metric path
/// are stored in PlannerOutput::viz for SVG rendering.
PlannerOutput planPath(const PlannerInput& input, bool visualize = false);

}  // namespace planner
