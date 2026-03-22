#pragma once

#include "types.h"
#include <vector>
#include <utility>

namespace planner {

/// Adjacency list representation of the visibility graph.
/// Each node is identified by an integer index.
/// adj[i] = list of (neighbour_index, edge_weight) pairs.
struct VisibilityGraph {
    std::vector<Point2D> nodes;                                   // all nodes
    std::vector<std::vector<std::pair<int, double>>> adjacency;   // adj list

    int start_idx = -1;
    int goal_idx  = -1;
};

/// Build the visibility graph for a set of inflated obstacle polygons.
///
/// Nodes = {start, goal} ∪ {all vertices of all inflated polygons}.
/// An edge exists between two nodes if the line segment between them does not
/// properly intersect any obstacle polygon and its midpoint is not inside any
/// obstacle polygon.
///
/// Uses AABB pre-filtering to prune impossible edges quickly.
///
/// \param start      Start point in metric coords.
/// \param goal       Goal point in metric coords.
/// \param obstacles  Inflated obstacle polygons (each as a vector of vertices).
/// \return           The constructed visibility graph.
VisibilityGraph buildVisibilityGraph(
    const Point2D& start,
    const Point2D& goal,
    const std::vector<std::vector<Point2D>>& obstacles);

}  // namespace planner
