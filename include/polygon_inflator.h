#pragma once

#include "types.h"
#include <vector>

namespace planner {

/// Inflate (offset outward) a polygon by the given distance.
/// The polygon must be in CCW order.
///
/// Algorithm:
///   1. For each edge, compute the parallel edge offset outward by `distance`.
///   2. At convex vertices, insert arc points connecting the two adjacent
///      offset edges (approximating the Minkowski sum with a disk).
///   3. At reflex vertices, intersect the two adjacent offset edges.
///
/// \param polygon   CCW-ordered vertices (no duplicate closing vertex).
/// \param distance  Outward offset in the same units as the polygon coords.
/// \param arc_segments  Number of segments to approximate a 90-degree arc
///                      at convex corners.  Higher = smoother.  Default 8.
/// \return  The inflated polygon (CCW order, no duplicate closing vertex).
std::vector<Point2D> inflatePolygon(const std::vector<Point2D>& polygon,
                                    double distance,
                                    int arc_segments = 8);

/// Inflate all metric polygons by their individual buffer_m values.
/// Ensures CCW winding before inflation.
///
/// When \p pre_simplify_out is non-null, the inflated-but-not-yet-simplified
/// polygons are stored into it (for visualization purposes).
std::vector<std::vector<Point2D>> inflateAllPolygons(
    std::vector<MetricPolygon>& metric_obstacles,
    int arc_segments = 8,
    std::vector<std::vector<Point2D>>* pre_simplify_out = nullptr);

}  // namespace planner
