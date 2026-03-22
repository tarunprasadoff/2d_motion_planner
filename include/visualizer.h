#pragma once

#include "types.h"
#include <string>
#include <vector>

namespace planner {

/// Render an SVG file showing the planning artifacts:
///   - Original NFZ polygons (blue)
///   - Inflated polygons before simplification (orange)
///   - Inflated polygons after simplification (red)
///   - Start and goal markers with heading arrows
///   - Planned path polyline
///
/// All coordinates are in the local metric frame.
///
/// When @p viewport is non-null the SVG viewBox (and all scaling) is derived
/// from that AABB instead of the global bounding box of every polygon.  This
/// lets the caller produce a "corridor" SVG zoomed into the search region and
/// a separate "full" SVG showing the complete obstacle field.
void renderSVG(const std::string& filename,
               const std::vector<std::vector<Point2D>>& original_polygons,
               const std::vector<std::vector<Point2D>>& inflated_pre_simplify,
               const std::vector<std::vector<Point2D>>& inflated_post_simplify,
               const Point2D& start, const Point2D& goal,
               const std::vector<Point2D>& path_points,
               const AABB* viewport = nullptr);

}  // namespace planner
