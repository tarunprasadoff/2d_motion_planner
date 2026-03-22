#pragma once

#include "types.h"
#include <vector>

namespace planner {

// ---------------------------------------------------------------------------
// Segment intersection
// ---------------------------------------------------------------------------

/// Test whether segments (a1-a2) and (b1-b2) properly intersect (cross each
/// other, excluding shared endpoints).  Returns true for a proper crossing.
bool segmentsProperlyIntersect(const Point2D& a1, const Point2D& a2,
                               const Point2D& b1, const Point2D& b2);

/// Test whether segments (a1-a2) and (b1-b2) intersect at all, including
/// endpoint touching and collinear overlap.
bool segmentsIntersect(const Point2D& a1, const Point2D& a2,
                       const Point2D& b1, const Point2D& b2);

// ---------------------------------------------------------------------------
// Point–segment relationship
// ---------------------------------------------------------------------------

/// Is point p on segment (a, b)?
bool pointOnSegment(const Point2D& p, const Point2D& a, const Point2D& b);

// ---------------------------------------------------------------------------
// Point-in-polygon (ray-casting)
// ---------------------------------------------------------------------------

/// Returns true if p is strictly inside the polygon (not on boundary).
bool pointInPolygon(const Point2D& p, const std::vector<Point2D>& polygon);

/// Returns true if p is inside or on the boundary of the polygon.
bool pointInOrOnPolygon(const Point2D& p, const std::vector<Point2D>& polygon);

// ---------------------------------------------------------------------------
// Polygon helpers
// ---------------------------------------------------------------------------

/// Signed area of a simple polygon (positive = CCW, negative = CW).
double signedArea(const std::vector<Point2D>& polygon);

/// Ensure polygon vertices are in counter-clockwise order.
/// Modifies in place.
void ensureCCW(std::vector<Point2D>& polygon);

/// Check if a segment (p1, p2) is free of collisions with a set of
/// obstacle polygons (i.e. does not properly cross any edge AND the
/// midpoint is not inside any polygon).
bool segmentIsFree(const Point2D& p1, const Point2D& p2,
                   const std::vector<std::vector<Point2D>>& obstacles,
                   const std::vector<AABB>& obstacle_aabbs);

}  // namespace planner
