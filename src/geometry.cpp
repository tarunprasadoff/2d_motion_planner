#include "geometry.h"

#include <algorithm>
#include <cmath>

namespace planner {

namespace {

constexpr double kEps = 1e-9;

/// 2D cross product of vectors (b-a) x (c-a).
inline double cross2(const Point2D& a, const Point2D& b, const Point2D& c) {
    return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

/// Orientation of triplet (p, q, r):  +1 = CCW, -1 = CW, 0 = collinear.
inline int orientation(const Point2D& p, const Point2D& q, const Point2D& r) {
    double v = cross2(p, q, r);
    if (v > kEps)  return  1;
    if (v < -kEps) return -1;
    return 0;
}

/// Is point q on segment pr, given that p, q, r are collinear?
inline bool onSegmentCollinear(const Point2D& p, const Point2D& q, const Point2D& r) {
    return q.x <= std::max(p.x, r.x) + kEps && q.x >= std::min(p.x, r.x) - kEps &&
           q.y <= std::max(p.y, r.y) + kEps && q.y >= std::min(p.y, r.y) - kEps;
}

}  // anonymous namespace

// ---------------------------------------------------------------------------
// Segment intersection
// ---------------------------------------------------------------------------

bool segmentsProperlyIntersect(const Point2D& a1, const Point2D& a2,
                               const Point2D& b1, const Point2D& b2) {
    int d1 = orientation(b1, b2, a1);
    int d2 = orientation(b1, b2, a2);
    int d3 = orientation(a1, a2, b1);
    int d4 = orientation(a1, a2, b2);

    // Proper crossing: endpoints of each segment lie on opposite sides of the
    // other segment's supporting line.
    if (d1 != 0 && d2 != 0 && d3 != 0 && d4 != 0 &&
        d1 != d2 && d3 != d4) {
        return true;
    }
    return false;
}

bool segmentsIntersect(const Point2D& a1, const Point2D& a2,
                       const Point2D& b1, const Point2D& b2) {
    int d1 = orientation(b1, b2, a1);
    int d2 = orientation(b1, b2, a2);
    int d3 = orientation(a1, a2, b1);
    int d4 = orientation(a1, a2, b2);

    if (d1 != d2 && d3 != d4) return true;

    // Collinear special cases
    if (d1 == 0 && onSegmentCollinear(b1, a1, b2)) return true;
    if (d2 == 0 && onSegmentCollinear(b1, a2, b2)) return true;
    if (d3 == 0 && onSegmentCollinear(a1, b1, a2)) return true;
    if (d4 == 0 && onSegmentCollinear(a1, b2, a2)) return true;

    return false;
}

// ---------------------------------------------------------------------------
// Point on segment
// ---------------------------------------------------------------------------

bool pointOnSegment(const Point2D& p, const Point2D& a, const Point2D& b) {
    double cross_val = cross2(a, b, p);
    if (std::fabs(cross_val) > kEps) return false;
    return onSegmentCollinear(a, p, b);
}

// ---------------------------------------------------------------------------
// Point-in-polygon (ray casting)
// ---------------------------------------------------------------------------

bool pointInPolygon(const Point2D& p, const std::vector<Point2D>& polygon) {
    int n = static_cast<int>(polygon.size());
    if (n < 3) return false;

    bool inside = false;
    for (int i = 0, j = n - 1; i < n; j = i++) {
        const auto& vi = polygon[i];
        const auto& vj = polygon[j];

        // Check if p is on an edge
        if (pointOnSegment(p, vi, vj)) return false;  // on boundary, not strictly inside

        if (((vi.y > p.y) != (vj.y > p.y)) &&
            (p.x < (vj.x - vi.x) * (p.y - vi.y) / (vj.y - vi.y) + vi.x)) {
            inside = !inside;
        }
    }
    return inside;
}

bool pointInOrOnPolygon(const Point2D& p, const std::vector<Point2D>& polygon) {
    int n = static_cast<int>(polygon.size());
    if (n < 3) return false;

    // First check boundary
    for (int i = 0, j = n - 1; i < n; j = i++) {
        if (pointOnSegment(p, polygon[i], polygon[j])) return true;
    }

    // Then check interior
    return pointInPolygon(p, polygon);
}

// ---------------------------------------------------------------------------
// Polygon helpers
// ---------------------------------------------------------------------------

double signedArea(const std::vector<Point2D>& polygon) {
    double area = 0.0;
    int n = static_cast<int>(polygon.size());
    for (int i = 0; i < n; ++i) {
        int j = (i + 1) % n;
        area += polygon[i].x * polygon[j].y;
        area -= polygon[j].x * polygon[i].y;
    }
    return area * 0.5;
}

void ensureCCW(std::vector<Point2D>& polygon) {
    if (signedArea(polygon) < 0.0) {
        std::reverse(polygon.begin(), polygon.end());
    }
}

// ---------------------------------------------------------------------------
// Free-segment check against obstacle set
// ---------------------------------------------------------------------------

bool segmentIsFree(const Point2D& p1, const Point2D& p2,
                   const std::vector<std::vector<Point2D>>& obstacles,
                   const std::vector<AABB>& obstacle_aabbs) {
    // Compute AABB of the segment for broad-phase filtering
    AABB seg_aabb;
    seg_aabb.expand(p1);
    seg_aabb.expand(p2);

    Point2D mid{(p1.x + p2.x) * 0.5, (p1.y + p2.y) * 0.5};

    for (size_t oi = 0; oi < obstacles.size(); ++oi) {
        // Broad phase: skip obstacles whose AABB doesn't overlap segment AABB
        if (!seg_aabb.overlaps(obstacle_aabbs[oi])) continue;

        const auto& poly = obstacles[oi];
        int n = static_cast<int>(poly.size());

        // Check edge intersections
        for (int i = 0, j = n - 1; i < n; j = i++) {
            if (segmentsProperlyIntersect(p1, p2, poly[i], poly[j])) {
                return false;
            }
        }

        // Check that the midpoint of the segment is not inside the polygon.
        // This catches segments that lie entirely within an obstacle without
        // crossing any edge.
        if (pointInPolygon(mid, poly)) {
            return false;
        }
    }
    return true;
}

}  // namespace planner
