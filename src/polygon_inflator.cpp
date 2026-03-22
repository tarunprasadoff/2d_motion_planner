#include "polygon_inflator.h"
#include "geometry.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace planner {

namespace {

/// Compute the outward unit normal for edge (v1 -> v2) of a CCW polygon.
Point2D outwardNormal(const Point2D& v1, const Point2D& v2) {
    Point2D edge = v2 - v1;
    double len = edge.norm();
    if (len < 1e-15) return {0, 0};
    return {edge.y / len, -edge.x / len};
}

/// Perpendicular distance from point p to the line through a and b.
double perpendicularDistance(const Point2D& p, const Point2D& a, const Point2D& b) {
    Point2D ab = b - a;
    double len = ab.norm();
    if (len < 1e-15) return (p - a).norm();
    return std::fabs(ab.cross(p - a)) / len;
}

/// Ramer-Douglas-Peucker simplification for a polyline (open).
/// Returns indices of kept vertices.
void rdpRecurse(const std::vector<Point2D>& pts,
                int start, int end, double epsilon,
                std::vector<bool>& keep) {
    if (end - start < 2) return;

    double max_dist = 0.0;
    int max_idx = start;
    for (int i = start + 1; i < end; ++i) {
        double d = perpendicularDistance(pts[i], pts[start], pts[end]);
        if (d > max_dist) {
            max_dist = d;
            max_idx = i;
        }
    }

    if (max_dist > epsilon) {
        keep[max_idx] = true;
        rdpRecurse(pts, start, max_idx, epsilon, keep);
        rdpRecurse(pts, max_idx, end, epsilon, keep);
    }
}

/// Simplify a closed polygon using Douglas-Peucker.
/// The tolerance is in the same units as the polygon coordinates.
std::vector<Point2D> simplifyPolygon(const std::vector<Point2D>& polygon,
                                     double epsilon) {
    int n = static_cast<int>(polygon.size());
    if (n <= 4 || epsilon <= 0.0) return polygon;

    // For a closed polygon: find the two farthest vertices, split into
    // two chains, simplify each, combine.
    double max_dist_sq = 0.0;
    int idx_a = 0, idx_b = 0;
    for (int i = 0; i < n; ++i) {
        for (int j = i + 1; j < n; ++j) {
            double d2 = (polygon[i] - polygon[j]).norm_sq();
            if (d2 > max_dist_sq) {
                max_dist_sq = d2;
                idx_a = i;
                idx_b = j;
            }
        }
    }

    // Build the keep array
    std::vector<bool> keep(n, false);
    keep[idx_a] = true;
    keep[idx_b] = true;

    // Chain 1: idx_a -> idx_b (forward)
    rdpRecurse(polygon, idx_a, idx_b, epsilon, keep);

    // Chain 2: idx_b -> idx_a (wrapping around).  Create a temporary
    // "unwrapped" list so the recursion can index linearly.
    if (idx_b < n - 1 || idx_a > 0) {
        // Build chain: idx_b, idx_b+1, ..., n-1, 0, 1, ..., idx_a
        std::vector<Point2D> chain2;
        std::vector<int> chain2_map;  // maps chain2 index -> original index
        for (int i = idx_b; i != idx_a; i = (i + 1) % n) {
            chain2.push_back(polygon[i]);
            chain2_map.push_back(i);
        }
        chain2.push_back(polygon[idx_a]);
        chain2_map.push_back(idx_a);

        std::vector<bool> keep2(chain2.size(), false);
        keep2[0] = true;
        keep2[chain2.size() - 1] = true;
        rdpRecurse(chain2, 0, static_cast<int>(chain2.size()) - 1, epsilon, keep2);

        for (size_t i = 0; i < chain2.size(); ++i) {
            if (keep2[i]) keep[chain2_map[i]] = true;
        }
    }

    std::vector<Point2D> result;
    for (int i = 0; i < n; ++i) {
        if (keep[i]) result.push_back(polygon[i]);
    }

    return result;
}

}  // anonymous namespace

std::vector<Point2D> inflatePolygon(const std::vector<Point2D>& polygon,
                                    double distance,
                                    int /*arc_segments*/) {
    int n = static_cast<int>(polygon.size());
    if (n < 3) {
        throw std::runtime_error("inflatePolygon: polygon must have >= 3 vertices");
    }

    // Pre-compute outward normals for each edge i -> (i+1)%n
    std::vector<Point2D> normals(n);
    for (int i = 0; i < n; ++i) {
        int j = (i + 1) % n;
        normals[i] = outwardNormal(polygon[i], polygon[j]);
    }

    // For each vertex, offset along the bisector of the two adjacent normals.
    // Offset distance = distance / cos(half_angle_between_normals).
    std::vector<Point2D> result;
    result.reserve(n);

    for (int i = 0; i < n; ++i) {
        int prev = (i - 1 + n) % n;

        Point2D n_prev = normals[prev];
        Point2D n_curr = normals[i];

        Point2D bisector = n_prev + n_curr;
        double bisector_len = bisector.norm();

        if (bisector_len < 1e-12) {
            result.push_back(polygon[i] + n_prev * distance);
            continue;
        }

        bisector = bisector / bisector_len;
        double cos_half = n_prev.dot(bisector);
        if (cos_half < 0.15) cos_half = 0.15;

        double offset_dist = distance / cos_half;
        result.push_back(polygon[i] + bisector * offset_dist);
    }

    return result;
}

std::vector<std::vector<Point2D>> inflateAllPolygons(
    std::vector<MetricPolygon>& metric_obstacles,
    int arc_segments,
    std::vector<std::vector<Point2D>>* pre_simplify_out) {

    std::vector<std::vector<Point2D>> inflated;
    inflated.reserve(metric_obstacles.size());

    if (pre_simplify_out) {
        pre_simplify_out->clear();
        pre_simplify_out->reserve(metric_obstacles.size());
    }

    // Douglas-Peucker simplification tolerance (metres).
    // We over-inflate by this amount so that even in the worst case the
    // effective clearance never drops below the requested buffer_m.
    constexpr double kDPTolerance = 0.5;

    for (auto& mp : metric_obstacles) {
        ensureCCW(mp.vertices);

        std::vector<Point2D> poly;
        if (mp.buffer_m > 0.0) {
            // Inflate by buffer_m + kDPTolerance so that after simplification
            // (which can cut inward by up to kDPTolerance) the minimum
            // clearance is still >= buffer_m.
            poly = inflatePolygon(mp.vertices, mp.buffer_m + kDPTolerance, arc_segments);
        } else {
            poly = mp.vertices;
        }

        // Save the pre-simplification state if requested.
        if (pre_simplify_out) {
            pre_simplify_out->push_back(poly);
        }

        // Simplify polygons with many vertices.
        if (static_cast<int>(poly.size()) > 24) {
            poly = simplifyPolygon(poly, kDPTolerance);
        }

        inflated.push_back(std::move(poly));
    }

    return inflated;
}

}  // namespace planner
