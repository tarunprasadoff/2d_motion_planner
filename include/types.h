#pragma once

#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace planner {

// ---------------------------------------------------------------------------
// 2-D point in local metric frame (metres) or geographic (lon, lat) depending
// on context. Tagged with descriptive aliases where clarity matters.
// ---------------------------------------------------------------------------
struct Point2D {
    double x = 0.0;
    double y = 0.0;

    Point2D() = default;
    Point2D(double x_, double y_) : x(x_), y(y_) {}

    Point2D operator+(const Point2D& o) const { return {x + o.x, y + o.y}; }
    Point2D operator-(const Point2D& o) const { return {x - o.x, y - o.y}; }
    Point2D operator*(double s) const { return {x * s, y * s}; }
    Point2D operator/(double s) const { return {x / s, y / s}; }

    double dot(const Point2D& o) const { return x * o.x + y * o.y; }
    double cross(const Point2D& o) const { return x * o.y - y * o.x; }
    double norm() const { return std::hypot(x, y); }
    double norm_sq() const { return x * x + y * y; }

    Point2D normalized() const {
        double n = norm();
        if (n < 1e-15) return {0, 0};
        return {x / n, y / n};
    }

    bool operator==(const Point2D& o) const {
        constexpr double eps = 1e-9;
        return std::fabs(x - o.x) < eps && std::fabs(y - o.y) < eps;
    }
    bool operator!=(const Point2D& o) const { return !(*this == o); }
};

// ---------------------------------------------------------------------------
// Pose: geographic coordinates (WGS-84) plus altitude and heading.
// ---------------------------------------------------------------------------
struct Pose {
    double latitude  = 0.0;   // degrees
    double longitude = 0.0;   // degrees
    double altitude  = 0.0;   // metres AMSL
    std::optional<double> heading;  // degrees; may be null
};

// ---------------------------------------------------------------------------
// Polygon obstacle (geographic coordinates, before metric conversion).
// ---------------------------------------------------------------------------
struct GeoPolygon {
    std::vector<Point2D> vertices;   // (lon, lat) pairs – GeoJSON order
    double buffer_m = 0.0;
};

// ---------------------------------------------------------------------------
// Polygon in local metric frame.
// ---------------------------------------------------------------------------
struct MetricPolygon {
    std::vector<Point2D> vertices;   // (x, y) metres
    double buffer_m = 0.0;
};

// ---------------------------------------------------------------------------
// Axis-aligned bounding box.
// ---------------------------------------------------------------------------
struct AABB {
    double min_x =  std::numeric_limits<double>::max();
    double min_y =  std::numeric_limits<double>::max();
    double max_x = -std::numeric_limits<double>::max();
    double max_y = -std::numeric_limits<double>::max();

    void expand(const Point2D& p) {
        min_x = std::min(min_x, p.x);
        min_y = std::min(min_y, p.y);
        max_x = std::max(max_x, p.x);
        max_y = std::max(max_y, p.y);
    }

    bool overlaps(const AABB& o) const {
        return !(max_x < o.min_x || min_x > o.max_x ||
                 max_y < o.min_y || min_y > o.max_y);
    }
};

inline AABB computeAABB(const std::vector<Point2D>& pts) {
    AABB box;
    for (auto& p : pts) box.expand(p);
    return box;
}

// ---------------------------------------------------------------------------
// Planner input / output.
// ---------------------------------------------------------------------------
struct PlannerInput {
    Pose start;
    Pose goal;
    std::vector<GeoPolygon> obstacles;
};

struct PlannerOutput {
    bool success = false;
    std::vector<Pose> waypoints;
    double total_distance_m = 0.0;
    std::string error_message;

    // Visualization data (populated only when visualize=true in planPath).
    struct VizData {
        std::vector<std::vector<Point2D>> original_polygons;      // metric, pre-inflation
        std::vector<std::vector<Point2D>> inflated_pre_simplify;  // after inflation, before DP
        std::vector<std::vector<Point2D>> inflated_post_simplify; // final polygons
        Point2D start_metric;
        Point2D goal_metric;
        std::vector<Point2D> path_metric;  // ordered path waypoints in metric
        AABB search_corridor;              // AABB of the successful search corridor
    };
    std::optional<VizData> viz;
};

}  // namespace planner
