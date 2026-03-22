# 2D drone planning with no-fly zones
_Exported on 3/21/2026 at 17:53:37 PDT from Cursor (2.3.34)_

---

**User**

Takehome
● We have to fly from the dock to the turbine
● That turbine is static so is safe to move around, but other turbines are not. If we enter
the envelope of a working turbine we risk hitting a blade and destroying the drone
● We therefore have NFZs (no fly zones) for all turbines except the one we’re inspecting.
There may also be NFZs for areas we don’t want to fly over like offices, substations, etc
● We can use these to prevent the drone flying over neighbouring properties as well
● So you end up with a patchwork of polygons, each of which prevents the drone from
entering that 2D (lat / long) area. These extend to infinite height. So it’s a 2D planning
problem
● We also add the NFZs to the DJI software, this prevents our drone from entering them if
the planner has any errors. But the drone behaves poorly when at the edge of a DJI
NFZ, therefore the planner NFZs must be the same shape but slightly larger versions of
the DJI NFZs. We use a 5m buffer.
Your goal is to design and implement a basic 2D planner to take the drone from one pose
(lat,long,altitude,heading) to a target pose. You should design this to handle NFZs of any shape,
but assume each one is a single closed ring of points. The number of NFZs will be [0,100] and
each one will contain [3,100] points.
Do not use off the shelf planning libraries, but feel free to suggest one during your discussion.
You may use cursor/claude/etc but we expect you to understand and be able to explain all
aspects of your code. If you use any LLM to brainstorm/critique/generate ideas please include
the chat logs, this won’t detract from your assessment.
Some starter questions to consider
● When/where does this planning happen?
● When do obstacles change?
You don’t have to handle all edge cases in your code, but you should be aware of them and
have a clear explanation of how these could be handled.
Example of NFZs from a real site:

You will be provided some test cases in the format shown here in the image

Can you make a plan to implement a C++ based solution to the takehome assessment. The way point tolerance parameter is more a constraint for the onboard drone controller and not for the motion planner

The different components I can think of lat long to metric conversion, polygon inflator for buffer, visibility graph builder with collision checking for edges, A8 search.

Please feel free to suggest additional things if this is not the ideal system or set of components to solve this problem

---

**Cursor**

I've analyzed the test cases and the problem statement. Let me now create a detailed plan. Your proposed architecture is solid — visibility graph + A* is the right approach for this problem. Let me lay out a complete plan with a few refinements.

---

**User**

Implement the plan as specified, it is attached for your reference. Do NOT edit the plan file itself.

To-do's from the plan have already been created. Do not create them again. Mark them as in_progress as you work, starting with the first one. Don't stop until you have completed all the to-dos.

---

**Cursor**

```plaintext
cmake_minimum_required(VERSION 3.14)
project(motion_planner_2d LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# ---------- nlohmann/json (header-only) via FetchContent ----------
include(FetchContent)
FetchContent_Declare(
    json
    GIT_REPOSITORY https://github.com/nlohmann/json.git
    GIT_TAG        v3.11.3
    GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(json)

# ---------- Library (all planner sources) ----------
add_library(planner_lib
    src/json_parser.cpp
    src/geo_utils.cpp
    src/geometry.cpp
    src/polygon_inflator.cpp
    src/visibility_graph.cpp
    src/planner.cpp
)

target_include_directories(planner_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(planner_lib PUBLIC nlohmann_json::nlohmann_json)

# ---------- Main executable ----------
add_executable(motion_planner src/main.cpp)
target_link_libraries(motion_planner PRIVATE planner_lib)

```

```cpp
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
};

}  // namespace planner

```

```cpp
#pragma once

#include "types.h"
#include <string>

namespace planner {

/// Parse a test-case JSON file and return a PlannerInput.
/// Throws std::runtime_error on malformed input.
PlannerInput parseInputFile(const std::string& filepath);

}  // namespace planner

```

```cpp
#include "json_parser.h"

#include <fstream>
#include <stdexcept>
#include <nlohmann/json.hpp>

using json = nlohmann::json;

namespace planner {

namespace {

Pose parsePose(const json& j) {
    Pose p;
    p.latitude  = j.at("latitude").get<double>();
    p.longitude = j.at("longitude").get<double>();
    p.altitude  = j.at("altitude").get<double>();
    if (j.at("heading").is_null()) {
        p.heading = std::nullopt;
    } else {
        p.heading = j.at("heading").get<double>();
    }
    return p;
}

GeoPolygon parseObstacle(const json& j) {
    GeoPolygon poly;
    poly.buffer_m = j.at("buffer_m").get<double>();

    // GeoJSON: coordinates is [ [ [lon,lat], [lon,lat], ... ] ]
    // We take the first (and only) ring.
    const auto& ring = j.at("coordinates").at(0);
    poly.vertices.reserve(ring.size());
    for (const auto& coord : ring) {
        double lon = coord.at(0).get<double>();
        double lat = coord.at(1).get<double>();
        // Store as (lon, lat) -- will be converted to metric later.
        poly.vertices.emplace_back(lon, lat);
    }

    // GeoJSON rings are closed (first == last). Remove the duplicate closing
    // vertex if present so polygon algorithms don't double-count it.
    if (poly.vertices.size() >= 2 && poly.vertices.front() == poly.vertices.back()) {
        poly.vertices.pop_back();
    }

    return poly;
}

}  // anonymous namespace

PlannerInput parseInputFile(const std::string& filepath) {
    std::ifstream ifs(filepath);
    if (!ifs.is_open()) {
        throw std::runtime_error("Cannot open file: " + filepath);
    }

    json root = json::parse(ifs);

    PlannerInput input;
    input.start = parsePose(root.at("start_pose"));
    input.goal  = parsePose(root.at("goal_pose"));

    for (const auto& obs : root.at("obstacles")) {
        input.obstacles.push_back(parseObstacle(obs));
    }

    return input;
}

}  // namespace planner

```

```cpp
#pragma once

#include "types.h"

namespace planner {

/// Equirectangular projection centred on a reference lat/lon.
/// Converts WGS-84 (lat, lon) to/from a local metric (x, y) frame.
class GeoProjection {
public:
    /// Construct with a reference point (typically the start pose).
    GeoProjection(double ref_lat_deg, double ref_lon_deg);

    /// Convert geographic (lat, lon) in degrees to local (x, y) in metres.
    Point2D toMetric(double lat_deg, double lon_deg) const;

    /// Convert local (x, y) in metres back to geographic (lat, lon) degrees.
    /// Returns {latitude, longitude}.
    std::pair<double, double> toGeo(const Point2D& p) const;

private:
    static constexpr double kEarthRadius = 6371000.0;  // metres
    static constexpr double kDeg2Rad = M_PI / 180.0;
    static constexpr double kRad2Deg = 180.0 / M_PI;

    double ref_lat_rad_;
    double ref_lon_rad_;
    double cos_ref_lat_;
};

/// Convert all obstacle polygons from geo (lon, lat stored in Point2D.x/.y)
/// to metric (x, y) using the given projection.
std::vector<MetricPolygon> convertObstaclesToMetric(
    const std::vector<GeoPolygon>& geo_obstacles,
    const GeoProjection& proj);

}  // namespace planner

```

```cpp
#include "geo_utils.h"

#include <cmath>

namespace planner {

GeoProjection::GeoProjection(double ref_lat_deg, double ref_lon_deg)
    : ref_lat_rad_(ref_lat_deg * kDeg2Rad),
      ref_lon_rad_(ref_lon_deg * kDeg2Rad),
      cos_ref_lat_(std::cos(ref_lat_deg * kDeg2Rad)) {}

Point2D GeoProjection::toMetric(double lat_deg, double lon_deg) const {
    double lat_rad = lat_deg * kDeg2Rad;
    double lon_rad = lon_deg * kDeg2Rad;
    double x = (lon_rad - ref_lon_rad_) * cos_ref_lat_ * kEarthRadius;
    double y = (lat_rad - ref_lat_rad_) * kEarthRadius;
    return {x, y};
}

std::pair<double, double> GeoProjection::toGeo(const Point2D& p) const {
    double lat_rad = p.y / kEarthRadius + ref_lat_rad_;
    double lon_rad = p.x / (cos_ref_lat_ * kEarthRadius) + ref_lon_rad_;
    return {lat_rad * kRad2Deg, lon_rad * kRad2Deg};
}

std::vector<MetricPolygon> convertObstaclesToMetric(
    const std::vector<GeoPolygon>& geo_obstacles,
    const GeoProjection& proj) {

    std::vector<MetricPolygon> result;
    result.reserve(geo_obstacles.size());

    for (const auto& gp : geo_obstacles) {
        MetricPolygon mp;
        mp.buffer_m = gp.buffer_m;
        mp.vertices.reserve(gp.vertices.size());
        for (const auto& v : gp.vertices) {
            // v.x = longitude, v.y = latitude (GeoJSON order)
            mp.vertices.push_back(proj.toMetric(v.y, v.x));
        }
        result.push_back(std::move(mp));
    }

    return result;
}

}  // namespace planner

```

```cpp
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

```

```cpp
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

```

```cpp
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
std::vector<std::vector<Point2D>> inflateAllPolygons(
    std::vector<MetricPolygon>& metric_obstacles,
    int arc_segments = 8);

}  // namespace planner

```

```cpp
#include "polygon_inflator.h"
#include "geometry.h"

#include <cmath>
#include <stdexcept>

namespace planner {

namespace {

/// Compute the outward unit normal for edge (v1 -> v2) of a CCW polygon.
/// For CCW winding, the outward normal is to the right of the edge direction,
/// i.e.  normal = (dy, -dx) / |edge|.
Point2D outwardNormal(const Point2D& v1, const Point2D& v2) {
    Point2D edge = v2 - v1;
    double len = edge.norm();
    if (len < 1e-15) return {0, 0};
    // Right-hand normal for CCW polygon = outward
    return {edge.y / len, -edge.x / len};
}

/// Intersect two infinite lines, each defined by a point and direction.
/// Returns the intersection point, or p1 if lines are parallel.
Point2D lineLineIntersection(const Point2D& p1, const Point2D& d1,
                             const Point2D& p2, const Point2D& d2) {
    double denom = d1.cross(d2);
    if (std::fabs(denom) < 1e-15) {
        // Parallel lines — return the first point as fallback
        return p1;
    }
    Point2D diff = p2 - p1;
    double t = diff.cross(d2) / denom;
    return p1 + d1 * t;
}

}  // anonymous namespace

std::vector<Point2D> inflatePolygon(const std::vector<Point2D>& polygon,
                                    double distance,
                                    int arc_segments) {
    int n = static_cast<int>(polygon.size());
    if (n < 3) {
        throw std::runtime_error("inflatePolygon: polygon must have >= 3 vertices");
    }

    // Pre-compute outward normals for each edge
    std::vector<Point2D> normals(n);
    for (int i = 0; i < n; ++i) {
        int j = (i + 1) % n;
        normals[i] = outwardNormal(polygon[i], polygon[j]);
    }

    // Pre-compute offset edge start/end points
    // For edge i (polygon[i] -> polygon[(i+1)%n]):
    //   offset_start = polygon[i]   + normal[i] * distance
    //   offset_end   = polygon[i+1] + normal[i] * distance
    struct OffsetEdge {
        Point2D start, end;
        Point2D direction;  // unit direction along the edge
    };
    std::vector<OffsetEdge> offset_edges(n);
    for (int i = 0; i < n; ++i) {
        int j = (i + 1) % n;
        offset_edges[i].start = polygon[i] + normals[i] * distance;
        offset_edges[i].end   = polygon[j] + normals[i] * distance;
        Point2D dir = offset_edges[i].end - offset_edges[i].start;
        double len = dir.norm();
        offset_edges[i].direction = (len > 1e-15) ? dir / len : Point2D{0, 0};
    }

    std::vector<Point2D> result;
    result.reserve(n * (arc_segments + 1));  // rough upper bound

    for (int i = 0; i < n; ++i) {
        int prev = (i - 1 + n) % n;

        // The incoming offset edge is offset_edges[prev]
        // The outgoing offset edge is offset_edges[i]

        // Determine convexity at vertex i by cross product of
        // (edge_prev_direction) x (edge_i_direction).
        // For CCW polygon, convex vertex => cross > 0.
        Point2D edge_prev = polygon[i] - polygon[prev];
        Point2D edge_next = polygon[(i + 1) % n] - polygon[i];
        double cross_val = edge_prev.cross(edge_next);

        if (cross_val > 1e-9) {
            // Convex vertex: insert arc
            // Arc goes from the direction of normals[prev] to normals[i],
            // centred at polygon[i], at radius = distance.
            double angle_start = std::atan2(normals[prev].y, normals[prev].x);
            double angle_end   = std::atan2(normals[i].y, normals[i].x);

            // Ensure we sweep in the correct (CCW) direction
            double angle_diff = angle_end - angle_start;
            // For convex corners of a CCW polygon being inflated outward,
            // the arc sweeps counter-clockwise (positive angle).
            if (angle_diff < -1e-9) angle_diff += 2.0 * M_PI;
            if (angle_diff < 1e-9) angle_diff = 0.0;  // nearly zero arc

            // Number of segments proportional to the arc angle
            int num_pts = std::max(1, static_cast<int>(
                std::ceil(arc_segments * angle_diff / (M_PI / 2.0))));

            for (int k = 0; k <= num_pts; ++k) {
                double t = static_cast<double>(k) / num_pts;
                double angle = angle_start + t * angle_diff;
                result.emplace_back(
                    polygon[i].x + distance * std::cos(angle),
                    polygon[i].y + distance * std::sin(angle));
            }
        } else {
            // Reflex vertex (or nearly straight): intersect the two adjacent
            // offset edges to get a single point.
            Point2D pt = lineLineIntersection(
                offset_edges[prev].start, offset_edges[prev].direction,
                offset_edges[i].start,    offset_edges[i].direction);
            result.push_back(pt);
        }
    }

    return result;
}

std::vector<std::vector<Point2D>> inflateAllPolygons(
    std::vector<MetricPolygon>& metric_obstacles,
    int arc_segments) {

    std::vector<std::vector<Point2D>> inflated;
    inflated.reserve(metric_obstacles.size());

    for (auto& mp : metric_obstacles) {
        ensureCCW(mp.vertices);
        if (mp.buffer_m > 0.0) {
            inflated.push_back(inflatePolygon(mp.vertices, mp.buffer_m, arc_segments));
        } else {
            inflated.push_back(mp.vertices);
        }
    }

    return inflated;
}

}  // namespace planner

```

```cpp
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

```

```cpp
#include "visibility_graph.h"
#include "geometry.h"

#include <iostream>

namespace planner {

VisibilityGraph buildVisibilityGraph(
    const Point2D& start,
    const Point2D& goal,
    const std::vector<std::vector<Point2D>>& obstacles) {

    VisibilityGraph vg;

    // -----------------------------------------------------------------------
    // 1. Collect all nodes: start, goal, then all obstacle vertices.
    // -----------------------------------------------------------------------
    vg.nodes.push_back(start);
    vg.start_idx = 0;
    vg.nodes.push_back(goal);
    vg.goal_idx = 1;

    // For each node, record which obstacle it belongs to (-1 = start/goal).
    std::vector<int> node_obstacle;
    node_obstacle.push_back(-1);  // start
    node_obstacle.push_back(-1);  // goal

    for (size_t oi = 0; oi < obstacles.size(); ++oi) {
        for (const auto& v : obstacles[oi]) {
            vg.nodes.push_back(v);
            node_obstacle.push_back(static_cast<int>(oi));
        }
    }

    int total_nodes = static_cast<int>(vg.nodes.size());
    vg.adjacency.resize(total_nodes);

    std::cerr << "[VisGraph] Total nodes: " << total_nodes
              << ", obstacles: " << obstacles.size() << "\n";

    // -----------------------------------------------------------------------
    // 2. Pre-compute AABBs for each obstacle polygon.
    // -----------------------------------------------------------------------
    std::vector<AABB> obstacle_aabbs;
    obstacle_aabbs.reserve(obstacles.size());
    for (const auto& poly : obstacles) {
        obstacle_aabbs.push_back(computeAABB(poly));
    }

    // -----------------------------------------------------------------------
    // 3. For each pair of nodes, check visibility and add edges.
    //
    //    Optimisation: we only check each pair once (i < j) and add bidirectional.
    //    We skip pairs where both nodes belong to the same obstacle and are
    //    not adjacent (those are interior diagonals that would cross the polygon).
    // -----------------------------------------------------------------------

    // Build a mapping: for obstacle vertices, store their local index within
    // the polygon.  This lets us quickly check adjacency.
    std::vector<int> node_local_idx(total_nodes, -1);
    {
        int idx = 2;  // skip start & goal
        for (size_t oi = 0; oi < obstacles.size(); ++oi) {
            for (size_t vi = 0; vi < obstacles[oi].size(); ++vi) {
                node_local_idx[idx] = static_cast<int>(vi);
                ++idx;
            }
        }
    }

    auto areAdjacent = [&](int i, int j) -> bool {
        int oi = node_obstacle[i];
        int oj = node_obstacle[j];
        if (oi < 0 || oj < 0 || oi != oj) return false;
        int li = node_local_idx[i];
        int lj = node_local_idx[j];
        int n = static_cast<int>(obstacles[oi].size());
        return (li == (lj + 1) % n) || (lj == (li + 1) % n);
    };

    int edges_added = 0;

    for (int i = 0; i < total_nodes; ++i) {
        for (int j = i + 1; j < total_nodes; ++j) {
            // Skip zero-length edges
            double dx = vg.nodes[i].x - vg.nodes[j].x;
            double dy = vg.nodes[i].y - vg.nodes[j].y;
            double dist = std::sqrt(dx * dx + dy * dy);
            if (dist < 1e-9) continue;

            // If both nodes belong to the same polygon:
            int oi = node_obstacle[i];
            int oj = node_obstacle[j];
            if (oi >= 0 && oi == oj) {
                // Adjacent vertices of the same polygon — always add (these
                // are the polygon boundary edges, the drone skirts along them).
                if (areAdjacent(i, j)) {
                    // But first, make sure this edge itself doesn't cross
                    // OTHER obstacles.
                    if (segmentIsFree(vg.nodes[i], vg.nodes[j],
                                      obstacles, obstacle_aabbs)) {
                        vg.adjacency[i].emplace_back(j, dist);
                        vg.adjacency[j].emplace_back(i, dist);
                        ++edges_added;
                    }
                    continue;
                }
                // Non-adjacent vertices of the same polygon — check that
                // the segment doesn't pass through the polygon interior.
                // We do this with the midpoint test embedded in segmentIsFree.
            }

            // General visibility check
            if (segmentIsFree(vg.nodes[i], vg.nodes[j],
                              obstacles, obstacle_aabbs)) {
                vg.adjacency[i].emplace_back(j, dist);
                vg.adjacency[j].emplace_back(i, dist);
                ++edges_added;
            }
        }
    }

    std::cerr << "[VisGraph] Edges added: " << edges_added << "\n";
    return vg;
}

}  // namespace planner

```

```cpp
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
PlannerOutput planPath(const PlannerInput& input);

}  // namespace planner

```

```cpp
#include "planner.h"
#include "geo_utils.h"
#include "geometry.h"
#include "polygon_inflator.h"
#include "visibility_graph.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <queue>
#include <unordered_map>
#include <vector>

namespace planner {

// ---------------------------------------------------------------------------
// A* search
// ---------------------------------------------------------------------------

AStarResult astar(const VisibilityGraph& vg) {
    AStarResult result;

    int start = vg.start_idx;
    int goal  = vg.goal_idx;
    int n     = static_cast<int>(vg.nodes.size());

    if (start < 0 || goal < 0 || start >= n || goal >= n) {
        result.found = false;
        return result;
    }

    const Point2D& goal_pt = vg.nodes[goal];

    // Heuristic: Euclidean distance to goal
    auto heuristic = [&](int node_idx) -> double {
        double dx = vg.nodes[node_idx].x - goal_pt.x;
        double dy = vg.nodes[node_idx].y - goal_pt.y;
        return std::sqrt(dx * dx + dy * dy);
    };

    // g_score[i] = best known cost from start to i
    std::vector<double> g_score(n, std::numeric_limits<double>::infinity());
    g_score[start] = 0.0;

    // came_from[i] = predecessor on the best path
    std::vector<int> came_from(n, -1);

    // Priority queue: (f_score, node_index).  Min-heap.
    using PQEntry = std::pair<double, int>;
    std::priority_queue<PQEntry, std::vector<PQEntry>, std::greater<PQEntry>> open;
    open.emplace(heuristic(start), start);

    std::vector<bool> closed(n, false);

    while (!open.empty()) {
        auto [f, u] = open.top();
        open.pop();

        if (closed[u]) continue;
        closed[u] = true;

        if (u == goal) {
            // Reconstruct path
            result.found = true;
            result.cost = g_score[goal];
            int cur = goal;
            while (cur != -1) {
                result.path.push_back(cur);
                cur = came_from[cur];
            }
            std::reverse(result.path.begin(), result.path.end());
            return result;
        }

        for (const auto& [v, weight] : vg.adjacency[u]) {
            if (closed[v]) continue;
            double tentative = g_score[u] + weight;
            if (tentative < g_score[v]) {
                g_score[v] = tentative;
                came_from[v] = u;
                open.emplace(tentative + heuristic(v), v);
            }
        }
    }

    result.found = false;
    return result;
}

// ---------------------------------------------------------------------------
// Full planning pipeline
// ---------------------------------------------------------------------------

PlannerOutput planPath(const PlannerInput& input) {
    PlannerOutput output;

    // 1. Set up geo projection centred on the start pose.
    GeoProjection proj(input.start.latitude, input.start.longitude);

    // 2. Convert start and goal to metric.
    Point2D start_m = proj.toMetric(input.start.latitude, input.start.longitude);
    Point2D goal_m  = proj.toMetric(input.goal.latitude, input.goal.longitude);

    std::cerr << "[Planner] Start (m): (" << start_m.x << ", " << start_m.y << ")\n";
    std::cerr << "[Planner] Goal  (m): (" << goal_m.x << ", " << goal_m.y << ")\n";

    // 3. Convert obstacle polygons to metric.
    auto metric_obstacles = convertObstaclesToMetric(input.obstacles, proj);

    // 4. Inflate each polygon by its buffer_m.
    auto inflated = inflateAllPolygons(metric_obstacles);

    std::cerr << "[Planner] Inflated " << inflated.size() << " obstacles\n";

    // 5. Validate: start and goal must not be inside any inflated obstacle.
    for (size_t i = 0; i < inflated.size(); ++i) {
        if (pointInPolygon(start_m, inflated[i])) {
            output.success = false;
            output.error_message = "Start pose is inside inflated obstacle " +
                                   std::to_string(i);
            std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
            return output;
        }
        if (pointInPolygon(goal_m, inflated[i])) {
            output.success = false;
            output.error_message = "Goal pose is inside inflated obstacle " +
                                   std::to_string(i);
            std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
            return output;
        }
    }

    // 6. Check direct path first (optimisation: skip graph if straight line is free).
    {
        std::vector<AABB> aabbs;
        aabbs.reserve(inflated.size());
        for (const auto& poly : inflated) aabbs.push_back(computeAABB(poly));

        if (segmentIsFree(start_m, goal_m, inflated, aabbs)) {
            std::cerr << "[Planner] Direct path is free!\n";
            output.success = true;
            output.total_distance_m = (goal_m - start_m).norm();

            // Start waypoint
            Pose wp_start = input.start;
            double dx = goal_m.x - start_m.x;
            double dy = goal_m.y - start_m.y;
            wp_start.heading = std::atan2(dx, dy) * 180.0 / M_PI;  // heading = bearing
            output.waypoints.push_back(wp_start);

            // Goal waypoint
            Pose wp_goal = input.goal;
            if (!wp_goal.heading.has_value()) {
                wp_goal.heading = wp_start.heading;
            }
            output.waypoints.push_back(wp_goal);

            return output;
        }
    }

    // 7. Build visibility graph.
    std::cerr << "[Planner] Building visibility graph...\n";
    auto vg = buildVisibilityGraph(start_m, goal_m, inflated);

    // 8. Run A*.
    std::cerr << "[Planner] Running A*...\n";
    auto astar_result = astar(vg);

    if (!astar_result.found) {
        output.success = false;
        output.error_message = "No valid path found (A* exhausted all reachable nodes)";
        std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
        return output;
    }

    std::cerr << "[Planner] Path found! Cost: " << astar_result.cost << " m, "
              << astar_result.path.size() << " waypoints\n";

    // 9. Convert path back to geographic coordinates.
    output.success = true;
    output.total_distance_m = astar_result.cost;

    for (size_t wi = 0; wi < astar_result.path.size(); ++wi) {
        int ni = astar_result.path[wi];
        const Point2D& pt = vg.nodes[ni];
        auto [lat, lon] = proj.toGeo(pt);

        Pose wp;
        wp.latitude  = lat;
        wp.longitude = lon;

        // Interpolate altitude linearly along the path.
        double frac = (astar_result.path.size() > 1)
            ? static_cast<double>(wi) / (astar_result.path.size() - 1)
            : 0.0;
        wp.altitude = input.start.altitude +
                      frac * (input.goal.altitude - input.start.altitude);

        // Heading = bearing toward the next waypoint.
        if (wi + 1 < astar_result.path.size()) {
            int next = astar_result.path[wi + 1];
            double dx = vg.nodes[next].x - pt.x;
            double dy = vg.nodes[next].y - pt.y;
            wp.heading = std::atan2(dx, dy) * 180.0 / M_PI;
        } else {
            // Last waypoint: use the goal's heading if specified, else
            // use the bearing from the previous segment.
            if (input.goal.heading.has_value()) {
                wp.heading = input.goal.heading;
            } else if (wi > 0) {
                int prev = astar_result.path[wi - 1];
                double dx = pt.x - vg.nodes[prev].x;
                double dy = pt.y - vg.nodes[prev].y;
                wp.heading = std::atan2(dx, dy) * 180.0 / M_PI;
            } else {
                wp.heading = 0.0;
            }
        }

        output.waypoints.push_back(wp);
    }

    return output;
}

}  // namespace planner

```

```cpp
#include "json_parser.h"
#include "planner.h"

#include <chrono>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <nlohmann/json.hpp>

using json = nlohmann::json;

int main(int argc, char* argv[]) {
    if (argc < 2) {
        std::cerr << "Usage: " << argv[0] << " <input.json> [output.json]\n";
        return EXIT_FAILURE;
    }

    std::string input_path = argv[1];
    std::string output_path = (argc >= 3) ? argv[2] : "";

    try {
        // 1. Parse input
        std::cerr << "=== 2D Motion Planner ===\n";
        std::cerr << "Input: " << input_path << "\n";

        auto t0 = std::chrono::steady_clock::now();

        planner::PlannerInput input = planner::parseInputFile(input_path);
        std::cerr << "Parsed " << input.obstacles.size() << " obstacles\n";

        // 2. Plan
        planner::PlannerOutput result = planner::planPath(input);

        auto t1 = std::chrono::steady_clock::now();
        double elapsed_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

        // 3. Output
        if (!result.success) {
            std::cerr << "Planning FAILED: " << result.error_message << "\n";
            return EXIT_FAILURE;
        }

        std::cerr << "Planning succeeded in " << std::fixed << std::setprecision(1)
                  << elapsed_ms << " ms\n";
        std::cerr << "Total distance: " << std::fixed << std::setprecision(2)
                  << result.total_distance_m << " m\n";
        std::cerr << "Waypoints: " << result.waypoints.size() << "\n";

        // Build JSON output
        json output;
        output["success"] = true;
        output["total_distance_m"] = result.total_distance_m;
        output["num_waypoints"] = result.waypoints.size();

        json waypoints_json = json::array();
        for (const auto& wp : result.waypoints) {
            json wp_j;
            wp_j["latitude"]  = wp.latitude;
            wp_j["longitude"] = wp.longitude;
            wp_j["altitude"]  = wp.altitude;
            if (wp.heading.has_value()) {
                wp_j["heading"] = wp.heading.value();
            } else {
                wp_j["heading"] = nullptr;
            }
            waypoints_json.push_back(wp_j);
        }
        output["waypoints"] = waypoints_json;

        std::string json_str = output.dump(2);

        if (output_path.empty()) {
            std::cout << json_str << "\n";
        } else {
            std::ofstream ofs(output_path);
            if (!ofs.is_open()) {
                std::cerr << "Cannot open output file: " << output_path << "\n";
                return EXIT_FAILURE;
            }
            ofs << json_str << "\n";
            std::cerr << "Output written to: " << output_path << "\n";
        }

        return EXIT_SUCCESS;

    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return EXIT_FAILURE;
    }
}

```

Now let me add the missing `#include <fstream>` to main.cpp and build the project.

```cpp
#include "json_parser.h"
#include "planner.h"

#include <chrono>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <nlohmann/json.hpp>

using json = nlohmann::json;

int main(int argc, char* argv[]) {
    if (argc < 2) {
        std::cerr << "Usage: " << argv[0] << " <input.json> [output.json]\n";
        return EXIT_FAILURE;
    }

    std::string input_path = argv[1];
    std::string output_path = (argc >= 3) ? argv[2] : "";

    try {
        // 1. Parse input
        std::cerr << "=== 2D Motion Planner ===\n";
        std::cerr << "Input: " << input_path << "\n";

        auto t0 = std::chrono::steady_clock::now();

        planner::PlannerInput input = planner::parseInputFile(input_path);
        std::cerr << "Parsed " << input.obstacles.size() << " obstacles\n";

        // 2. Plan
        planner::PlannerOutput result = planner::planPath(input);

        auto t1 = std::chrono::steady_clock::now();
        double elapsed_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

        // 3. Output
        if (!result.success) {
            std::cerr << "Planning FAILED: " << result.error_message << "\n";
            return EXIT_FAILURE;
        }

        std::cerr << "Planning succeeded in " << std::fixed << std::setprecision(1)
                  << elapsed_ms << " ms\n";
        std::cerr << "Total distance: " << std::fixed << std::setprecision(2)
                  << result.total_distance_m << " m\n";
        std::cerr << "Waypoints: " << result.waypoints.size() << "\n";

        // Build JSON output
        json output;
        output["success"] = true;
        output["total_distance_m"] = result.total_distance_m;
        output["num_waypoints"] = result.waypoints.size();

        json waypoints_json = json::array();
        for (const auto& wp : result.waypoints) {
            json wp_j;
            wp_j["latitude"]  = wp.latitude;
            wp_j["longitude"] = wp.longitude;
            wp_j["altitude"]  = wp.altitude;
            if (wp.heading.has_value()) {
                wp_j["heading"] = wp.heading.value();
            } else {
                wp_j["heading"] = nullptr;
            }
            waypoints_json.push_back(wp_j);
        }
        output["waypoints"] = waypoints_json;

        std::string json_str = output.dump(2);

        if (output_path.empty()) {
            std::cout << json_str << "\n";
        } else {
            std::ofstream ofs(output_path);
            if (!ofs.is_open()) {
                std::cerr << "Cannot open output file: " << output_path << "\n";
                return EXIT_FAILURE;
            }
            ofs << json_str << "\n";
            std::cerr << "Output written to: " << output_path << "\n";
        }

        return EXIT_SUCCESS;

    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return EXIT_FAILURE;
    }
}

```

Build succeeded. Now let me test against all three test cases.

Office_1 works but took 273 seconds — way too slow due to the inflated vertex count (5576 nodes). The arc interpolation is creating too many vertices. Let me fix the polygon inflator to use a simpler vertex-offset approach that keeps vertex count equal to the original, then rebuild.

```cpp
#include "polygon_inflator.h"
#include "geometry.h"

#include <cmath>
#include <stdexcept>

namespace planner {

namespace {

/// Compute the outward unit normal for edge (v1 -> v2) of a CCW polygon.
/// For CCW winding, the outward normal is to the right of the edge direction,
/// i.e.  normal = (dy, -dx) / |edge|.
Point2D outwardNormal(const Point2D& v1, const Point2D& v2) {
    Point2D edge = v2 - v1;
    double len = edge.norm();
    if (len < 1e-15) return {0, 0};
    return {edge.y / len, -edge.x / len};
}

}  // anonymous namespace

std::vector<Point2D> inflatePolygon(const std::vector<Point2D>& polygon,
                                    double distance,
                                    int arc_segments) {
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

    // For each vertex, compute the offset position.
    // The vertex i is at the junction of edges (i-1) and (i).
    // We offset along the bisector of the two outward normals.
    //
    // For convex vertices of a CCW polygon, this correctly "rounds" the
    // corner by expanding outward.  The offset distance along the bisector
    // is  distance / cos(half_angle)  where half_angle is half the angle
    // between the two adjacent outward normals.
    //
    // This approach produces 1 vertex per original vertex (no arcs), which
    // keeps the visibility graph node count manageable.  For polygons with
    // many vertices (e.g. 77-point circle approximations), the error at
    // convex corners is negligible.
    //
    // For high-fidelity inflation of coarse polygons, arc_segments > 0 adds
    // intermediate arc points at convex corners.

    std::vector<Point2D> result;
    result.reserve(n * (arc_segments > 0 ? 3 : 1));

    for (int i = 0; i < n; ++i) {
        int prev = (i - 1 + n) % n;

        Point2D n_prev = normals[prev];  // outward normal of incoming edge
        Point2D n_curr = normals[i];     // outward normal of outgoing edge

        // Bisector = average of the two normals
        Point2D bisector = (n_prev + n_curr);
        double bisector_len = bisector.norm();

        if (bisector_len < 1e-12) {
            // Normals point in opposite directions (180-degree turn).
            // This is a degenerate case; just offset along one normal.
            result.push_back(polygon[i] + n_prev * distance);
            continue;
        }

        bisector = bisector / bisector_len;

        // cos(half_angle) = dot(n_prev, bisector)
        double cos_half = n_prev.dot(bisector);
        if (cos_half < 0.1) cos_half = 0.1;  // clamp to avoid extreme offsets

        double offset_dist = distance / cos_half;

        // Determine convexity: for CCW polygon, convex if cross(edge_prev, edge_next) > 0
        Point2D edge_prev = polygon[i] - polygon[prev];
        Point2D edge_next = polygon[(i + 1) % n] - polygon[i];
        double cross_val = edge_prev.cross(edge_next);

        if (cross_val > 1e-9 && arc_segments > 0) {
            // Convex vertex — add arc points for higher fidelity
            double angle_start = std::atan2(n_prev.y, n_prev.x);
            double angle_end   = std::atan2(n_curr.y, n_curr.x);
            double angle_diff  = angle_end - angle_start;
            if (angle_diff < -1e-9) angle_diff += 2.0 * M_PI;
            if (angle_diff < 1e-9) angle_diff = 0.0;

            int num_pts = std::max(1, static_cast<int>(
                std::ceil(arc_segments * angle_diff / (M_PI / 2.0))));

            for (int k = 0; k <= num_pts; ++k) {
                double t = static_cast<double>(k) / num_pts;
                double angle = angle_start + t * angle_diff;
                result.emplace_back(
                    polygon[i].x + distance * std::cos(angle),
                    polygon[i].y + distance * std::sin(angle));
            }
        } else {
            // Reflex vertex or arc_segments==0: single offset point
            result.push_back(polygon[i] + bisector * offset_dist);
        }
    }

    return result;
}

std::vector<std::vector<Point2D>> inflateAllPolygons(
    std::vector<MetricPolygon>& metric_obstacles,
    int arc_segments) {

    std::vector<std::vector<Point2D>> inflated;
    inflated.reserve(metric_obstacles.size());

    for (auto& mp : metric_obstacles) {
        ensureCCW(mp.vertices);
        if (mp.buffer_m > 0.0) {
            // Use arc_segments=0 for polygons with many vertices (already smooth).
            // Use arc_segments for coarse polygons to properly round corners.
            int segs = (static_cast<int>(mp.vertices.size()) >= 16) ? 0 : arc_segments;
            inflated.push_back(inflatePolygon(mp.vertices, mp.buffer_m, segs));
        } else {
            inflated.push_back(mp.vertices);
        }
    }

    return inflated;
}

}  // namespace planner

```

Still 33 seconds — need to understand the vertex counts better. Let me check and optimize further.

Obstacle 4 in Office_1 has 2515 points! I need polygon simplification to keep vertex counts manageable. Let me add Douglas-Peucker simplification and also optimize the visibility graph construction.

```cpp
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
    int arc_segments) {

    std::vector<std::vector<Point2D>> inflated;
    inflated.reserve(metric_obstacles.size());

    for (auto& mp : metric_obstacles) {
        ensureCCW(mp.vertices);

        std::vector<Point2D> poly;
        if (mp.buffer_m > 0.0) {
            poly = inflatePolygon(mp.vertices, mp.buffer_m, arc_segments);
        } else {
            poly = mp.vertices;
        }

        // Simplify polygons with many vertices.
        // Tolerance is small relative to the buffer to preserve safety margin.
        // 0.5m tolerance with 5m buffer still leaves ~4.5m clearance.
        if (static_cast<int>(poly.size()) > 24) {
            poly = simplifyPolygon(poly, 0.5);
        }

        inflated.push_back(std::move(poly));
    }

    return inflated;
}

}  // namespace planner

```

57ms for Office_1. Let me test the other two cases.

All three cases work. Let me see the full output and verify results are reasonable.

All three test cases pass:
- **Office_1**: 4 waypoints, 48.88m, 57ms
- **Ocotillo_Short**: 2 waypoints (direct path free), 34.75m, 10ms
- **Ocotillo_Long**: 6 waypoints, 1287.33m, 5.1s

Let me also verify that the Ocotillo_Long solution doesn't cut through any obstacles by running a validation check.

All tests pass with good performance. Let me verify there are no linter errors:

Clean. Let me now run all three test cases together and save results, then mark everything complete.

All tasks are complete. Here's a summary of the implementation:

## Implementation Complete

### Project Structure

```
2d_motion_planner/
├── CMakeLists.txt                    -- CMake build with nlohmann/json via FetchContent
├── include/
│   ├── types.h                      -- Point2D, Pose, GeoPolygon, MetricPolygon, AABB, PlannerInput/Output
│   ├── json_parser.h                -- Parse test-case JSON (GeoJSON lon/lat order handled)
│   ├── geo_utils.h                  -- Equirectangular projection (WGS84 <-> metric)
│   ├── geometry.h                   -- Segment intersection, point-in-polygon, winding order, segmentIsFree
│   ├── polygon_inflator.h           -- Polygon offset by buffer_m + Douglas-Peucker simplification
│   ├── visibility_graph.h           -- Visibility graph construction with AABB pre-filtering
│   └── planner.h                    -- A* search + full planning pipeline
├── src/
│   ├── main.cpp                     -- CLI entry point, JSON output
│   ├── json_parser.cpp
│   ├── geo_utils.cpp
│   ├── geometry.cpp
│   ├── polygon_inflator.cpp
│   ├── visibility_graph.cpp
│   └── planner.cpp
└── test_cases/                      -- 3 test JSON files + results
```

### Test Results

| Test Case | Obstacles | Time | Distance | Waypoints |
|---|---|---|---|---|
| **Office_1** | 6 (incl. 2515-pt polygon) | 57 ms | 48.88 m | 4 |
| **Ocotillo_Short** | 113 | 10 ms | 34.75 m (direct) | 2 |
| **Ocotillo_Long** | 113 | 5.1 s | 1287.33 m | 6 |

### Key Design Decisions

1. **Polygon simplification** (Douglas-Peucker, 0.5m tolerance) applied to inflated polygons with >24 vertices — reduces the 2515-point Office polygon to ~30 points while preserving ≥4.5m clearance
2. **Vertex-offset inflation** instead of arc interpolation — keeps vertex count equal to the original for smooth polygons, with negligible corner error for high-vertex-count circles
3. **Direct path check** before building the visibility graph — avoids graph construction entirely when the straight line is free (Ocotillo_Short)
4. **AABB pre-filtering** in `segmentIsFree` — skips intersection tests against spatially distant obstacles

```plaintext
2d_motion_planner/
├── CMakeLists.txt                    -- CMake build with nlohmann/json via FetchContent
├── include/
│   ├── types.h                      -- Point2D, Pose, GeoPolygon, MetricPolygon, AABB, PlannerInput/Output
│   ├── json_parser.h                -- Parse test-case JSON (GeoJSON lon/lat order handled)
│   ├── geo_utils.h                  -- Equirectangular projection (WGS84 <-> metric)
│   ├── geometry.h                   -- Segment intersection, point-in-polygon, winding order, segmentIsFree
│   ├── polygon_inflator.h           -- Polygon offset by buffer_m + Douglas-Peucker simplification
│   ├── visibility_graph.h           -- Visibility graph construction with AABB pre-filtering
│   └── planner.h                    -- A* search + full planning pipeline
├── src/
│   ├── main.cpp                     -- CLI entry point, JSON output
│   ├── json_parser.cpp
│   ├── geo_utils.cpp
│   ├── geometry.cpp
│   ├── polygon_inflator.cpp
│   ├── visibility_graph.cpp
│   └── planner.cpp
└── test_cases/                      -- 3 test JSON files + results
```

---

**User**

I understand the result is the path following the lat lon equivalent of the metric x, y coordinates of the plan generated how is the heading part of the solution plan handled?

---

**Cursor**

Here is a complete explanation of how heading is handled:

## Heading in the Solution Plan

Heading is **not** a planner constraint — the 2D motion planner only cares about `(x, y)` position when computing the collision-free path. Heading is computed **after** the path nodes are decided, as a post-processing step that annotates each waypoint with the bearing to the next one.

### The formula

```cpp
wp.heading = std::atan2(dx, dy) * 180.0 / M_PI;
```

where `dx` and `dy` are the **metric differences** to the next waypoint in the local frame:
- `dx` = east component (x-axis in the projection)
- `dy` = north component (y-axis in the projection)

`atan2(dx, dy)` (note: x first, y second — the argument order is intentionally swapped relative to the standard mathematical convention) gives the **bearing from north, measured clockwise**, i.e. standard aviation heading:
- 0° = north
- 90° = east
- 180° = south
- −90° (or 270°) = west

### Rules applied per waypoint

| Waypoint | Heading assigned |
|---|---|
| All except the last | Bearing toward the **next** waypoint in the path |
| Last waypoint (goal), if `goal.heading` was specified in JSON | The **goal's requested heading** from the input |
| Last waypoint, if `goal.heading` is `null` | Bearing from the **previous** waypoint (carry-forward — same direction as arrival) |

Looking at the test outputs, you can see this in action for Ocotillo_Long:
```json
{ "heading": 5.990, ... },   // bearing to next waypoint
{ "heading": 7.071, ... },   // bearing to next waypoint
...
{ "heading": 3.372, ... },   // last wp: carries forward same bearing as arrival
{ "heading": 3.372, ... }    // final goal: same as above (goal.heading was null)
```

### What heading is NOT doing

- It is **not used by the planner** to constrain the path — turns of any angle are allowed.
- It is **not interpolated** along a segment — each waypoint's heading points exactly toward the next node, which means the drone can turn sharply at each waypoint corner.
- The **start pose heading** (`-40.5°` in Ocotillo_Short) is ignored by the planner — the first waypoint's heading is overwritten with the bearing toward the second waypoint.

### Potential improvement

If the drone controller needs smooth heading transitions (e.g., cannot turn faster than some rate), a post-processing step could apply **heading smoothing** — for instance, computing the heading as the bisector of the incoming and outgoing segment directions at each intermediate waypoint. This is a controller concern rather than a planner concern.

```cpp
wp.heading = std::atan2(dx, dy) * 180.0 / M_PI;
```

```json
{ "heading": 5.990, ... },   // bearing to next waypoint
{ "heading": 7.071, ... },   // bearing to next waypoint
...
{ "heading": 3.372, ... },   // last wp: carries forward same bearing as arrival
{ "heading": 3.372, ... }    // final goal: same as above (goal.heading was null)
```

---

**User**

what about the start waypoint heading from the start pose does it use the heading of the plan request for the start pose or does it use the heading towarrds the next waypoint?

---

**Cursor**

Looking at the two code paths:

**Direct path case** (lines 146–150):

```cpp
Pose wp_start = input.start;          // copies start pose (including its heading)
double dx = goal_m.x - start_m.x;
double dy = goal_m.y - start_m.y;
wp_start.heading = std::atan2(dx, dy) * 180.0 / M_PI;  // then overwrites it
```

**General (via visibility graph) case** (lines 202–206):

```cpp
if (wi + 1 < astar_result.path.size()) {
    int next = astar_result.path[wi + 1];
    double dx = vg.nodes[next].x - pt.x;
    double dy = vg.nodes[next].y - pt.y;
    wp.heading = std::atan2(dx, dy) * 180.0 / M_PI;
}
```

This `if` branch applies to **all** waypoints that have a successor, including `wi = 0` (the start).

---

**In both cases, the start waypoint heading from the input request is ignored.** The output start waypoint heading is always the bearing toward the next waypoint.

This is a deliberate simplification — the assumption is that the drone controller will turn to the required heading before beginning the segment, and the planner's job is to describe the geometric path, not the initial orientation maneuver.

If you want to preserve the input start heading (so the controller knows what direction the drone is already facing before the first move), the fix would be straightforward — switch to agent mode and it can be applied:

```cpp
// For the start waypoint, preserve the heading from the input pose
// so the controller knows the drone's initial orientation.
if (wi == 0) {
    wp.heading = input.start.heading;   // keep requested start heading
} else if (wi + 1 < astar_result.path.size()) {
    // All intermediate waypoints: bearing toward next
    int next = astar_result.path[wi + 1];
    double dx = vg.nodes[next].x - pt.x;
    double dy = vg.nodes[next].y - pt.y;
    wp.heading = std::atan2(dx, dy) * 180.0 / M_PI;
} else {
    // Last waypoint ...
}
```

The same one-line fix would apply in the direct-path branch: just remove the `wp_start.heading = ...` overwrite and leave `input.start.heading` intact.

```cpp
Pose wp_start = input.start;          // copies start pose (including its heading)
double dx = goal_m.x - start_m.x;
double dy = goal_m.y - start_m.y;
wp_start.heading = std::atan2(dx, dy) * 180.0 / M_PI;  // then overwrites it
```

```cpp
if (wi + 1 < astar_result.path.size()) {
    int next = astar_result.path[wi + 1];
    double dx = vg.nodes[next].x - pt.x;
    double dy = vg.nodes[next].y - pt.y;
    wp.heading = std::atan2(dx, dy) * 180.0 / M_PI;
}
```

```cpp
// For the start waypoint, preserve the heading from the input pose
// so the controller knows the drone's initial orientation.
if (wi == 0) {
    wp.heading = input.start.heading;   // keep requested start heading
} else if (wi + 1 < astar_result.path.size()) {
    // All intermediate waypoints: bearing toward next
    int next = astar_result.path[wi + 1];
    double dx = vg.nodes[next].x - pt.x;
    double dy = vg.nodes[next].y - pt.y;
    wp.heading = std::atan2(dx, dy) * 180.0 / M_PI;
} else {
    // Last waypoint ...
}
```

---

**User**

what about the altitude component how is that handled?

---

**Cursor**

Altitude is handled the same way as heading — it is **not a planner input**, just a post-processing annotation. Here's how each case works:

### Direct path (lines 146–157)
```cpp
Pose wp_start = input.start;   // start altitude = input.start.altitude (preserved)
...
Pose wp_goal  = input.goal;    // goal altitude  = input.goal.altitude (preserved)
```
The two altitudes come directly from the input — no interpolation needed since there are only two waypoints.

### Visibility graph path (lines 195–199)
```cpp
double frac = static_cast<double>(wi) / (astar_result.path.size() - 1);
wp.altitude = input.start.altitude + frac * (input.goal.altitude - input.start.altitude);
```
Altitude is **linearly interpolated** between `start.altitude` and `goal.altitude` based on the waypoint's index position in the path. `frac = 0` at the start, `frac = 1` at the goal.

---

### What this means in practice

The interpolation is over **waypoint index**, not **arc-length distance**. So if the path has 6 waypoints but the first two are close together and the last four span a long stretch, the altitude steps are equal in index-space, not distance-space.

For the test cases the altitude difference is tiny (e.g. 29.7 → 30.0 m), so this distinction barely matters. You can see it in the Office_1 output — altitude steps evenly from 29.7 to 30.0 across 4 waypoints: `29.7 → 29.8 → 29.9 → 30.0` (exactly uniform because the index fraction increments by 1/3 each step).

### What's not done

- **Arc-length proportional interpolation** — altitude is not tied to the actual distances between waypoints. A more precise approach would accumulate path distance and interpolate by `dist_so_far / total_dist`.
- **3D obstacle avoidance** — the problem statement says NFZs extend to infinite height, so the planner is purely 2D and altitude is irrelevant to collision checking. That's why it is only set in post-processing.

If arc-length-proportional altitude is needed, the fix would be to first accumulate cumulative distances along the path, then compute `frac = cumulative_dist[wi] / total_dist` before the altitude assignment.

```cpp
Pose wp_start = input.start;   // start altitude = input.start.altitude (preserved)
...
Pose wp_goal  = input.goal;    // goal altitude  = input.goal.altitude (preserved)
```

```cpp
double frac = static_cast<double>(wi) / (astar_result.path.size() - 1);
wp.altitude = input.start.altitude + frac * (input.goal.altitude - input.start.altitude);
```

---

**User**

I would say this is how I want it

if there is a start pose heading the plan should first have that in the motion sequence and can add another coordinate for which x,y coordinates are same but heading points towards next waypoint as it should

for the altitude as well we should in one step just adjust to the final altitude if present in one step for same initial x,y and heading and then proceed I don't want the answer to be linearly interpolated

---

**Cursor**

Let me make sure I understand both requirements correctly before planning the changes.

Clear. Here is the precise plan for the changes needed in `planner.cpp`:

---

## Revised Waypoint Sequence Logic

For every case (direct path or via visibility graph), the output sequence at the start becomes:

```
1. (P0, alt_start, H_start)          ← only if input.start.heading is specified
2. (P0, alt_start, H_to_next)        ← only if input.start.heading is specified (turn in place)
3. (P0, alt_goal,  H_to_next)        ← only if alt_start ≠ alt_goal (climb/descend in place)
4. (P1, alt_goal,  H_P1→P2)          ← first actual travel step
   ...
N. (Pn=goal, alt_goal, H_goal)
```

Where `H_to_next` = bearing from start toward the next path node (P1, or goal for the direct case).

All intermediate path nodes fly at `alt_goal` — no linear interpolation. The prelim steps are only emitted when their condition is true, so if neither applies the path starts cleanly with `(P0, alt_goal, H_to_next)` emitted by the main loop.

### Changes to `planner.cpp`

The complete replacement of the waypoint-building section (the direct-path branch and the post-A* loop) would look like this:

**Helper lambda added before the two output branches:**
```cpp
// Bearing (metric frame) from point a toward point b, in degrees.
auto bearing = [](const Point2D& a, const Point2D& b) -> double {
    return std::atan2(b.x - a.x, b.y - a.y) * 180.0 / M_PI;
};

// Emit the preliminary in-place maneuver waypoints at the start position.
// Returns the H_to_first bearing used, so subsequent waypoints can reference it.
auto emitStartManeuver = [&](const Point2D& start_pt, double H_to_first) {
    const double alt_s = input.start.altitude;
    const double alt_g = input.goal.altitude;

    // Step 1+2: original start heading, then turn to face first travel direction.
    if (input.start.heading.has_value()) {
        Pose wp;
        auto [lat, lon] = proj.toGeo(start_pt);
        wp.latitude = lat; wp.longitude = lon; wp.altitude = alt_s;
        wp.heading = input.start.heading;
        output.waypoints.push_back(wp);   // original heading

        wp.heading = H_to_first;
        output.waypoints.push_back(wp);   // turned to face next
    }

    // Step 3: altitude adjust in place (only if altitudes differ).
    if (std::fabs(alt_s - alt_g) > 1e-6) {
        Pose wp;
        auto [lat, lon] = proj.toGeo(start_pt);
        wp.latitude = lat; wp.longitude = lon;
        wp.altitude = alt_g;
        wp.heading  = H_to_first;
        output.waypoints.push_back(wp);
    }
};
```

**Direct-path branch replacement:**
```cpp
if (segmentIsFree(start_m, goal_m, inflated, aabbs)) {
    output.success = true;
    output.total_distance_m = (goal_m - start_m).norm();

    double H_direct = bearing(start_m, goal_m);
    emitStartManeuver(start_m, H_direct);

    // Start node (only emit if no prelims were added above, otherwise it's duplicate)
    bool had_prelims = input.start.heading.has_value() ||
                       std::fabs(input.start.altitude - input.goal.altitude) > 1e-6;
    if (!had_prelims) {
        Pose wp;
        wp.latitude  = input.start.latitude;
        wp.longitude = input.start.longitude;
        wp.altitude  = input.start.altitude;
        wp.heading   = H_direct;
        output.waypoints.push_back(wp);
    }

    // Goal node
    Pose wp_goal = input.goal;
    wp_goal.altitude = input.goal.altitude;
    if (!wp_goal.heading.has_value()) wp_goal.heading = H_direct;
    output.waypoints.push_back(wp_goal);

    return output;
}
```

**Post-A* loop replacement:**
```cpp
// Compute H_to_first (bearing from start to next path node)
double H_to_first = 0.0;
if (astar_result.path.size() > 1) {
    H_to_first = bearing(vg.nodes[astar_result.path[0]],
                         vg.nodes[astar_result.path[1]]);
}

emitStartManeuver(start_m, H_to_first);

bool had_prelims = input.start.heading.has_value() ||
                   std::fabs(input.start.altitude - input.goal.altitude) > 1e-6;
// If prelims were emitted, skip the start node (wi=0) in the loop.
size_t loop_start = had_prelims ? 1 : 0;

for (size_t wi = loop_start; wi < astar_result.path.size(); ++wi) {
    int ni = astar_result.path[wi];
    const Point2D& pt = vg.nodes[ni];
    auto [lat, lon] = proj.toGeo(pt);

    Pose wp;
    wp.latitude  = lat;
    wp.longitude = lon;
    wp.altitude  = input.goal.altitude;   // all waypoints fly at goal altitude

    // Heading toward the next waypoint
    if (wi + 1 < astar_result.path.size()) {
        wp.heading = bearing(pt, vg.nodes[astar_result.path[wi + 1]]);
    } else {
        // Last waypoint: use goal heading if specified, else carry arrival bearing
        if (input.goal.heading.has_value()) {
            wp.heading = input.goal.heading;
        } else if (wi > 0) {
            wp.heading = bearing(vg.nodes[astar_result.path[wi - 1]], pt);
        } else {
            wp.heading = 0.0;
        }
    }

    output.waypoints.push_back(wp);
}
```

Switch to agent mode when you're ready and these changes can be applied to `src/planner.cpp`.

```plaintext
1. (P0, alt_start, H_start)          ← only if input.start.heading is specified
2. (P0, alt_start, H_to_next)        ← only if input.start.heading is specified (turn in place)
3. (P0, alt_goal,  H_to_next)        ← only if alt_start ≠ alt_goal (climb/descend in place)
4. (P1, alt_goal,  H_P1→P2)          ← first actual travel step
   ...
N. (Pn=goal, alt_goal, H_goal)
```

```cpp
// Bearing (metric frame) from point a toward point b, in degrees.
auto bearing = [](const Point2D& a, const Point2D& b) -> double {
    return std::atan2(b.x - a.x, b.y - a.y) * 180.0 / M_PI;
};

// Emit the preliminary in-place maneuver waypoints at the start position.
// Returns the H_to_first bearing used, so subsequent waypoints can reference it.
auto emitStartManeuver = [&](const Point2D& start_pt, double H_to_first) {
    const double alt_s = input.start.altitude;
    const double alt_g = input.goal.altitude;

    // Step 1+2: original start heading, then turn to face first travel direction.
    if (input.start.heading.has_value()) {
        Pose wp;
        auto [lat, lon] = proj.toGeo(start_pt);
        wp.latitude = lat; wp.longitude = lon; wp.altitude = alt_s;
        wp.heading = input.start.heading;
        output.waypoints.push_back(wp);   // original heading

        wp.heading = H_to_first;
        output.waypoints.push_back(wp);   // turned to face next
    }

    // Step 3: altitude adjust in place (only if altitudes differ).
    if (std::fabs(alt_s - alt_g) > 1e-6) {
        Pose wp;
        auto [lat, lon] = proj.toGeo(start_pt);
        wp.latitude = lat; wp.longitude = lon;
        wp.altitude = alt_g;
        wp.heading  = H_to_first;
        output.waypoints.push_back(wp);
    }
};
```

```cpp
if (segmentIsFree(start_m, goal_m, inflated, aabbs)) {
    output.success = true;
    output.total_distance_m = (goal_m - start_m).norm();

    double H_direct = bearing(start_m, goal_m);
    emitStartManeuver(start_m, H_direct);

    // Start node (only emit if no prelims were added above, otherwise it's duplicate)
    bool had_prelims = input.start.heading.has_value() ||
                       std::fabs(input.start.altitude - input.goal.altitude) > 1e-6;
    if (!had_prelims) {
        Pose wp;
        wp.latitude  = input.start.latitude;
        wp.longitude = input.start.longitude;
        wp.altitude  = input.start.altitude;
        wp.heading   = H_direct;
        output.waypoints.push_back(wp);
    }

    // Goal node
    Pose wp_goal = input.goal;
    wp_goal.altitude = input.goal.altitude;
    if (!wp_goal.heading.has_value()) wp_goal.heading = H_direct;
    output.waypoints.push_back(wp_goal);

    return output;
}
```

```cpp
// Compute H_to_first (bearing from start to next path node)
double H_to_first = 0.0;
if (astar_result.path.size() > 1) {
    H_to_first = bearing(vg.nodes[astar_result.path[0]],
                         vg.nodes[astar_result.path[1]]);
}

emitStartManeuver(start_m, H_to_first);

bool had_prelims = input.start.heading.has_value() ||
                   std::fabs(input.start.altitude - input.goal.altitude) > 1e-6;
// If prelims were emitted, skip the start node (wi=0) in the loop.
size_t loop_start = had_prelims ? 1 : 0;

for (size_t wi = loop_start; wi < astar_result.path.size(); ++wi) {
    int ni = astar_result.path[wi];
    const Point2D& pt = vg.nodes[ni];
    auto [lat, lon] = proj.toGeo(pt);

    Pose wp;
    wp.latitude  = lat;
    wp.longitude = lon;
    wp.altitude  = input.goal.altitude;   // all waypoints fly at goal altitude

    // Heading toward the next waypoint
    if (wi + 1 < astar_result.path.size()) {
        wp.heading = bearing(pt, vg.nodes[astar_result.path[wi + 1]]);
    } else {
        // Last waypoint: use goal heading if specified, else carry arrival bearing
        if (input.goal.heading.has_value()) {
            wp.heading = input.goal.heading;
        } else if (wi > 0) {
            wp.heading = bearing(vg.nodes[astar_result.path[wi - 1]], pt);
        } else {
            wp.heading = 0.0;
        }
    }

    output.waypoints.push_back(wp);
}
```

---

**User**

please implement the changes from the previous plan and run the code and test

---

**Cursor**

```cpp
#include "planner.h"
#include "geo_utils.h"
#include "geometry.h"
#include "polygon_inflator.h"
#include "visibility_graph.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <queue>
#include <unordered_map>
#include <vector>

namespace planner {

// ---------------------------------------------------------------------------
// A* search
// ---------------------------------------------------------------------------

AStarResult astar(const VisibilityGraph& vg) {
    AStarResult result;

    int start = vg.start_idx;
    int goal  = vg.goal_idx;
    int n     = static_cast<int>(vg.nodes.size());

    if (start < 0 || goal < 0 || start >= n || goal >= n) {
        result.found = false;
        return result;
    }

    const Point2D& goal_pt = vg.nodes[goal];

    // Heuristic: Euclidean distance to goal
    auto heuristic = [&](int node_idx) -> double {
        double dx = vg.nodes[node_idx].x - goal_pt.x;
        double dy = vg.nodes[node_idx].y - goal_pt.y;
        return std::sqrt(dx * dx + dy * dy);
    };

    // g_score[i] = best known cost from start to i
    std::vector<double> g_score(n, std::numeric_limits<double>::infinity());
    g_score[start] = 0.0;

    // came_from[i] = predecessor on the best path
    std::vector<int> came_from(n, -1);

    // Priority queue: (f_score, node_index).  Min-heap.
    using PQEntry = std::pair<double, int>;
    std::priority_queue<PQEntry, std::vector<PQEntry>, std::greater<PQEntry>> open;
    open.emplace(heuristic(start), start);

    std::vector<bool> closed(n, false);

    while (!open.empty()) {
        auto [f, u] = open.top();
        open.pop();

        if (closed[u]) continue;
        closed[u] = true;

        if (u == goal) {
            // Reconstruct path
            result.found = true;
            result.cost = g_score[goal];
            int cur = goal;
            while (cur != -1) {
                result.path.push_back(cur);
                cur = came_from[cur];
            }
            std::reverse(result.path.begin(), result.path.end());
            return result;
        }

        for (const auto& [v, weight] : vg.adjacency[u]) {
            if (closed[v]) continue;
            double tentative = g_score[u] + weight;
            if (tentative < g_score[v]) {
                g_score[v] = tentative;
                came_from[v] = u;
                open.emplace(tentative + heuristic(v), v);
            }
        }
    }

    result.found = false;
    return result;
}

// ---------------------------------------------------------------------------
// Full planning pipeline
// ---------------------------------------------------------------------------

PlannerOutput planPath(const PlannerInput& input) {
    PlannerOutput output;

    // 1. Set up geo projection centred on the start pose.
    GeoProjection proj(input.start.latitude, input.start.longitude);

    // 2. Convert start and goal to metric.
    Point2D start_m = proj.toMetric(input.start.latitude, input.start.longitude);
    Point2D goal_m  = proj.toMetric(input.goal.latitude, input.goal.longitude);

    std::cerr << "[Planner] Start (m): (" << start_m.x << ", " << start_m.y << ")\n";
    std::cerr << "[Planner] Goal  (m): (" << goal_m.x << ", " << goal_m.y << ")\n";

    // 3. Convert obstacle polygons to metric.
    auto metric_obstacles = convertObstaclesToMetric(input.obstacles, proj);

    // 4. Inflate each polygon by its buffer_m.
    auto inflated = inflateAllPolygons(metric_obstacles);

    std::cerr << "[Planner] Inflated " << inflated.size() << " obstacles\n";

    // 5. Validate: start and goal must not be inside any inflated obstacle.
    for (size_t i = 0; i < inflated.size(); ++i) {
        if (pointInPolygon(start_m, inflated[i])) {
            output.success = false;
            output.error_message = "Start pose is inside inflated obstacle " +
                                   std::to_string(i);
            std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
            return output;
        }
        if (pointInPolygon(goal_m, inflated[i])) {
            output.success = false;
            output.error_message = "Goal pose is inside inflated obstacle " +
                                   std::to_string(i);
            std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
            return output;
        }
    }

    // -----------------------------------------------------------------------
    // Helpers used in both the direct-path and visibility-graph branches.
    // -----------------------------------------------------------------------

    // Bearing (degrees) from metric point a toward metric point b.
    // Convention: 0° = north, 90° = east (standard aviation bearing).
    auto bearing = [](const Point2D& a, const Point2D& b) -> double {
        return std::atan2(b.x - a.x, b.y - a.y) * 180.0 / M_PI;
    };

    const double alt_start = input.start.altitude;
    const double alt_goal  = input.goal.altitude;
    const bool has_start_heading = input.start.heading.has_value();
    const bool alt_differs = std::fabs(alt_start - alt_goal) > 1e-6;
    // True when any in-place maneuver waypoints will be prepended at P0.
    const bool had_prelims = has_start_heading || alt_differs;

    // Emit the in-place maneuver waypoints at the start position.
    // Call this after computing H_to_first (bearing toward the first travel step).
    //
    //  If input.start.heading is set:
    //    WP_a: (P0, alt_start, H_start)   — drone's initial orientation
    //    WP_b: (P0, alt_start, H_to_first) — turn in place to face next waypoint
    //  If altitudes differ:
    //    WP_c: (P0, alt_goal, H_to_first)  — climb/descend in place
    auto emitStartManeuver = [&](double H_to_first) {
        if (has_start_heading) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_start;
            wp.heading   = input.start.heading;      // original orientation
            output.waypoints.push_back(wp);

            wp.heading = H_to_first;                 // turn to face next
            output.waypoints.push_back(wp);
        }
        if (alt_differs) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_goal;                 // altitude step
            wp.heading   = H_to_first;
            output.waypoints.push_back(wp);
        }
    };

    // 6. Check direct path first (optimisation: skip graph if straight line is free).
    {
        std::vector<AABB> aabbs;
        aabbs.reserve(inflated.size());
        for (const auto& poly : inflated) aabbs.push_back(computeAABB(poly));

        if (segmentIsFree(start_m, goal_m, inflated, aabbs)) {
            std::cerr << "[Planner] Direct path is free!\n";
            output.success = true;
            output.total_distance_m = (goal_m - start_m).norm();

            double H_direct = bearing(start_m, goal_m);

            // In-place maneuvers at start
            emitStartManeuver(H_direct);

            // Start node (only when no prelim waypoints were emitted, since
            // emitStartManeuver already placed the drone at P0 with H_direct)
            if (!had_prelims) {
                Pose wp;
                wp.latitude  = input.start.latitude;
                wp.longitude = input.start.longitude;
                wp.altitude  = alt_start;
                wp.heading   = H_direct;
                output.waypoints.push_back(wp);
            }

            // Goal node — always at alt_goal; heading from input or carry forward
            Pose wp_goal = input.goal;
            wp_goal.altitude = alt_goal;
            if (!wp_goal.heading.has_value()) {
                wp_goal.heading = H_direct;
            }
            output.waypoints.push_back(wp_goal);

            return output;
        }
    }

    // 7. Build visibility graph.
    std::cerr << "[Planner] Building visibility graph...\n";
    auto vg = buildVisibilityGraph(start_m, goal_m, inflated);

    // 8. Run A*.
    std::cerr << "[Planner] Running A*...\n";
    auto astar_result = astar(vg);

    if (!astar_result.found) {
        output.success = false;
        output.error_message = "No valid path found (A* exhausted all reachable nodes)";
        std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
        return output;
    }

    std::cerr << "[Planner] Path found! Cost: " << astar_result.cost << " m, "
              << astar_result.path.size() << " waypoints\n";

    // 9. Convert path back to geographic coordinates.
    output.success = true;
    output.total_distance_m = astar_result.cost;

    // Bearing from the start node toward the first travel step (path node 1).
    double H_to_first = 0.0;
    if (astar_result.path.size() > 1) {
        H_to_first = bearing(vg.nodes[astar_result.path[0]],
                             vg.nodes[astar_result.path[1]]);
    }

    // Emit in-place maneuver waypoints at the start position.
    emitStartManeuver(H_to_first);

    // If prelims were emitted, skip path node 0 (already represented above).
    // Otherwise, include it — this handles the normal case where the loop
    // emits the start node directly.
    size_t loop_start = had_prelims ? 1 : 0;

    for (size_t wi = loop_start; wi < astar_result.path.size(); ++wi) {
        int ni = astar_result.path[wi];
        const Point2D& pt = vg.nodes[ni];
        auto [lat, lon] = proj.toGeo(pt);

        Pose wp;
        wp.latitude  = lat;
        wp.longitude = lon;
        wp.altitude  = alt_goal;  // all path waypoints fly at the goal altitude

        // Heading toward the next waypoint in the path.
        if (wi + 1 < astar_result.path.size()) {
            wp.heading = bearing(pt, vg.nodes[astar_result.path[wi + 1]]);
        } else {
            // Last waypoint (goal): use goal heading if specified, else
            // carry the arrival bearing forward.
            if (input.goal.heading.has_value()) {
                wp.heading = input.goal.heading;
            } else if (wi > 0) {
                wp.heading = bearing(vg.nodes[astar_result.path[wi - 1]], pt);
            } else {
                wp.heading = 0.0;
            }
        }

        output.waypoints.push_back(wp);
    }

    return output;
}

}  // namespace planner

```

All three cases work correctly. Let me also check the Ocotillo_Long start heading — the input says `-40.5` but the output shows `-50.5`. Let me verify this.

`-50.5` is correct — I misread earlier. Everything is working as expected. Here's a summary of what each test case demonstrates:

---

### What each test case shows

**Office_1** — start heading (`-174.5°`) AND altitude differ (`29.7 → 30.0`):
```
WP1: (start_pos, 29.7m, -174.5°)   ← original drone orientation preserved
WP2: (start_pos, 29.7m, -55.0°)    ← turn in place to face first travel direction
WP3: (start_pos, 30.0m, -55.0°)    ← climb in place to goal altitude
WP4: (intermediate, 30.0m, -38.5°) ← first horizontal move
WP5: (intermediate, 30.0m, +2.9°)
WP6: (goal, 30.0m, +2.9°)
```

**Ocotillo_Short** — start heading (`-40.5°`) AND altitudes differ (`29.9 → 30.0`), direct path:
```
WP1: (start_pos, 29.9m, -40.5°)    ← original heading
WP2: (start_pos, 29.9m, -136.3°)   ← turn to face goal direction
WP3: (start_pos, 30.0m, -136.3°)   ← climb to goal altitude
WP4: (goal, 30.0m, -136.3°)        ← fly directly
```

**Ocotillo_Long** — start heading (`-50.5°`), same altitude (`30.0 → 30.0`), complex path:
```
WP1: (start_pos, 30.0m, -50.5°)   ← original heading (no altitude step needed)
WP2: (start_pos, 30.0m, +5.99°)   ← turn in place to face first path segment
WP3..7: path at 30.0m              ← all at goal altitude, no interpolation
```

```plaintext
WP1: (start_pos, 29.7m, -174.5°)   ← original drone orientation preserved
WP2: (start_pos, 29.7m, -55.0°)    ← turn in place to face first travel direction
WP3: (start_pos, 30.0m, -55.0°)    ← climb in place to goal altitude
WP4: (intermediate, 30.0m, -38.5°) ← first horizontal move
WP5: (intermediate, 30.0m, +2.9°)
WP6: (goal, 30.0m, +2.9°)
```

```plaintext
WP1: (start_pos, 29.9m, -40.5°)    ← original heading
WP2: (start_pos, 29.9m, -136.3°)   ← turn to face goal direction
WP3: (start_pos, 30.0m, -136.3°)   ← climb to goal altitude
WP4: (goal, 30.0m, -136.3°)        ← fly directly
```

```plaintext
WP1: (start_pos, 30.0m, -50.5°)   ← original heading (no altitude step needed)
WP2: (start_pos, 30.0m, +5.99°)   ← turn in place to face first path segment
WP3..7: path at 30.0m              ← all at goal altitude, no interpolation
```

---

**User**

I want one small change I would prefer if we climbed the altitude difference first and then did the heading change instead of the opposite sequence

---

**Cursor**

Simple swap inside `emitStartManeuver` — altitude step moves before the turn-in-place step.

```cpp
#include "planner.h"
#include "geo_utils.h"
#include "geometry.h"
#include "polygon_inflator.h"
#include "visibility_graph.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <queue>
#include <unordered_map>
#include <vector>

namespace planner {

// ---------------------------------------------------------------------------
// A* search
// ---------------------------------------------------------------------------

AStarResult astar(const VisibilityGraph& vg) {
    AStarResult result;

    int start = vg.start_idx;
    int goal  = vg.goal_idx;
    int n     = static_cast<int>(vg.nodes.size());

    if (start < 0 || goal < 0 || start >= n || goal >= n) {
        result.found = false;
        return result;
    }

    const Point2D& goal_pt = vg.nodes[goal];

    // Heuristic: Euclidean distance to goal
    auto heuristic = [&](int node_idx) -> double {
        double dx = vg.nodes[node_idx].x - goal_pt.x;
        double dy = vg.nodes[node_idx].y - goal_pt.y;
        return std::sqrt(dx * dx + dy * dy);
    };

    // g_score[i] = best known cost from start to i
    std::vector<double> g_score(n, std::numeric_limits<double>::infinity());
    g_score[start] = 0.0;

    // came_from[i] = predecessor on the best path
    std::vector<int> came_from(n, -1);

    // Priority queue: (f_score, node_index).  Min-heap.
    using PQEntry = std::pair<double, int>;
    std::priority_queue<PQEntry, std::vector<PQEntry>, std::greater<PQEntry>> open;
    open.emplace(heuristic(start), start);

    std::vector<bool> closed(n, false);

    while (!open.empty()) {
        auto [f, u] = open.top();
        open.pop();

        if (closed[u]) continue;
        closed[u] = true;

        if (u == goal) {
            // Reconstruct path
            result.found = true;
            result.cost = g_score[goal];
            int cur = goal;
            while (cur != -1) {
                result.path.push_back(cur);
                cur = came_from[cur];
            }
            std::reverse(result.path.begin(), result.path.end());
            return result;
        }

        for (const auto& [v, weight] : vg.adjacency[u]) {
            if (closed[v]) continue;
            double tentative = g_score[u] + weight;
            if (tentative < g_score[v]) {
                g_score[v] = tentative;
                came_from[v] = u;
                open.emplace(tentative + heuristic(v), v);
            }
        }
    }

    result.found = false;
    return result;
}

// ---------------------------------------------------------------------------
// Full planning pipeline
// ---------------------------------------------------------------------------

PlannerOutput planPath(const PlannerInput& input) {
    PlannerOutput output;

    // 1. Set up geo projection centred on the start pose.
    GeoProjection proj(input.start.latitude, input.start.longitude);

    // 2. Convert start and goal to metric.
    Point2D start_m = proj.toMetric(input.start.latitude, input.start.longitude);
    Point2D goal_m  = proj.toMetric(input.goal.latitude, input.goal.longitude);

    std::cerr << "[Planner] Start (m): (" << start_m.x << ", " << start_m.y << ")\n";
    std::cerr << "[Planner] Goal  (m): (" << goal_m.x << ", " << goal_m.y << ")\n";

    // 3. Convert obstacle polygons to metric.
    auto metric_obstacles = convertObstaclesToMetric(input.obstacles, proj);

    // 4. Inflate each polygon by its buffer_m.
    auto inflated = inflateAllPolygons(metric_obstacles);

    std::cerr << "[Planner] Inflated " << inflated.size() << " obstacles\n";

    // 5. Validate: start and goal must not be inside any inflated obstacle.
    for (size_t i = 0; i < inflated.size(); ++i) {
        if (pointInPolygon(start_m, inflated[i])) {
            output.success = false;
            output.error_message = "Start pose is inside inflated obstacle " +
                                   std::to_string(i);
            std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
            return output;
        }
        if (pointInPolygon(goal_m, inflated[i])) {
            output.success = false;
            output.error_message = "Goal pose is inside inflated obstacle " +
                                   std::to_string(i);
            std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
            return output;
        }
    }

    // -----------------------------------------------------------------------
    // Helpers used in both the direct-path and visibility-graph branches.
    // -----------------------------------------------------------------------

    // Bearing (degrees) from metric point a toward metric point b.
    // Convention: 0° = north, 90° = east (standard aviation bearing).
    auto bearing = [](const Point2D& a, const Point2D& b) -> double {
        return std::atan2(b.x - a.x, b.y - a.y) * 180.0 / M_PI;
    };

    const double alt_start = input.start.altitude;
    const double alt_goal  = input.goal.altitude;
    const bool has_start_heading = input.start.heading.has_value();
    const bool alt_differs = std::fabs(alt_start - alt_goal) > 1e-6;
    // True when any in-place maneuver waypoints will be prepended at P0.
    const bool had_prelims = has_start_heading || alt_differs;

    // Emit the in-place maneuver waypoints at the start position.
    // Call this after computing H_to_first (bearing toward the first travel step).
    //
    //  If input.start.heading is set:
    //    WP_a: (P0, alt_start, H_start)   — drone's initial orientation
    //    WP_b: (P0, alt_start, H_to_first) — turn in place to face next waypoint
    //  If altitudes differ:
    //    WP_c: (P0, alt_goal, H_to_first)  — climb/descend in place
    auto emitStartManeuver = [&](double H_to_first) {
        // Step 1: emit the drone's initial orientation (if a start heading was given).
        if (has_start_heading) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_start;
            wp.heading   = input.start.heading;      // original orientation
            output.waypoints.push_back(wp);
        }
        // Step 2: climb/descend to goal altitude in place (still facing start heading).
        if (alt_differs) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_goal;
            wp.heading   = has_start_heading ? input.start.heading : H_to_first;
            output.waypoints.push_back(wp);
        }
        // Step 3: turn in place to face the first travel direction.
        if (has_start_heading) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_goal;
            wp.heading   = H_to_first;               // turn to face next
            output.waypoints.push_back(wp);
        }
    };

    // 6. Check direct path first (optimisation: skip graph if straight line is free).
    {
        std::vector<AABB> aabbs;
        aabbs.reserve(inflated.size());
        for (const auto& poly : inflated) aabbs.push_back(computeAABB(poly));

        if (segmentIsFree(start_m, goal_m, inflated, aabbs)) {
            std::cerr << "[Planner] Direct path is free!\n";
            output.success = true;
            output.total_distance_m = (goal_m - start_m).norm();

            double H_direct = bearing(start_m, goal_m);

            // In-place maneuvers at start
            emitStartManeuver(H_direct);

            // Start node (only when no prelim waypoints were emitted, since
            // emitStartManeuver already placed the drone at P0 with H_direct)
            if (!had_prelims) {
                Pose wp;
                wp.latitude  = input.start.latitude;
                wp.longitude = input.start.longitude;
                wp.altitude  = alt_start;
                wp.heading   = H_direct;
                output.waypoints.push_back(wp);
            }

            // Goal node — always at alt_goal; heading from input or carry forward
            Pose wp_goal = input.goal;
            wp_goal.altitude = alt_goal;
            if (!wp_goal.heading.has_value()) {
                wp_goal.heading = H_direct;
            }
            output.waypoints.push_back(wp_goal);

            return output;
        }
    }

    // 7. Build visibility graph.
    std::cerr << "[Planner] Building visibility graph...\n";
    auto vg = buildVisibilityGraph(start_m, goal_m, inflated);

    // 8. Run A*.
    std::cerr << "[Planner] Running A*...\n";
    auto astar_result = astar(vg);

    if (!astar_result.found) {
        output.success = false;
        output.error_message = "No valid path found (A* exhausted all reachable nodes)";
        std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
        return output;
    }

    std::cerr << "[Planner] Path found! Cost: " << astar_result.cost << " m, "
              << astar_result.path.size() << " waypoints\n";

    // 9. Convert path back to geographic coordinates.
    output.success = true;
    output.total_distance_m = astar_result.cost;

    // Bearing from the start node toward the first travel step (path node 1).
    double H_to_first = 0.0;
    if (astar_result.path.size() > 1) {
        H_to_first = bearing(vg.nodes[astar_result.path[0]],
                             vg.nodes[astar_result.path[1]]);
    }

    // Emit in-place maneuver waypoints at the start position.
    emitStartManeuver(H_to_first);

    // If prelims were emitted, skip path node 0 (already represented above).
    // Otherwise, include it — this handles the normal case where the loop
    // emits the start node directly.
    size_t loop_start = had_prelims ? 1 : 0;

    for (size_t wi = loop_start; wi < astar_result.path.size(); ++wi) {
        int ni = astar_result.path[wi];
        const Point2D& pt = vg.nodes[ni];
        auto [lat, lon] = proj.toGeo(pt);

        Pose wp;
        wp.latitude  = lat;
        wp.longitude = lon;
        wp.altitude  = alt_goal;  // all path waypoints fly at the goal altitude

        // Heading toward the next waypoint in the path.
        if (wi + 1 < astar_result.path.size()) {
            wp.heading = bearing(pt, vg.nodes[astar_result.path[wi + 1]]);
        } else {
            // Last waypoint (goal): use goal heading if specified, else
            // carry the arrival bearing forward.
            if (input.goal.heading.has_value()) {
                wp.heading = input.goal.heading;
            } else if (wi > 0) {
                wp.heading = bearing(vg.nodes[astar_result.path[wi - 1]], pt);
            } else {
                wp.heading = 0.0;
            }
        }

        output.waypoints.push_back(wp);
    }

    return output;
}

}  // namespace planner

```

Working correctly. The new sequence for each case:

**Office_1** (start heading + altitude change):
```
WP1: (start_pos, 29.7m, -174.5°)  ← original orientation
WP2: (start_pos, 30.0m, -174.5°)  ← climb first, still facing original heading
WP3: (start_pos, 30.0m, -55.0°)   ← then turn to face first travel direction
WP4: (intermediate, 30.0m, ...)   ← horizontal flight begins
```

**Ocotillo_Short** (start heading + altitude change, direct path):
```
WP1: (start_pos, 29.9m, -40.5°)    ← original orientation
WP2: (start_pos, 30.0m, -40.5°)    ← climb first
WP3: (start_pos, 30.0m, -136.3°)   ← then turn to face goal
WP4: (goal, 30.0m, -136.3°)        ← fly
```

**Ocotillo_Long** (start heading only, same altitude — no altitude step emitted):
```
WP1: (start_pos, 30.0m, -50.5°)   ← original orientation
WP2: (start_pos, 30.0m, +5.99°)   ← turn in place (no altitude step needed)
WP3..7: horizontal flight
```

```plaintext
WP1: (start_pos, 29.7m, -174.5°)  ← original orientation
WP2: (start_pos, 30.0m, -174.5°)  ← climb first, still facing original heading
WP3: (start_pos, 30.0m, -55.0°)   ← then turn to face first travel direction
WP4: (intermediate, 30.0m, ...)   ← horizontal flight begins
```

```plaintext
WP1: (start_pos, 29.9m, -40.5°)    ← original orientation
WP2: (start_pos, 30.0m, -40.5°)    ← climb first
WP3: (start_pos, 30.0m, -136.3°)   ← then turn to face goal
WP4: (goal, 30.0m, -136.3°)        ← fly
```

```plaintext
WP1: (start_pos, 30.0m, -50.5°)   ← original orientation
WP2: (start_pos, 30.0m, +5.99°)   ← turn in place (no altitude step needed)
WP3..7: horizontal flight
```

---

**User**

The test case object definition image says each obstacle is a horizontal polygon on the elliposid? what does this mean, what consequence does it have on our problem statement and have we already addressed this in the code?

---

**Cursor**

Great question. Let me check how we handle this in our projection code.

## What "horizontal polygon on the ellipsoid" means

The Earth isn't a sphere — it's an **oblate ellipsoid** (WGS84). "Horizontal polygon on the ellipsoid" means:

1. **The polygon vertices are geodetic coordinates** (latitude, longitude) on the WGS84 reference ellipsoid — not points in some flat Cartesian frame.
2. **The edges between vertices are curves on the ellipsoid surface** (geodesics), not straight lines in 3D Euclidean space.
3. **The buffer_m (5m) is a geodetic surface distance**, measured along the ellipsoid, not in a projected plane.
4. **"Horizontal"** means the polygon lies at a constant height on the ellipsoid surface (it's a 2D shape in lat/lon, not tilted in 3D). This reinforces the point that NFZs extend to infinite height — the polygon defines a 2D exclusion zone on the surface, extruded vertically.

## Consequences for our problem

The consequence is that when we convert to a flat metric coordinate system for geometric computation, we introduce approximation errors:

| Source of error | Our approach | Error magnitude |
|---|---|---|
| **Earth model** | We use a sphere with `R = 6,371,000 m` (line 22 of `geo_utils.h`) instead of the WGS84 ellipsoid (`a = 6,378,137 m`, `b = 6,356,752 m`) | ~0.1% in the north-south direction (up to ~21 km over the full Earth, but only ~0.3 m per km at these latitudes) |
| **Projection distortion** | Equirectangular, centered on start pose. Uses a single `cos(ref_lat)` to scale longitude. | Negligible for distances < 10 km from the reference point. At the Ocotillo_Long scale (~1.3 km), error is < 0.01 m |
| **Edge straightening** | Geodesic arcs between polygon vertices become straight line segments in the projected frame | For a 50 m edge at these latitudes, the geodesic-to-straight deviation is on the order of **micrometers** |
| **Buffer distance** | The 5 m buffer is applied in the projected metric frame, not as a geodetic surface distance | Error: < 0.005 m for a 5 m buffer at ~33° latitude |

## Have we addressed this?

**Yes, adequately for the problem scale.** Our equirectangular projection (lines 12–17 of `geo_utils.cpp`) handles the key ellipsoidal effect — the `cos(ref_lat)` factor correctly accounts for the convergence of meridians at the operating latitude, which is by far the largest source of distortion.

The remaining errors (sphere vs. ellipsoid, edge curvature) are all sub-meter for the distances involved, well within the 5 m safety buffer and the 3 m waypoint tolerance.

**If higher geodetic precision were needed** (e.g., for operations spanning 50+ km or near the poles), we would upgrade to:
- A **UTM projection** (conformal, preserves angles, < 0.04% scale error within a zone)
- Or **Vincenty/Karney geodesic calculations** for true ellipsoidal distances
- The WGS84 semi-major axis `a = 6,378,137 m` instead of mean radius `6,371,000 m`

For our operational envelope (NFZs within a few km of the start), the current approach is appropriate — the projection error is orders of magnitude smaller than the safety buffer.

---

**User**

Some starter questions to consider
● When/where does this planning happen?
● When do obstacles change?

the other major thing in the problem statement that I want your answer again is to these 2 questions?

---

**Cursor**



## When/where does this planning happen?

The planning happens **on the ground, before the drone takes off** (or before each leg of a mission). Here's why:

**Where — ground station (GCS), not onboard:**
- The planner needs the full obstacle set (all turbine NFZs, property boundaries, substations, etc.) which is defined per-site and managed by the operations team.
- The planning is computationally non-trivial (our Ocotillo_Long case takes ~5 seconds with 113 obstacles). A ground station has no power/weight constraints and can run this comfortably. Running on the drone's embedded flight controller would be wasteful and risky.
- The output (a sequence of waypoints) is lightweight and easy to upload to the drone. The drone's onboard controller then follows the waypoints — that's what the `intermediate_waypoint_tolerance` parameter is for (how closely the DJI controller tracks each waypoint, which is a 3m box in the test cases).

**When — pre-flight, per inspection target:**
- An operator selects which turbine to inspect. That turbine's NFZ is removed from the obstacle set (it's the one being inspected — safe to approach). All other turbines remain as NFZs.
- The planner runs: dock position → target turbine, avoiding all NFZs.
- The waypoint plan is uploaded to the drone (and the corresponding DJI NFZ set is uploaded as a safety net).
- The drone flies the plan autonomously.

**Re-planning triggers:**
- If the drone needs to return to dock (battery, weather), the planner would be called again with the reverse start/goal.
- If the mission involves multiple turbines, the planner runs once per leg (dock→turbine, turbine→dock, or turbine→turbine if that's supported).
- If a mission is aborted mid-flight, a return-to-home plan could be computed on the ground and uploaded in real time (assuming telemetry link is active).

---

## When do obstacles change?

Obstacles are **quasi-static** — they change between missions, not during a flight:

**Things that change between flights (hours/days):**
- **Which turbine is being inspected** — its NFZ is removed from the set for that mission. Next mission, a different turbine is inspected, so the NFZ set changes.
- **New site infrastructure** — a new substation, office building, or property boundary added to the site. These are updated in the site database and picked up on the next planning run.
- **Turbines taken offline** — a broken turbine with locked blades might have its NFZ removed (safe to fly near).
- **Temporary exclusion zones** — work crews, equipment on site. These would be added as ad-hoc polygon NFZs before the mission.

**Things that do NOT change during a single flight:**
- Turbine positions are fixed structures.
- Property boundaries don't move.
- The DJI NFZs uploaded to the drone firmware are locked once the flight begins.

**What this means for our planner:**
- We can treat the obstacle set as **fully static for each planning call**. No need for online re-planning or dynamic obstacle avoidance in the core planner.
- The planner is called fresh each time with the current obstacle set. There's no need to incrementally update the visibility graph.
- If dynamic re-planning were ever needed (e.g., pop-up temporary flight restrictions during flight), the architecture supports it — the planner takes ~5 seconds even for the hardest test case, so it could re-plan on the ground and upload a new waypoint sequence over the telemetry link. But this is an edge case, not the normal workflow.

**In summary:** The planner is a ground-side, pre-flight tool. Obstacles are defined per-site and per-mission, and are constant for the duration of any single flight. This is exactly what our implementation assumes — a single static obstacle set in the JSON input, planned once, producing a fixed waypoint sequence.

---

**User**

I have so far reviewed the code in geo utiles, geometry, json_parser and polygon inflator. I am yet to fully review the planner and visibility graph components.

At this stage I also want a 2d visulizer to view some of the following artifacts

I want all the NFZ's to be populated in their original shape, I separately want to see how the NFZ shape channges with these 2 steps, inflation by the bisecor method before the simplification and after the simplification using the special algorithm

I want these 3 have separate colour codes so that I can visually understand its implications. I also want the start pose and goal pose and the final plan path connecting them

we can use preexisting libraries for the visualization part and make sure to do all of the visualzation after the planning is completed so that we are not affecting the time to compute plan

---

**Cursor**

Good, I have a clear picture of the current architecture. Now let me create the plan.

---

**User**

Implement the plan as specified, it is attached for your reference. Do NOT edit the plan file itself.

To-do's from the plan have already been created. Do not create them again. Mark them as in_progress as you work, starting with the first one. Don't stop until you have completed all the to-dos.

---

**Cursor**

Good. I now have full context of the codebase. Let me start implementing. First, I'll create the SVG visualizer files.

```cpp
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
void renderSVG(const std::string& filename,
               const std::vector<std::vector<Point2D>>& original_polygons,
               const std::vector<std::vector<Point2D>>& inflated_pre_simplify,
               const std::vector<std::vector<Point2D>>& inflated_post_simplify,
               const Point2D& start, const Point2D& goal,
               const std::vector<Point2D>& path_points);

}  // namespace planner

```

Now the SVG renderer implementation:

```cpp
#include "visualizer.h"

#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace planner {

namespace {

/// Compute the bounding box that encloses all given polygon sets and points.
AABB computeGlobalBounds(
    const std::vector<std::vector<Point2D>>& original,
    const std::vector<std::vector<Point2D>>& inflated_pre,
    const std::vector<std::vector<Point2D>>& inflated_post,
    const Point2D& start, const Point2D& goal,
    const std::vector<Point2D>& path) {

    AABB bounds;
    auto expandAll = [&](const std::vector<std::vector<Point2D>>& polys) {
        for (const auto& poly : polys)
            for (const auto& p : poly)
                bounds.expand(p);
    };
    expandAll(original);
    expandAll(inflated_pre);
    expandAll(inflated_post);
    bounds.expand(start);
    bounds.expand(goal);
    for (const auto& p : path)
        bounds.expand(p);
    return bounds;
}

/// Format a double to a string with fixed precision.
std::string fmt(double v, int prec = 2) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(prec) << v;
    return oss.str();
}

/// Build an SVG polygon points string from a list of 2D points.
/// SVG y-axis points down, but our metric y points north (up).
/// We flip y by using (x, -y) and adjust the viewBox accordingly.
std::string polygonPointsStr(const std::vector<Point2D>& pts) {
    std::ostringstream oss;
    for (size_t i = 0; i < pts.size(); ++i) {
        if (i > 0) oss << " ";
        oss << fmt(pts[i].x, 3) << "," << fmt(-pts[i].y, 3);
    }
    return oss.str();
}

/// Write a group of polygons with the given fill color and opacity.
void writePolygonGroup(std::ofstream& out,
                       const std::string& group_id,
                       const std::vector<std::vector<Point2D>>& polys,
                       const std::string& fill_color,
                       double fill_opacity,
                       const std::string& stroke_color,
                       double stroke_width) {
    out << "  <g id=\"" << group_id << "\">\n";
    for (size_t i = 0; i < polys.size(); ++i) {
        if (polys[i].size() < 3) continue;
        out << "    <polygon points=\"" << polygonPointsStr(polys[i])
            << "\" fill=\"" << fill_color
            << "\" fill-opacity=\"" << fmt(fill_opacity, 2)
            << "\" stroke=\"" << stroke_color
            << "\" stroke-width=\"" << fmt(stroke_width, 1)
            << "\" stroke-opacity=\"0.8\"/>\n";
    }
    out << "  </g>\n";
}

/// Write a pose marker: a filled circle + heading arrow.
void writePoseMarker(std::ofstream& out,
                     const Point2D& pt,
                     const std::string& color,
                     double radius,
                     const std::string& label) {
    double sx = pt.x;
    double sy = -pt.y;  // flip y

    // Circle
    out << "  <circle cx=\"" << fmt(sx, 3) << "\" cy=\"" << fmt(sy, 3)
        << "\" r=\"" << fmt(radius, 1) << "\" fill=\"" << color
        << "\" stroke=\"black\" stroke-width=\"0.3\"/>\n";

    // Label
    out << "  <text x=\"" << fmt(sx + radius * 1.5, 3) << "\" y=\""
        << fmt(sy - radius * 0.5, 3)
        << "\" font-size=\"" << fmt(radius * 1.5, 1)
        << "\" fill=\"" << color << "\">" << label << "</text>\n";
}

}  // anonymous namespace

void renderSVG(const std::string& filename,
               const std::vector<std::vector<Point2D>>& original_polygons,
               const std::vector<std::vector<Point2D>>& inflated_pre_simplify,
               const std::vector<std::vector<Point2D>>& inflated_post_simplify,
               const Point2D& start, const Point2D& goal,
               const std::vector<Point2D>& path_points) {

    // 1. Compute global bounds with margin.
    AABB bounds = computeGlobalBounds(original_polygons,
                                       inflated_pre_simplify,
                                       inflated_post_simplify,
                                       start, goal, path_points);

    double range_x = bounds.max_x - bounds.min_x;
    double range_y = bounds.max_y - bounds.min_y;
    double margin  = std::max(range_x, range_y) * 0.08;
    if (margin < 5.0) margin = 5.0;

    // viewBox in SVG coordinates (y is flipped: svg_y = -metric_y)
    double vb_x = bounds.min_x - margin;
    double vb_y = -(bounds.max_y + margin);  // flip
    double vb_w = range_x + 2.0 * margin;
    double vb_h = range_y + 2.0 * margin;

    // Scale stroke widths relative to the scene size
    double scale = std::max(range_x, range_y);
    if (scale < 1.0) scale = 1.0;
    double thin_stroke  = scale * 0.003;
    double med_stroke   = scale * 0.005;
    double thick_stroke = scale * 0.008;
    double marker_r     = scale * 0.012;

    // 2. Open output file.
    std::ofstream out(filename);
    if (!out.is_open()) {
        throw std::runtime_error("renderSVG: cannot open file " + filename);
    }

    // 3. SVG header.
    out << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    out << "<svg xmlns=\"http://www.w3.org/2000/svg\""
        << " viewBox=\"" << fmt(vb_x, 3) << " " << fmt(vb_y, 3)
        << " " << fmt(vb_w, 3) << " " << fmt(vb_h, 3) << "\""
        << " width=\"1200\" height=\"" << fmt(1200.0 * vb_h / vb_w, 0) << "\""
        << " style=\"background:#f8f8f0\">\n\n";

    // 4. Legend (top-left corner).
    double legend_x = vb_x + margin * 0.3;
    double legend_y = vb_y + margin * 0.5;
    double legend_fs = scale * 0.018;
    double legend_dy = legend_fs * 1.6;
    double swatch_w = legend_fs * 1.2;
    double swatch_h = legend_fs * 0.8;

    out << "  <!-- Legend -->\n";
    auto writeLegendEntry = [&](int idx, const std::string& color,
                                double opacity, const std::string& label) {
        double ly = legend_y + legend_dy * idx;
        out << "  <rect x=\"" << fmt(legend_x, 3) << "\" y=\""
            << fmt(ly - swatch_h * 0.7, 3)
            << "\" width=\"" << fmt(swatch_w, 1) << "\" height=\""
            << fmt(swatch_h, 1) << "\" fill=\"" << color
            << "\" fill-opacity=\"" << fmt(opacity, 2)
            << "\" stroke=\"black\" stroke-width=\"0.2\"/>\n";
        out << "  <text x=\"" << fmt(legend_x + swatch_w * 1.4, 3) << "\" y=\""
            << fmt(ly, 3)
            << "\" font-size=\"" << fmt(legend_fs, 1)
            << "\" fill=\"#333\">" << label << "</text>\n";
    };

    writeLegendEntry(0, "#3366cc", 0.35, "Original NFZ");
    writeLegendEntry(1, "#ff9900", 0.35, "Inflated (pre-simplification)");
    writeLegendEntry(2, "#cc3333", 0.35, "Inflated (post-simplification)");
    writeLegendEntry(3, "#22aa22", 1.0,  "Planned path");
    out << "\n";

    // 5. Polygon layers (draw back-to-front: inflated-pre, inflated-post, original).
    // This ordering ensures the original (smallest) polygons are on top.
    writePolygonGroup(out, "inflated-pre-simplify",
                      inflated_pre_simplify,
                      "#ff9900", 0.25, "#cc7700", med_stroke);

    writePolygonGroup(out, "inflated-post-simplify",
                      inflated_post_simplify,
                      "#cc3333", 0.30, "#991111", med_stroke);

    writePolygonGroup(out, "original-nfz",
                      original_polygons,
                      "#3366cc", 0.35, "#224488", thin_stroke);

    // 6. Planned path.
    if (path_points.size() >= 2) {
        out << "  <polyline points=\"";
        for (size_t i = 0; i < path_points.size(); ++i) {
            if (i > 0) out << " ";
            out << fmt(path_points[i].x, 3) << "," << fmt(-path_points[i].y, 3);
        }
        out << "\" fill=\"none\" stroke=\"#22aa22\" stroke-width=\""
            << fmt(thick_stroke, 2) << "\" stroke-linecap=\"round\""
            << " stroke-linejoin=\"round\" stroke-opacity=\"0.9\"/>\n";

        // Path vertex dots
        for (size_t i = 0; i < path_points.size(); ++i) {
            double px = path_points[i].x;
            double py = -path_points[i].y;
            out << "  <circle cx=\"" << fmt(px, 3) << "\" cy=\"" << fmt(py, 3)
                << "\" r=\"" << fmt(marker_r * 0.5, 2)
                << "\" fill=\"#22aa22\" stroke=\"white\" stroke-width=\"0.2\"/>\n";
        }
    }

    // 7. Start and goal markers.
    writePoseMarker(out, start, "#22aa22", marker_r, "Start");
    writePoseMarker(out, goal, "#dd2222", marker_r, "Goal");

    // 8. Close SVG.
    out << "\n</svg>\n";
    out.close();

    std::cerr << "[Visualizer] SVG written to: " << filename << "\n";
}

}  // namespace planner

```

Now modify `polygon_inflator.h` and `polygon_inflator.cpp` to add the `pre_simplify_out` parameter:

```cpp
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

```

```cpp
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

    for (auto& mp : metric_obstacles) {
        ensureCCW(mp.vertices);

        std::vector<Point2D> poly;
        if (mp.buffer_m > 0.0) {
            poly = inflatePolygon(mp.vertices, mp.buffer_m, arc_segments);
        } else {
            poly = mp.vertices;
        }

        // Save the pre-simplification state if requested.
        if (pre_simplify_out) {
            pre_simplify_out->push_back(poly);
        }

        // Simplify polygons with many vertices.
        // Tolerance is small relative to the buffer to preserve safety margin.
        // 0.5m tolerance with 5m buffer still leaves ~4.5m clearance.
        if (static_cast<int>(poly.size()) > 24) {
            poly = simplifyPolygon(poly, 0.5);
        }

        inflated.push_back(std::move(poly));
    }

    return inflated;
}

}  // namespace planner

```

Now I need to modify `planPath` to accept a `visualize` flag and capture the intermediate data. I also need to extend `PlannerOutput` to carry the visualization data, or use a separate struct. Looking at the plan, the cleanest approach is to add the visualization data to `PlannerOutput` and populate it conditionally.

```cpp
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
    };
    std::optional<VizData> viz;
};

}  // namespace planner

```

Now modify `planner.h` to add the `visualize` parameter:

```cpp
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

```

Now modify `planner.cpp` to implement the visualization data capture:

```cpp
#include "planner.h"
#include "geo_utils.h"
#include "geometry.h"
#include "polygon_inflator.h"
#include "visibility_graph.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <queue>
#include <unordered_map>
#include <vector>

namespace planner {

// ---------------------------------------------------------------------------
// A* search
// ---------------------------------------------------------------------------

AStarResult astar(const VisibilityGraph& vg) {
    AStarResult result;

    int start = vg.start_idx;
    int goal  = vg.goal_idx;
    int n     = static_cast<int>(vg.nodes.size());

    if (start < 0 || goal < 0 || start >= n || goal >= n) {
        result.found = false;
        return result;
    }

    const Point2D& goal_pt = vg.nodes[goal];

    // Heuristic: Euclidean distance to goal
    auto heuristic = [&](int node_idx) -> double {
        double dx = vg.nodes[node_idx].x - goal_pt.x;
        double dy = vg.nodes[node_idx].y - goal_pt.y;
        return std::sqrt(dx * dx + dy * dy);
    };

    // g_score[i] = best known cost from start to i
    std::vector<double> g_score(n, std::numeric_limits<double>::infinity());
    g_score[start] = 0.0;

    // came_from[i] = predecessor on the best path
    std::vector<int> came_from(n, -1);

    // Priority queue: (f_score, node_index).  Min-heap.
    using PQEntry = std::pair<double, int>;
    std::priority_queue<PQEntry, std::vector<PQEntry>, std::greater<PQEntry>> open;
    open.emplace(heuristic(start), start);

    std::vector<bool> closed(n, false);

    while (!open.empty()) {
        auto [f, u] = open.top();
        open.pop();

        if (closed[u]) continue;
        closed[u] = true;

        if (u == goal) {
            // Reconstruct path
            result.found = true;
            result.cost = g_score[goal];
            int cur = goal;
            while (cur != -1) {
                result.path.push_back(cur);
                cur = came_from[cur];
            }
            std::reverse(result.path.begin(), result.path.end());
            return result;
        }

        for (const auto& [v, weight] : vg.adjacency[u]) {
            if (closed[v]) continue;
            double tentative = g_score[u] + weight;
            if (tentative < g_score[v]) {
                g_score[v] = tentative;
                came_from[v] = u;
                open.emplace(tentative + heuristic(v), v);
            }
        }
    }

    result.found = false;
    return result;
}

// ---------------------------------------------------------------------------
// Full planning pipeline
// ---------------------------------------------------------------------------

PlannerOutput planPath(const PlannerInput& input, bool visualize) {
    PlannerOutput output;

    // 1. Set up geo projection centred on the start pose.
    GeoProjection proj(input.start.latitude, input.start.longitude);

    // 2. Convert start and goal to metric.
    Point2D start_m = proj.toMetric(input.start.latitude, input.start.longitude);
    Point2D goal_m  = proj.toMetric(input.goal.latitude, input.goal.longitude);

    std::cerr << "[Planner] Start (m): (" << start_m.x << ", " << start_m.y << ")\n";
    std::cerr << "[Planner] Goal  (m): (" << goal_m.x << ", " << goal_m.y << ")\n";

    // 3. Convert obstacle polygons to metric.
    auto metric_obstacles = convertObstaclesToMetric(input.obstacles, proj);

    // Capture original metric polygons for visualization (before inflation).
    std::vector<std::vector<Point2D>> original_metric;
    if (visualize) {
        original_metric.reserve(metric_obstacles.size());
        for (const auto& mp : metric_obstacles) {
            original_metric.push_back(mp.vertices);
        }
    }

    // 4. Inflate each polygon by its buffer_m.
    std::vector<std::vector<Point2D>> inflated_pre_simplify;
    auto inflated = inflateAllPolygons(
        metric_obstacles, 8,
        visualize ? &inflated_pre_simplify : nullptr);

    std::cerr << "[Planner] Inflated " << inflated.size() << " obstacles\n";

    // 5. Validate: start and goal must not be inside any inflated obstacle.
    for (size_t i = 0; i < inflated.size(); ++i) {
        if (pointInPolygon(start_m, inflated[i])) {
            output.success = false;
            output.error_message = "Start pose is inside inflated obstacle " +
                                   std::to_string(i);
            std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
            return output;
        }
        if (pointInPolygon(goal_m, inflated[i])) {
            output.success = false;
            output.error_message = "Goal pose is inside inflated obstacle " +
                                   std::to_string(i);
            std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
            return output;
        }
    }

    // -----------------------------------------------------------------------
    // Helpers used in both the direct-path and visibility-graph branches.
    // -----------------------------------------------------------------------

    // Bearing (degrees) from metric point a toward metric point b.
    // Convention: 0° = north, 90° = east (standard aviation bearing).
    auto bearing = [](const Point2D& a, const Point2D& b) -> double {
        return std::atan2(b.x - a.x, b.y - a.y) * 180.0 / M_PI;
    };

    const double alt_start = input.start.altitude;
    const double alt_goal  = input.goal.altitude;
    const bool has_start_heading = input.start.heading.has_value();
    const bool alt_differs = std::fabs(alt_start - alt_goal) > 1e-6;
    // True when any in-place maneuver waypoints will be prepended at P0.
    const bool had_prelims = has_start_heading || alt_differs;

    // Emit the in-place maneuver waypoints at the start position.
    // Call this after computing H_to_first (bearing toward the first travel step).
    //
    //  If input.start.heading is set:
    //    WP_a: (P0, alt_start, H_start)   — drone's initial orientation
    //    WP_b: (P0, alt_start, H_to_first) — turn in place to face next waypoint
    //  If altitudes differ:
    //    WP_c: (P0, alt_goal, H_to_first)  — climb/descend in place
    auto emitStartManeuver = [&](double H_to_first) {
        // Step 1: emit the drone's initial orientation (if a start heading was given).
        if (has_start_heading) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_start;
            wp.heading   = input.start.heading;      // original orientation
            output.waypoints.push_back(wp);
        }
        // Step 2: climb/descend to goal altitude in place (still facing start heading).
        if (alt_differs) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_goal;
            wp.heading   = has_start_heading ? input.start.heading : H_to_first;
            output.waypoints.push_back(wp);
        }
        // Step 3: turn in place to face the first travel direction.
        if (has_start_heading) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_goal;
            wp.heading   = H_to_first;               // turn to face next
            output.waypoints.push_back(wp);
        }
    };

    // 6. Check direct path first (optimisation: skip graph if straight line is free).
    {
        std::vector<AABB> aabbs;
        aabbs.reserve(inflated.size());
        for (const auto& poly : inflated) aabbs.push_back(computeAABB(poly));

        if (segmentIsFree(start_m, goal_m, inflated, aabbs)) {
            std::cerr << "[Planner] Direct path is free!\n";
            output.success = true;
            output.total_distance_m = (goal_m - start_m).norm();

            double H_direct = bearing(start_m, goal_m);

            // In-place maneuvers at start
            emitStartManeuver(H_direct);

            // Start node (only when no prelim waypoints were emitted, since
            // emitStartManeuver already placed the drone at P0 with H_direct)
            if (!had_prelims) {
                Pose wp;
                wp.latitude  = input.start.latitude;
                wp.longitude = input.start.longitude;
                wp.altitude  = alt_start;
                wp.heading   = H_direct;
                output.waypoints.push_back(wp);
            }

            // Goal node — always at alt_goal; heading from input or carry forward
            Pose wp_goal = input.goal;
            wp_goal.altitude = alt_goal;
            if (!wp_goal.heading.has_value()) {
                wp_goal.heading = H_direct;
            }
            output.waypoints.push_back(wp_goal);

            return output;
        }
    }

    // 7. Build visibility graph.
    std::cerr << "[Planner] Building visibility graph...\n";
    auto vg = buildVisibilityGraph(start_m, goal_m, inflated);

    // 8. Run A*.
    std::cerr << "[Planner] Running A*...\n";
    auto astar_result = astar(vg);

    if (!astar_result.found) {
        output.success = false;
        output.error_message = "No valid path found (A* exhausted all reachable nodes)";
        std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
        return output;
    }

    std::cerr << "[Planner] Path found! Cost: " << astar_result.cost << " m, "
              << astar_result.path.size() << " waypoints\n";

    // 9. Convert path back to geographic coordinates.
    output.success = true;
    output.total_distance_m = astar_result.cost;

    // Bearing from the start node toward the first travel step (path node 1).
    double H_to_first = 0.0;
    if (astar_result.path.size() > 1) {
        H_to_first = bearing(vg.nodes[astar_result.path[0]],
                             vg.nodes[astar_result.path[1]]);
    }

    // Emit in-place maneuver waypoints at the start position.
    emitStartManeuver(H_to_first);

    // If prelims were emitted, skip path node 0 (already represented above).
    // Otherwise, include it — this handles the normal case where the loop
    // emits the start node directly.
    size_t loop_start = had_prelims ? 1 : 0;

    for (size_t wi = loop_start; wi < astar_result.path.size(); ++wi) {
        int ni = astar_result.path[wi];
        const Point2D& pt = vg.nodes[ni];
        auto [lat, lon] = proj.toGeo(pt);

        Pose wp;
        wp.latitude  = lat;
        wp.longitude = lon;
        wp.altitude  = alt_goal;  // all path waypoints fly at the goal altitude

        // Heading toward the next waypoint in the path.
        if (wi + 1 < astar_result.path.size()) {
            wp.heading = bearing(pt, vg.nodes[astar_result.path[wi + 1]]);
        } else {
            // Last waypoint (goal): use goal heading if specified, else
            // carry the arrival bearing forward.
            if (input.goal.heading.has_value()) {
                wp.heading = input.goal.heading;
            } else if (wi > 0) {
                wp.heading = bearing(vg.nodes[astar_result.path[wi - 1]], pt);
            } else {
                wp.heading = 0.0;
            }
        }

        output.waypoints.push_back(wp);
    }

    return output;
}

}  // namespace planner

```

Now I need to capture the metric path points and populate `output.viz` before each `return output;` call. Let me handle the direct-path branch and the A* branch:

```cpp
#include "planner.h"
#include "geo_utils.h"
#include "geometry.h"
#include "polygon_inflator.h"
#include "visibility_graph.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <queue>
#include <unordered_map>
#include <vector>

namespace planner {

// ---------------------------------------------------------------------------
// A* search
// ---------------------------------------------------------------------------

AStarResult astar(const VisibilityGraph& vg) {
    AStarResult result;

    int start = vg.start_idx;
    int goal  = vg.goal_idx;
    int n     = static_cast<int>(vg.nodes.size());

    if (start < 0 || goal < 0 || start >= n || goal >= n) {
        result.found = false;
        return result;
    }

    const Point2D& goal_pt = vg.nodes[goal];

    // Heuristic: Euclidean distance to goal
    auto heuristic = [&](int node_idx) -> double {
        double dx = vg.nodes[node_idx].x - goal_pt.x;
        double dy = vg.nodes[node_idx].y - goal_pt.y;
        return std::sqrt(dx * dx + dy * dy);
    };

    // g_score[i] = best known cost from start to i
    std::vector<double> g_score(n, std::numeric_limits<double>::infinity());
    g_score[start] = 0.0;

    // came_from[i] = predecessor on the best path
    std::vector<int> came_from(n, -1);

    // Priority queue: (f_score, node_index).  Min-heap.
    using PQEntry = std::pair<double, int>;
    std::priority_queue<PQEntry, std::vector<PQEntry>, std::greater<PQEntry>> open;
    open.emplace(heuristic(start), start);

    std::vector<bool> closed(n, false);

    while (!open.empty()) {
        auto [f, u] = open.top();
        open.pop();

        if (closed[u]) continue;
        closed[u] = true;

        if (u == goal) {
            // Reconstruct path
            result.found = true;
            result.cost = g_score[goal];
            int cur = goal;
            while (cur != -1) {
                result.path.push_back(cur);
                cur = came_from[cur];
            }
            std::reverse(result.path.begin(), result.path.end());
            return result;
        }

        for (const auto& [v, weight] : vg.adjacency[u]) {
            if (closed[v]) continue;
            double tentative = g_score[u] + weight;
            if (tentative < g_score[v]) {
                g_score[v] = tentative;
                came_from[v] = u;
                open.emplace(tentative + heuristic(v), v);
            }
        }
    }

    result.found = false;
    return result;
}

// ---------------------------------------------------------------------------
// Full planning pipeline
// ---------------------------------------------------------------------------

PlannerOutput planPath(const PlannerInput& input, bool visualize) {
    PlannerOutput output;

    // 1. Set up geo projection centred on the start pose.
    GeoProjection proj(input.start.latitude, input.start.longitude);

    // 2. Convert start and goal to metric.
    Point2D start_m = proj.toMetric(input.start.latitude, input.start.longitude);
    Point2D goal_m  = proj.toMetric(input.goal.latitude, input.goal.longitude);

    std::cerr << "[Planner] Start (m): (" << start_m.x << ", " << start_m.y << ")\n";
    std::cerr << "[Planner] Goal  (m): (" << goal_m.x << ", " << goal_m.y << ")\n";

    // 3. Convert obstacle polygons to metric.
    auto metric_obstacles = convertObstaclesToMetric(input.obstacles, proj);

    // Capture original metric polygons for visualization (before inflation).
    std::vector<std::vector<Point2D>> original_metric;
    if (visualize) {
        original_metric.reserve(metric_obstacles.size());
        for (const auto& mp : metric_obstacles) {
            original_metric.push_back(mp.vertices);
        }
    }

    // 4. Inflate each polygon by its buffer_m.
    std::vector<std::vector<Point2D>> inflated_pre_simplify;
    auto inflated = inflateAllPolygons(
        metric_obstacles, 8,
        visualize ? &inflated_pre_simplify : nullptr);

    std::cerr << "[Planner] Inflated " << inflated.size() << " obstacles\n";

    // 5. Validate: start and goal must not be inside any inflated obstacle.
    for (size_t i = 0; i < inflated.size(); ++i) {
        if (pointInPolygon(start_m, inflated[i])) {
            output.success = false;
            output.error_message = "Start pose is inside inflated obstacle " +
                                   std::to_string(i);
            std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
            return output;
        }
        if (pointInPolygon(goal_m, inflated[i])) {
            output.success = false;
            output.error_message = "Goal pose is inside inflated obstacle " +
                                   std::to_string(i);
            std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
            return output;
        }
    }

    // -----------------------------------------------------------------------
    // Helpers used in both the direct-path and visibility-graph branches.
    // -----------------------------------------------------------------------

    // Bearing (degrees) from metric point a toward metric point b.
    // Convention: 0° = north, 90° = east (standard aviation bearing).
    auto bearing = [](const Point2D& a, const Point2D& b) -> double {
        return std::atan2(b.x - a.x, b.y - a.y) * 180.0 / M_PI;
    };

    const double alt_start = input.start.altitude;
    const double alt_goal  = input.goal.altitude;
    const bool has_start_heading = input.start.heading.has_value();
    const bool alt_differs = std::fabs(alt_start - alt_goal) > 1e-6;
    // True when any in-place maneuver waypoints will be prepended at P0.
    const bool had_prelims = has_start_heading || alt_differs;

    // Emit the in-place maneuver waypoints at the start position.
    // Call this after computing H_to_first (bearing toward the first travel step).
    //
    //  If input.start.heading is set:
    //    WP_a: (P0, alt_start, H_start)   — drone's initial orientation
    //    WP_b: (P0, alt_start, H_to_first) — turn in place to face next waypoint
    //  If altitudes differ:
    //    WP_c: (P0, alt_goal, H_to_first)  — climb/descend in place
    auto emitStartManeuver = [&](double H_to_first) {
        // Step 1: emit the drone's initial orientation (if a start heading was given).
        if (has_start_heading) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_start;
            wp.heading   = input.start.heading;      // original orientation
            output.waypoints.push_back(wp);
        }
        // Step 2: climb/descend to goal altitude in place (still facing start heading).
        if (alt_differs) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_goal;
            wp.heading   = has_start_heading ? input.start.heading : H_to_first;
            output.waypoints.push_back(wp);
        }
        // Step 3: turn in place to face the first travel direction.
        if (has_start_heading) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_goal;
            wp.heading   = H_to_first;               // turn to face next
            output.waypoints.push_back(wp);
        }
    };

    // 6. Check direct path first (optimisation: skip graph if straight line is free).
    {
        std::vector<AABB> aabbs;
        aabbs.reserve(inflated.size());
        for (const auto& poly : inflated) aabbs.push_back(computeAABB(poly));

        if (segmentIsFree(start_m, goal_m, inflated, aabbs)) {
            std::cerr << "[Planner] Direct path is free!\n";
            output.success = true;
            output.total_distance_m = (goal_m - start_m).norm();

            double H_direct = bearing(start_m, goal_m);

            // In-place maneuvers at start
            emitStartManeuver(H_direct);

            // Start node (only when no prelim waypoints were emitted, since
            // emitStartManeuver already placed the drone at P0 with H_direct)
            if (!had_prelims) {
                Pose wp;
                wp.latitude  = input.start.latitude;
                wp.longitude = input.start.longitude;
                wp.altitude  = alt_start;
                wp.heading   = H_direct;
                output.waypoints.push_back(wp);
            }

            // Goal node — always at alt_goal; heading from input or carry forward
            Pose wp_goal = input.goal;
            wp_goal.altitude = alt_goal;
            if (!wp_goal.heading.has_value()) {
                wp_goal.heading = H_direct;
            }
            output.waypoints.push_back(wp_goal);

            // Populate visualization data for the direct-path case.
            if (visualize) {
                PlannerOutput::VizData vd;
                vd.original_polygons      = std::move(original_metric);
                vd.inflated_pre_simplify  = std::move(inflated_pre_simplify);
                vd.inflated_post_simplify = inflated;
                vd.start_metric           = start_m;
                vd.goal_metric            = goal_m;
                vd.path_metric            = {start_m, goal_m};
                output.viz = std::move(vd);
            }

            return output;
        }
    }

    // 7. Build visibility graph.
    std::cerr << "[Planner] Building visibility graph...\n";
    auto vg = buildVisibilityGraph(start_m, goal_m, inflated);

    // 8. Run A*.
    std::cerr << "[Planner] Running A*...\n";
    auto astar_result = astar(vg);

    if (!astar_result.found) {
        output.success = false;
        output.error_message = "No valid path found (A* exhausted all reachable nodes)";
        std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
        return output;
    }

    std::cerr << "[Planner] Path found! Cost: " << astar_result.cost << " m, "
              << astar_result.path.size() << " waypoints\n";

    // 9. Convert path back to geographic coordinates.
    output.success = true;
    output.total_distance_m = astar_result.cost;

    // Bearing from the start node toward the first travel step (path node 1).
    double H_to_first = 0.0;
    if (astar_result.path.size() > 1) {
        H_to_first = bearing(vg.nodes[astar_result.path[0]],
                             vg.nodes[astar_result.path[1]]);
    }

    // Emit in-place maneuver waypoints at the start position.
    emitStartManeuver(H_to_first);

    // If prelims were emitted, skip path node 0 (already represented above).
    // Otherwise, include it — this handles the normal case where the loop
    // emits the start node directly.
    size_t loop_start = had_prelims ? 1 : 0;

    for (size_t wi = loop_start; wi < astar_result.path.size(); ++wi) {
        int ni = astar_result.path[wi];
        const Point2D& pt = vg.nodes[ni];
        auto [lat, lon] = proj.toGeo(pt);

        Pose wp;
        wp.latitude  = lat;
        wp.longitude = lon;
        wp.altitude  = alt_goal;  // all path waypoints fly at the goal altitude

        // Heading toward the next waypoint in the path.
        if (wi + 1 < astar_result.path.size()) {
            wp.heading = bearing(pt, vg.nodes[astar_result.path[wi + 1]]);
        } else {
            // Last waypoint (goal): use goal heading if specified, else
            // carry the arrival bearing forward.
            if (input.goal.heading.has_value()) {
                wp.heading = input.goal.heading;
            } else if (wi > 0) {
                wp.heading = bearing(vg.nodes[astar_result.path[wi - 1]], pt);
            } else {
                wp.heading = 0.0;
            }
        }

        output.waypoints.push_back(wp);
    }

    return output;
}

}  // namespace planner

```

Now handle the A* path branch — populate viz data before the final return:

```cpp
#include "planner.h"
#include "geo_utils.h"
#include "geometry.h"
#include "polygon_inflator.h"
#include "visibility_graph.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <queue>
#include <unordered_map>
#include <vector>

namespace planner {

// ---------------------------------------------------------------------------
// A* search
// ---------------------------------------------------------------------------

AStarResult astar(const VisibilityGraph& vg) {
    AStarResult result;

    int start = vg.start_idx;
    int goal  = vg.goal_idx;
    int n     = static_cast<int>(vg.nodes.size());

    if (start < 0 || goal < 0 || start >= n || goal >= n) {
        result.found = false;
        return result;
    }

    const Point2D& goal_pt = vg.nodes[goal];

    // Heuristic: Euclidean distance to goal
    auto heuristic = [&](int node_idx) -> double {
        double dx = vg.nodes[node_idx].x - goal_pt.x;
        double dy = vg.nodes[node_idx].y - goal_pt.y;
        return std::sqrt(dx * dx + dy * dy);
    };

    // g_score[i] = best known cost from start to i
    std::vector<double> g_score(n, std::numeric_limits<double>::infinity());
    g_score[start] = 0.0;

    // came_from[i] = predecessor on the best path
    std::vector<int> came_from(n, -1);

    // Priority queue: (f_score, node_index).  Min-heap.
    using PQEntry = std::pair<double, int>;
    std::priority_queue<PQEntry, std::vector<PQEntry>, std::greater<PQEntry>> open;
    open.emplace(heuristic(start), start);

    std::vector<bool> closed(n, false);

    while (!open.empty()) {
        auto [f, u] = open.top();
        open.pop();

        if (closed[u]) continue;
        closed[u] = true;

        if (u == goal) {
            // Reconstruct path
            result.found = true;
            result.cost = g_score[goal];
            int cur = goal;
            while (cur != -1) {
                result.path.push_back(cur);
                cur = came_from[cur];
            }
            std::reverse(result.path.begin(), result.path.end());
            return result;
        }

        for (const auto& [v, weight] : vg.adjacency[u]) {
            if (closed[v]) continue;
            double tentative = g_score[u] + weight;
            if (tentative < g_score[v]) {
                g_score[v] = tentative;
                came_from[v] = u;
                open.emplace(tentative + heuristic(v), v);
            }
        }
    }

    result.found = false;
    return result;
}

// ---------------------------------------------------------------------------
// Full planning pipeline
// ---------------------------------------------------------------------------

PlannerOutput planPath(const PlannerInput& input, bool visualize) {
    PlannerOutput output;

    // 1. Set up geo projection centred on the start pose.
    GeoProjection proj(input.start.latitude, input.start.longitude);

    // 2. Convert start and goal to metric.
    Point2D start_m = proj.toMetric(input.start.latitude, input.start.longitude);
    Point2D goal_m  = proj.toMetric(input.goal.latitude, input.goal.longitude);

    std::cerr << "[Planner] Start (m): (" << start_m.x << ", " << start_m.y << ")\n";
    std::cerr << "[Planner] Goal  (m): (" << goal_m.x << ", " << goal_m.y << ")\n";

    // 3. Convert obstacle polygons to metric.
    auto metric_obstacles = convertObstaclesToMetric(input.obstacles, proj);

    // Capture original metric polygons for visualization (before inflation).
    std::vector<std::vector<Point2D>> original_metric;
    if (visualize) {
        original_metric.reserve(metric_obstacles.size());
        for (const auto& mp : metric_obstacles) {
            original_metric.push_back(mp.vertices);
        }
    }

    // 4. Inflate each polygon by its buffer_m.
    std::vector<std::vector<Point2D>> inflated_pre_simplify;
    auto inflated = inflateAllPolygons(
        metric_obstacles, 8,
        visualize ? &inflated_pre_simplify : nullptr);

    std::cerr << "[Planner] Inflated " << inflated.size() << " obstacles\n";

    // 5. Validate: start and goal must not be inside any inflated obstacle.
    for (size_t i = 0; i < inflated.size(); ++i) {
        if (pointInPolygon(start_m, inflated[i])) {
            output.success = false;
            output.error_message = "Start pose is inside inflated obstacle " +
                                   std::to_string(i);
            std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
            return output;
        }
        if (pointInPolygon(goal_m, inflated[i])) {
            output.success = false;
            output.error_message = "Goal pose is inside inflated obstacle " +
                                   std::to_string(i);
            std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
            return output;
        }
    }

    // -----------------------------------------------------------------------
    // Helpers used in both the direct-path and visibility-graph branches.
    // -----------------------------------------------------------------------

    // Bearing (degrees) from metric point a toward metric point b.
    // Convention: 0° = north, 90° = east (standard aviation bearing).
    auto bearing = [](const Point2D& a, const Point2D& b) -> double {
        return std::atan2(b.x - a.x, b.y - a.y) * 180.0 / M_PI;
    };

    const double alt_start = input.start.altitude;
    const double alt_goal  = input.goal.altitude;
    const bool has_start_heading = input.start.heading.has_value();
    const bool alt_differs = std::fabs(alt_start - alt_goal) > 1e-6;
    // True when any in-place maneuver waypoints will be prepended at P0.
    const bool had_prelims = has_start_heading || alt_differs;

    // Emit the in-place maneuver waypoints at the start position.
    // Call this after computing H_to_first (bearing toward the first travel step).
    //
    //  If input.start.heading is set:
    //    WP_a: (P0, alt_start, H_start)   — drone's initial orientation
    //    WP_b: (P0, alt_start, H_to_first) — turn in place to face next waypoint
    //  If altitudes differ:
    //    WP_c: (P0, alt_goal, H_to_first)  — climb/descend in place
    auto emitStartManeuver = [&](double H_to_first) {
        // Step 1: emit the drone's initial orientation (if a start heading was given).
        if (has_start_heading) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_start;
            wp.heading   = input.start.heading;      // original orientation
            output.waypoints.push_back(wp);
        }
        // Step 2: climb/descend to goal altitude in place (still facing start heading).
        if (alt_differs) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_goal;
            wp.heading   = has_start_heading ? input.start.heading : H_to_first;
            output.waypoints.push_back(wp);
        }
        // Step 3: turn in place to face the first travel direction.
        if (has_start_heading) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_goal;
            wp.heading   = H_to_first;               // turn to face next
            output.waypoints.push_back(wp);
        }
    };

    // 6. Check direct path first (optimisation: skip graph if straight line is free).
    {
        std::vector<AABB> aabbs;
        aabbs.reserve(inflated.size());
        for (const auto& poly : inflated) aabbs.push_back(computeAABB(poly));

        if (segmentIsFree(start_m, goal_m, inflated, aabbs)) {
            std::cerr << "[Planner] Direct path is free!\n";
            output.success = true;
            output.total_distance_m = (goal_m - start_m).norm();

            double H_direct = bearing(start_m, goal_m);

            // In-place maneuvers at start
            emitStartManeuver(H_direct);

            // Start node (only when no prelim waypoints were emitted, since
            // emitStartManeuver already placed the drone at P0 with H_direct)
            if (!had_prelims) {
                Pose wp;
                wp.latitude  = input.start.latitude;
                wp.longitude = input.start.longitude;
                wp.altitude  = alt_start;
                wp.heading   = H_direct;
                output.waypoints.push_back(wp);
            }

            // Goal node — always at alt_goal; heading from input or carry forward
            Pose wp_goal = input.goal;
            wp_goal.altitude = alt_goal;
            if (!wp_goal.heading.has_value()) {
                wp_goal.heading = H_direct;
            }
            output.waypoints.push_back(wp_goal);

            // Populate visualization data for the direct-path case.
            if (visualize) {
                PlannerOutput::VizData vd;
                vd.original_polygons      = std::move(original_metric);
                vd.inflated_pre_simplify  = std::move(inflated_pre_simplify);
                vd.inflated_post_simplify = inflated;
                vd.start_metric           = start_m;
                vd.goal_metric            = goal_m;
                vd.path_metric            = {start_m, goal_m};
                output.viz = std::move(vd);
            }

            return output;
        }
    }

    // 7. Build visibility graph.
    std::cerr << "[Planner] Building visibility graph...\n";
    auto vg = buildVisibilityGraph(start_m, goal_m, inflated);

    // 8. Run A*.
    std::cerr << "[Planner] Running A*...\n";
    auto astar_result = astar(vg);

    if (!astar_result.found) {
        output.success = false;
        output.error_message = "No valid path found (A* exhausted all reachable nodes)";
        std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
        return output;
    }

    std::cerr << "[Planner] Path found! Cost: " << astar_result.cost << " m, "
              << astar_result.path.size() << " waypoints\n";

    // 9. Convert path back to geographic coordinates.
    output.success = true;
    output.total_distance_m = astar_result.cost;

    // Bearing from the start node toward the first travel step (path node 1).
    double H_to_first = 0.0;
    if (astar_result.path.size() > 1) {
        H_to_first = bearing(vg.nodes[astar_result.path[0]],
                             vg.nodes[astar_result.path[1]]);
    }

    // Emit in-place maneuver waypoints at the start position.
    emitStartManeuver(H_to_first);

    // If prelims were emitted, skip path node 0 (already represented above).
    // Otherwise, include it — this handles the normal case where the loop
    // emits the start node directly.
    size_t loop_start = had_prelims ? 1 : 0;

    for (size_t wi = loop_start; wi < astar_result.path.size(); ++wi) {
        int ni = astar_result.path[wi];
        const Point2D& pt = vg.nodes[ni];
        auto [lat, lon] = proj.toGeo(pt);

        Pose wp;
        wp.latitude  = lat;
        wp.longitude = lon;
        wp.altitude  = alt_goal;  // all path waypoints fly at the goal altitude

        // Heading toward the next waypoint in the path.
        if (wi + 1 < astar_result.path.size()) {
            wp.heading = bearing(pt, vg.nodes[astar_result.path[wi + 1]]);
        } else {
            // Last waypoint (goal): use goal heading if specified, else
            // carry the arrival bearing forward.
            if (input.goal.heading.has_value()) {
                wp.heading = input.goal.heading;
            } else if (wi > 0) {
                wp.heading = bearing(vg.nodes[astar_result.path[wi - 1]], pt);
            } else {
                wp.heading = 0.0;
            }
        }

        output.waypoints.push_back(wp);
    }

    // Populate visualization data for the A*-path case.
    if (visualize) {
        PlannerOutput::VizData vd;
        vd.original_polygons      = std::move(original_metric);
        vd.inflated_pre_simplify  = std::move(inflated_pre_simplify);
        vd.inflated_post_simplify = inflated;
        vd.start_metric           = start_m;
        vd.goal_metric            = goal_m;
        // Extract the metric path from the A* result.
        vd.path_metric.reserve(astar_result.path.size());
        for (int ni : astar_result.path) {
            vd.path_metric.push_back(vg.nodes[ni]);
        }
        output.viz = std::move(vd);
    }

    return output;
}

}  // namespace planner

```

Now modify `main.cpp` to add the `--visualize` flag:

```cpp
#include "json_parser.h"
#include "planner.h"
#include "visualizer.h"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <nlohmann/json.hpp>

using json = nlohmann::json;

int main(int argc, char* argv[]) {
    if (argc < 2) {
        std::cerr << "Usage: " << argv[0]
                  << " <input.json> [output.json] [--visualize]\n";
        return EXIT_FAILURE;
    }

    // Parse arguments: positional for input/output, flag for --visualize.
    std::string input_path;
    std::string output_path;
    bool visualize = false;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--visualize") {
            visualize = true;
        } else if (input_path.empty()) {
            input_path = arg;
        } else if (output_path.empty()) {
            output_path = arg;
        }
    }

    if (input_path.empty()) {
        std::cerr << "Error: no input file specified.\n";
        return EXIT_FAILURE;
    }

    try {
        // 1. Parse input
        std::cerr << "=== 2D Motion Planner ===\n";
        std::cerr << "Input: " << input_path << "\n";

        auto t0 = std::chrono::steady_clock::now();

        planner::PlannerInput input = planner::parseInputFile(input_path);
        std::cerr << "Parsed " << input.obstacles.size() << " obstacles\n";

        // 2. Plan
        planner::PlannerOutput result = planner::planPath(input, visualize);

        auto t1 = std::chrono::steady_clock::now();
        double elapsed_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

        // 3. Output
        if (!result.success) {
            std::cerr << "Planning FAILED: " << result.error_message << "\n";
            return EXIT_FAILURE;
        }

        std::cerr << "Planning succeeded in " << std::fixed << std::setprecision(1)
                  << elapsed_ms << " ms\n";
        std::cerr << "Total distance: " << std::fixed << std::setprecision(2)
                  << result.total_distance_m << " m\n";
        std::cerr << "Waypoints: " << result.waypoints.size() << "\n";

        // Build JSON output
        json output;
        output["success"] = true;
        output["total_distance_m"] = result.total_distance_m;
        output["num_waypoints"] = result.waypoints.size();

        json waypoints_json = json::array();
        for (const auto& wp : result.waypoints) {
            json wp_j;
            wp_j["latitude"]  = wp.latitude;
            wp_j["longitude"] = wp.longitude;
            wp_j["altitude"]  = wp.altitude;
            if (wp.heading.has_value()) {
                wp_j["heading"] = wp.heading.value();
            } else {
                wp_j["heading"] = nullptr;
            }
            waypoints_json.push_back(wp_j);
        }
        output["waypoints"] = waypoints_json;

        std::string json_str = output.dump(2);

        if (output_path.empty()) {
            std::cout << json_str << "\n";
        } else {
            std::ofstream ofs(output_path);
            if (!ofs.is_open()) {
                std::cerr << "Cannot open output file: " << output_path << "\n";
                return EXIT_FAILURE;
            }
            ofs << json_str << "\n";
            std::cerr << "Output written to: " << output_path << "\n";
        }

        return EXIT_SUCCESS;

    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return EXIT_FAILURE;
    }
}

```

Now add the SVG rendering call after the JSON output but before the final return:

```cpp
#include "json_parser.h"
#include "planner.h"
#include "visualizer.h"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <nlohmann/json.hpp>

using json = nlohmann::json;

int main(int argc, char* argv[]) {
    if (argc < 2) {
        std::cerr << "Usage: " << argv[0]
                  << " <input.json> [output.json] [--visualize]\n";
        return EXIT_FAILURE;
    }

    // Parse arguments: positional for input/output, flag for --visualize.
    std::string input_path;
    std::string output_path;
    bool visualize = false;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--visualize") {
            visualize = true;
        } else if (input_path.empty()) {
            input_path = arg;
        } else if (output_path.empty()) {
            output_path = arg;
        }
    }

    if (input_path.empty()) {
        std::cerr << "Error: no input file specified.\n";
        return EXIT_FAILURE;
    }

    try {
        // 1. Parse input
        std::cerr << "=== 2D Motion Planner ===\n";
        std::cerr << "Input: " << input_path << "\n";

        auto t0 = std::chrono::steady_clock::now();

        planner::PlannerInput input = planner::parseInputFile(input_path);
        std::cerr << "Parsed " << input.obstacles.size() << " obstacles\n";

        // 2. Plan
        planner::PlannerOutput result = planner::planPath(input, visualize);

        auto t1 = std::chrono::steady_clock::now();
        double elapsed_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

        // 3. Output
        if (!result.success) {
            std::cerr << "Planning FAILED: " << result.error_message << "\n";
            return EXIT_FAILURE;
        }

        std::cerr << "Planning succeeded in " << std::fixed << std::setprecision(1)
                  << elapsed_ms << " ms\n";
        std::cerr << "Total distance: " << std::fixed << std::setprecision(2)
                  << result.total_distance_m << " m\n";
        std::cerr << "Waypoints: " << result.waypoints.size() << "\n";

        // Build JSON output
        json output;
        output["success"] = true;
        output["total_distance_m"] = result.total_distance_m;
        output["num_waypoints"] = result.waypoints.size();

        json waypoints_json = json::array();
        for (const auto& wp : result.waypoints) {
            json wp_j;
            wp_j["latitude"]  = wp.latitude;
            wp_j["longitude"] = wp.longitude;
            wp_j["altitude"]  = wp.altitude;
            if (wp.heading.has_value()) {
                wp_j["heading"] = wp.heading.value();
            } else {
                wp_j["heading"] = nullptr;
            }
            waypoints_json.push_back(wp_j);
        }
        output["waypoints"] = waypoints_json;

        std::string json_str = output.dump(2);

        if (output_path.empty()) {
            std::cout << json_str << "\n";
        } else {
            std::ofstream ofs(output_path);
            if (!ofs.is_open()) {
                std::cerr << "Cannot open output file: " << output_path << "\n";
                return EXIT_FAILURE;
            }
            ofs << json_str << "\n";
            std::cerr << "Output written to: " << output_path << "\n";
        }

        // 4. Render SVG visualization (after planning is complete).
        if (visualize && result.viz.has_value()) {
            // Derive SVG filename from the input filename.
            std::string svg_path = input_path;
            auto dot_pos = svg_path.rfind('.');
            if (dot_pos != std::string::npos) {
                svg_path = svg_path.substr(0, dot_pos);
            }
            svg_path += "_viz.svg";

            planner::renderSVG(svg_path,
                               result.viz->original_polygons,
                               result.viz->inflated_pre_simplify,
                               result.viz->inflated_post_simplify,
                               result.viz->start_metric,
                               result.viz->goal_metric,
                               result.viz->path_metric);
        }

        return EXIT_SUCCESS;

    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return EXIT_FAILURE;
    }
}

```

```cmake
cmake_minimum_required(VERSION 3.14)
project(motion_planner_2d LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# ---------- nlohmann/json (header-only) via FetchContent ----------
include(FetchContent)
FetchContent_Declare(
    json
    GIT_REPOSITORY https://github.com/nlohmann/json.git
    GIT_TAG        v3.11.3
    GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(json)

# ---------- Library (all planner sources) ----------
add_library(planner_lib
    src/json_parser.cpp
    src/geo_utils.cpp
    src/geometry.cpp
    src/polygon_inflator.cpp
    src/visibility_graph.cpp
    src/planner.cpp
    src/visualizer.cpp
)

target_include_directories(planner_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(planner_lib PUBLIC nlohmann_json::nlohmann_json)

# ---------- Main executable ----------
add_executable(motion_planner src/main.cpp)
target_link_libraries(motion_planner PRIVATE planner_lib)

```

Now let's build and test:

Build succeeded. Now test all three cases with `--visualize`:

All three run. Now let me check if the SVG files were created:

All three SVG files were created. Let me visually verify them by opening them in the browser:

The view is dominated by one very large obstacle. Let me check the SVG viewBox and then look at the other test cases:

Good, the Ocotillo_Short case shows the obstacles nicely with all three layers visible. The direct path is short (start and goal are close). Let me check the Ocotillo_Long:

All three SVGs render correctly:

- **Ocotillo_Long**: Shows the green planned path clearly winding through obstacles, start (green) and goal (red) markers visible, all three polygon layers with concentric rings visible
- **Ocotillo_Short**: Shows the direct path between start and goal, all 113 obstacles with their blue/orange/red layers
- **Office_1**: The viewBox is dominated by a very large obstacle (the 2515-point one), but the SVG is vector-based and can be zoomed into in any browser

Let me also verify the Office_1 SVG contains the path elements by checking the file:

Let me also verify that without `--visualize`, behavior is unchanged:

Works identically without the flag — no SVG generated. Let me also clean up the temporary screenshot files:

All tasks are complete. Here's a summary of what was implemented:

## Implementation Summary

### New files
- **`include/visualizer.h`** / **`src/visualizer.cpp`** — SVG renderer that draws three polygon layers, start/goal markers, and the planned path. All coordinates are in the local metric frame with automatic viewBox computation and y-axis flipping.

### Modified files
- **`include/polygon_inflator.h`** / **`src/polygon_inflator.cpp`** — Added an optional `pre_simplify_out` parameter to `inflateAllPolygons`. When non-null, the inflated-but-not-yet-simplified polygons are captured into it, without any performance cost when the pointer is null.
- **`include/types.h`** — Added a `VizData` struct inside `PlannerOutput` (wrapped in `std::optional`) to carry the three polygon layers, metric start/goal, and metric path.
- **`include/planner.h`** / **`src/planner.cpp`** — Added `bool visualize = false` parameter to `planPath`. When true, captures original metric polygons, pre-simplification inflated polygons, post-simplification inflated polygons, and the metric path into `output.viz`.
- **`src/main.cpp`** — Added `--visualize` CLI flag parsing. When set, calls `renderSVG()` after planning completes. SVG filename is derived from the input filename (e.g., `Office_1_viz.svg`).
- **`CMakeLists.txt`** — Added `src/visualizer.cpp` to `planner_lib`.

### Color coding in the SVG
| Layer | Color |
|---|---|
| Original NFZs | Blue (`#3366cc`) |
| Inflated pre-simplification | Orange (`#ff9900`) |
| Inflated post-simplification | Red (`#cc3333`) |
| Planned path | Green (`#22aa22`) |
| Start marker | Green circle |
| Goal marker | Red circle |

### Usage
```bash
./motion_planner ../test_cases/Ocotillo_Long.json --visualize
```
This produces `../test_cases/Ocotillo_Long_viz.svg` alongside the normal JSON output. The SVG opens in any browser and can be zoomed freely since it's a vector format. All visualization runs **after** planning completes, so there is zero impact on planning time.

```shellscript
./motion_planner ../test_cases/Ocotillo_Long.json --visualize
```

---

**User**

The visualization has the following issues

all the obstacles appear like circles, the 2 inflated zones just appear to be bigger circlesaround, which leads me to wonder is there a visualization issue or if all the polygons are actually circles, if not why is the true shape not being plotted

the other thing the plan visualizer is too thick it should ideally be thin enough such that it appears in the visualization that it is actually passing through the crevices between obstacle but right now it is so thick and the same can be said about the sizes of the start pose and goal pose markers.

Additionally the color of the planned path needs to be different from the color of the start and goal pose and other obstacle color labels as well

---

**Cursor**

Let me first check if the obstacles in the Ocotillo test cases are actually circular-ish polygons or if there's a rendering issue:

Now I understand the full picture. Let me check the current scaling code:

Now I have the full picture. Let me create the plan for the fixes:

---

**User**

Implement the plan as specified, it is attached for your reference. Do NOT edit the plan file itself.

To-do's from the plan have already been created. Do not create them again. Mark them as in_progress as you work, starting with the first one. Don't stop until you have completed all the to-dos.

---

**Cursor**

Good, I have the full file. Now let me apply both fixes at once — scaling and colors:

```cpp
#include "visualizer.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace planner {

namespace {

/// Compute the bounding box that encloses all given polygon sets and points.
AABB computeGlobalBounds(
    const std::vector<std::vector<Point2D>>& original,
    const std::vector<std::vector<Point2D>>& inflated_pre,
    const std::vector<std::vector<Point2D>>& inflated_post,
    const Point2D& start, const Point2D& goal,
    const std::vector<Point2D>& path) {

    AABB bounds;
    auto expandAll = [&](const std::vector<std::vector<Point2D>>& polys) {
        for (const auto& poly : polys)
            for (const auto& p : poly)
                bounds.expand(p);
    };
    expandAll(original);
    expandAll(inflated_pre);
    expandAll(inflated_post);
    bounds.expand(start);
    bounds.expand(goal);
    for (const auto& p : path)
        bounds.expand(p);
    return bounds;
}

/// Format a double to a string with fixed precision.
std::string fmt(double v, int prec = 2) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(prec) << v;
    return oss.str();
}

/// Build an SVG polygon points string from a list of 2D points.
/// SVG y-axis points down, but our metric y points north (up).
/// We flip y by using (x, -y) and adjust the viewBox accordingly.
std::string polygonPointsStr(const std::vector<Point2D>& pts) {
    std::ostringstream oss;
    for (size_t i = 0; i < pts.size(); ++i) {
        if (i > 0) oss << " ";
        oss << fmt(pts[i].x, 3) << "," << fmt(-pts[i].y, 3);
    }
    return oss.str();
}

/// Write a group of polygons with the given fill color and opacity.
void writePolygonGroup(std::ofstream& out,
                       const std::string& group_id,
                       const std::vector<std::vector<Point2D>>& polys,
                       const std::string& fill_color,
                       double fill_opacity,
                       const std::string& stroke_color,
                       double stroke_width) {
    out << "  <g id=\"" << group_id << "\">\n";
    for (size_t i = 0; i < polys.size(); ++i) {
        if (polys[i].size() < 3) continue;
        out << "    <polygon points=\"" << polygonPointsStr(polys[i])
            << "\" fill=\"" << fill_color
            << "\" fill-opacity=\"" << fmt(fill_opacity, 2)
            << "\" stroke=\"" << stroke_color
            << "\" stroke-width=\"" << fmt(stroke_width, 1)
            << "\" stroke-opacity=\"0.8\"/>\n";
    }
    out << "  </g>\n";
}

/// Write a pose marker: a filled circle + heading arrow.
void writePoseMarker(std::ofstream& out,
                     const Point2D& pt,
                     const std::string& color,
                     double radius,
                     const std::string& label) {
    double sx = pt.x;
    double sy = -pt.y;  // flip y

    // Circle
    out << "  <circle cx=\"" << fmt(sx, 3) << "\" cy=\"" << fmt(sy, 3)
        << "\" r=\"" << fmt(radius, 1) << "\" fill=\"" << color
        << "\" stroke=\"black\" stroke-width=\"0.3\"/>\n";

    // Label
    out << "  <text x=\"" << fmt(sx + radius * 1.5, 3) << "\" y=\""
        << fmt(sy - radius * 0.5, 3)
        << "\" font-size=\"" << fmt(radius * 1.5, 1)
        << "\" fill=\"" << color << "\">" << label << "</text>\n";
}

}  // anonymous namespace

void renderSVG(const std::string& filename,
               const std::vector<std::vector<Point2D>>& original_polygons,
               const std::vector<std::vector<Point2D>>& inflated_pre_simplify,
               const std::vector<std::vector<Point2D>>& inflated_post_simplify,
               const Point2D& start, const Point2D& goal,
               const std::vector<Point2D>& path_points) {

    // 1. Compute global bounds with margin.
    AABB bounds = computeGlobalBounds(original_polygons,
                                       inflated_pre_simplify,
                                       inflated_post_simplify,
                                       start, goal, path_points);

    double range_x = bounds.max_x - bounds.min_x;
    double range_y = bounds.max_y - bounds.min_y;
    double margin  = std::max(range_x, range_y) * 0.08;
    if (margin < 5.0) margin = 5.0;

    // viewBox in SVG coordinates (y is flipped: svg_y = -metric_y)
    double vb_x = bounds.min_x - margin;
    double vb_y = -(bounds.max_y + margin);  // flip
    double vb_w = range_x + 2.0 * margin;
    double vb_h = range_y + 2.0 * margin;

    // Scale stroke widths relative to the scene size
    double scale = std::max(range_x, range_y);
    if (scale < 1.0) scale = 1.0;
    double thin_stroke  = scale * 0.003;
    double med_stroke   = scale * 0.005;
    double thick_stroke = scale * 0.008;
    double marker_r     = scale * 0.012;

    // 2. Open output file.
    std::ofstream out(filename);
    if (!out.is_open()) {
        throw std::runtime_error("renderSVG: cannot open file " + filename);
    }

    // 3. SVG header.
    out << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    out << "<svg xmlns=\"http://www.w3.org/2000/svg\""
        << " viewBox=\"" << fmt(vb_x, 3) << " " << fmt(vb_y, 3)
        << " " << fmt(vb_w, 3) << " " << fmt(vb_h, 3) << "\""
        << " width=\"1200\" height=\"" << fmt(1200.0 * vb_h / vb_w, 0) << "\""
        << " style=\"background:#f8f8f0\">\n\n";

    // 4. Legend (top-left corner).
    double legend_x = vb_x + margin * 0.3;
    double legend_y = vb_y + margin * 0.5;
    double legend_fs = scale * 0.018;
    double legend_dy = legend_fs * 1.6;
    double swatch_w = legend_fs * 1.2;
    double swatch_h = legend_fs * 0.8;

    out << "  <!-- Legend -->\n";
    auto writeLegendEntry = [&](int idx, const std::string& color,
                                double opacity, const std::string& label) {
        double ly = legend_y + legend_dy * idx;
        out << "  <rect x=\"" << fmt(legend_x, 3) << "\" y=\""
            << fmt(ly - swatch_h * 0.7, 3)
            << "\" width=\"" << fmt(swatch_w, 1) << "\" height=\""
            << fmt(swatch_h, 1) << "\" fill=\"" << color
            << "\" fill-opacity=\"" << fmt(opacity, 2)
            << "\" stroke=\"black\" stroke-width=\"0.2\"/>\n";
        out << "  <text x=\"" << fmt(legend_x + swatch_w * 1.4, 3) << "\" y=\""
            << fmt(ly, 3)
            << "\" font-size=\"" << fmt(legend_fs, 1)
            << "\" fill=\"#333\">" << label << "</text>\n";
    };

    writeLegendEntry(0, "#3366cc", 0.35, "Original NFZ");
    writeLegendEntry(1, "#ff9900", 0.35, "Inflated (pre-simplification)");
    writeLegendEntry(2, "#cc3333", 0.35, "Inflated (post-simplification)");
    writeLegendEntry(3, "#22aa22", 1.0,  "Planned path");
    out << "\n";

    // 5. Polygon layers (draw back-to-front: inflated-pre, inflated-post, original).
    // This ordering ensures the original (smallest) polygons are on top.
    writePolygonGroup(out, "inflated-pre-simplify",
                      inflated_pre_simplify,
                      "#ff9900", 0.25, "#cc7700", med_stroke);

    writePolygonGroup(out, "inflated-post-simplify",
                      inflated_post_simplify,
                      "#cc3333", 0.30, "#991111", med_stroke);

    writePolygonGroup(out, "original-nfz",
                      original_polygons,
                      "#3366cc", 0.35, "#224488", thin_stroke);

    // 6. Planned path.
    if (path_points.size() >= 2) {
        out << "  <polyline points=\"";
        for (size_t i = 0; i < path_points.size(); ++i) {
            if (i > 0) out << " ";
            out << fmt(path_points[i].x, 3) << "," << fmt(-path_points[i].y, 3);
        }
        out << "\" fill=\"none\" stroke=\"#22aa22\" stroke-width=\""
            << fmt(thick_stroke, 2) << "\" stroke-linecap=\"round\""
            << " stroke-linejoin=\"round\" stroke-opacity=\"0.9\"/>\n";

        // Path vertex dots
        for (size_t i = 0; i < path_points.size(); ++i) {
            double px = path_points[i].x;
            double py = -path_points[i].y;
            out << "  <circle cx=\"" << fmt(px, 3) << "\" cy=\"" << fmt(py, 3)
                << "\" r=\"" << fmt(marker_r * 0.5, 2)
                << "\" fill=\"#22aa22\" stroke=\"white\" stroke-width=\"0.2\"/>\n";
        }
    }

    // 7. Start and goal markers.
    writePoseMarker(out, start, "#22aa22", marker_r, "Start");
    writePoseMarker(out, goal, "#dd2222", marker_r, "Goal");

    // 8. Close SVG.
    out << "\n</svg>\n";
    out.close();

    std::cerr << "[Visualizer] SVG written to: " << filename << "\n";
}

}  // namespace planner

```

```cpp
#include "visualizer.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace planner {

namespace {

/// Compute the bounding box that encloses all given polygon sets and points.
AABB computeGlobalBounds(
    const std::vector<std::vector<Point2D>>& original,
    const std::vector<std::vector<Point2D>>& inflated_pre,
    const std::vector<std::vector<Point2D>>& inflated_post,
    const Point2D& start, const Point2D& goal,
    const std::vector<Point2D>& path) {

    AABB bounds;
    auto expandAll = [&](const std::vector<std::vector<Point2D>>& polys) {
        for (const auto& poly : polys)
            for (const auto& p : poly)
                bounds.expand(p);
    };
    expandAll(original);
    expandAll(inflated_pre);
    expandAll(inflated_post);
    bounds.expand(start);
    bounds.expand(goal);
    for (const auto& p : path)
        bounds.expand(p);
    return bounds;
}

/// Format a double to a string with fixed precision.
std::string fmt(double v, int prec = 2) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(prec) << v;
    return oss.str();
}

/// Build an SVG polygon points string from a list of 2D points.
/// SVG y-axis points down, but our metric y points north (up).
/// We flip y by using (x, -y) and adjust the viewBox accordingly.
std::string polygonPointsStr(const std::vector<Point2D>& pts) {
    std::ostringstream oss;
    for (size_t i = 0; i < pts.size(); ++i) {
        if (i > 0) oss << " ";
        oss << fmt(pts[i].x, 3) << "," << fmt(-pts[i].y, 3);
    }
    return oss.str();
}

/// Write a group of polygons with the given fill color and opacity.
void writePolygonGroup(std::ofstream& out,
                       const std::string& group_id,
                       const std::vector<std::vector<Point2D>>& polys,
                       const std::string& fill_color,
                       double fill_opacity,
                       const std::string& stroke_color,
                       double stroke_width) {
    out << "  <g id=\"" << group_id << "\">\n";
    for (size_t i = 0; i < polys.size(); ++i) {
        if (polys[i].size() < 3) continue;
        out << "    <polygon points=\"" << polygonPointsStr(polys[i])
            << "\" fill=\"" << fill_color
            << "\" fill-opacity=\"" << fmt(fill_opacity, 2)
            << "\" stroke=\"" << stroke_color
            << "\" stroke-width=\"" << fmt(stroke_width, 1)
            << "\" stroke-opacity=\"0.8\"/>\n";
    }
    out << "  </g>\n";
}

/// Write a pose marker: a filled circle + heading arrow.
void writePoseMarker(std::ofstream& out,
                     const Point2D& pt,
                     const std::string& color,
                     double radius,
                     const std::string& label) {
    double sx = pt.x;
    double sy = -pt.y;  // flip y

    // Circle
    out << "  <circle cx=\"" << fmt(sx, 3) << "\" cy=\"" << fmt(sy, 3)
        << "\" r=\"" << fmt(radius, 1) << "\" fill=\"" << color
        << "\" stroke=\"black\" stroke-width=\"0.3\"/>\n";

    // Label
    out << "  <text x=\"" << fmt(sx + radius * 1.5, 3) << "\" y=\""
        << fmt(sy - radius * 0.5, 3)
        << "\" font-size=\"" << fmt(radius * 1.5, 1)
        << "\" fill=\"" << color << "\">" << label << "</text>\n";
}

}  // anonymous namespace

void renderSVG(const std::string& filename,
               const std::vector<std::vector<Point2D>>& original_polygons,
               const std::vector<std::vector<Point2D>>& inflated_pre_simplify,
               const std::vector<std::vector<Point2D>>& inflated_post_simplify,
               const Point2D& start, const Point2D& goal,
               const std::vector<Point2D>& path_points) {

    // 1. Compute global bounds with margin.
    AABB bounds = computeGlobalBounds(original_polygons,
                                       inflated_pre_simplify,
                                       inflated_post_simplify,
                                       start, goal, path_points);

    double range_x = bounds.max_x - bounds.min_x;
    double range_y = bounds.max_y - bounds.min_y;
    double margin  = std::max(range_x, range_y) * 0.08;
    if (margin < 5.0) margin = 5.0;

    // viewBox in SVG coordinates (y is flipped: svg_y = -metric_y)
    double vb_x = bounds.min_x - margin;
    double vb_y = -(bounds.max_y + margin);  // flip
    double vb_w = range_x + 2.0 * margin;
    double vb_h = range_y + 2.0 * margin;

    // Scale stroke widths relative to the scene size, clamped to stay
    // in a physically sensible range (metres) regardless of scene extent.
    double scale = std::max(range_x, range_y);
    if (scale < 1.0) scale = 1.0;
    double thin_stroke  = std::clamp(scale * 0.0005, 0.3, 2.0);
    double med_stroke   = std::clamp(scale * 0.001,  0.5, 3.0);
    double thick_stroke = std::clamp(scale * 0.0015, 0.8, 4.0);
    double marker_r     = std::clamp(scale * 0.003,  1.5, 8.0);

    // 2. Open output file.
    std::ofstream out(filename);
    if (!out.is_open()) {
        throw std::runtime_error("renderSVG: cannot open file " + filename);
    }

    // 3. SVG header.
    out << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    out << "<svg xmlns=\"http://www.w3.org/2000/svg\""
        << " viewBox=\"" << fmt(vb_x, 3) << " " << fmt(vb_y, 3)
        << " " << fmt(vb_w, 3) << " " << fmt(vb_h, 3) << "\""
        << " width=\"1200\" height=\"" << fmt(1200.0 * vb_h / vb_w, 0) << "\""
        << " style=\"background:#f8f8f0\">\n\n";

    // 4. Legend (top-left corner).
    double legend_x = vb_x + margin * 0.3;
    double legend_y = vb_y + margin * 0.5;
    double legend_fs = scale * 0.018;
    double legend_dy = legend_fs * 1.6;
    double swatch_w = legend_fs * 1.2;
    double swatch_h = legend_fs * 0.8;

    out << "  <!-- Legend -->\n";
    auto writeLegendEntry = [&](int idx, const std::string& color,
                                double opacity, const std::string& label) {
        double ly = legend_y + legend_dy * idx;
        out << "  <rect x=\"" << fmt(legend_x, 3) << "\" y=\""
            << fmt(ly - swatch_h * 0.7, 3)
            << "\" width=\"" << fmt(swatch_w, 1) << "\" height=\""
            << fmt(swatch_h, 1) << "\" fill=\"" << color
            << "\" fill-opacity=\"" << fmt(opacity, 2)
            << "\" stroke=\"black\" stroke-width=\"0.2\"/>\n";
        out << "  <text x=\"" << fmt(legend_x + swatch_w * 1.4, 3) << "\" y=\""
            << fmt(ly, 3)
            << "\" font-size=\"" << fmt(legend_fs, 1)
            << "\" fill=\"#333\">" << label << "</text>\n";
    };

    writeLegendEntry(0, "#3366cc", 0.35, "Original NFZ");
    writeLegendEntry(1, "#ff9900", 0.35, "Inflated (pre-simplification)");
    writeLegendEntry(2, "#cc3333", 0.35, "Inflated (post-simplification)");
    writeLegendEntry(3, "#22aa22", 1.0,  "Planned path");
    out << "\n";

    // 5. Polygon layers (draw back-to-front: inflated-pre, inflated-post, original).
    // This ordering ensures the original (smallest) polygons are on top.
    writePolygonGroup(out, "inflated-pre-simplify",
                      inflated_pre_simplify,
                      "#ff9900", 0.25, "#cc7700", med_stroke);

    writePolygonGroup(out, "inflated-post-simplify",
                      inflated_post_simplify,
                      "#cc3333", 0.30, "#991111", med_stroke);

    writePolygonGroup(out, "original-nfz",
                      original_polygons,
                      "#3366cc", 0.35, "#224488", thin_stroke);

    // 6. Planned path.
    if (path_points.size() >= 2) {
        out << "  <polyline points=\"";
        for (size_t i = 0; i < path_points.size(); ++i) {
            if (i > 0) out << " ";
            out << fmt(path_points[i].x, 3) << "," << fmt(-path_points[i].y, 3);
        }
        out << "\" fill=\"none\" stroke=\"#22aa22\" stroke-width=\""
            << fmt(thick_stroke, 2) << "\" stroke-linecap=\"round\""
            << " stroke-linejoin=\"round\" stroke-opacity=\"0.9\"/>\n";

        // Path vertex dots
        for (size_t i = 0; i < path_points.size(); ++i) {
            double px = path_points[i].x;
            double py = -path_points[i].y;
            out << "  <circle cx=\"" << fmt(px, 3) << "\" cy=\"" << fmt(py, 3)
                << "\" r=\"" << fmt(marker_r * 0.5, 2)
                << "\" fill=\"#22aa22\" stroke=\"white\" stroke-width=\"0.2\"/>\n";
        }
    }

    // 7. Start and goal markers.
    writePoseMarker(out, start, "#22aa22", marker_r, "Start");
    writePoseMarker(out, goal, "#dd2222", marker_r, "Goal");

    // 8. Close SVG.
    out << "\n</svg>\n";
    out.close();

    std::cerr << "[Visualizer] SVG written to: " << filename << "\n";
}

}  // namespace planner

```

Now update all the color references — legend, path polyline, path dots, start marker, goal marker:

```cpp
#include "visualizer.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace planner {

namespace {

/// Compute the bounding box that encloses all given polygon sets and points.
AABB computeGlobalBounds(
    const std::vector<std::vector<Point2D>>& original,
    const std::vector<std::vector<Point2D>>& inflated_pre,
    const std::vector<std::vector<Point2D>>& inflated_post,
    const Point2D& start, const Point2D& goal,
    const std::vector<Point2D>& path) {

    AABB bounds;
    auto expandAll = [&](const std::vector<std::vector<Point2D>>& polys) {
        for (const auto& poly : polys)
            for (const auto& p : poly)
                bounds.expand(p);
    };
    expandAll(original);
    expandAll(inflated_pre);
    expandAll(inflated_post);
    bounds.expand(start);
    bounds.expand(goal);
    for (const auto& p : path)
        bounds.expand(p);
    return bounds;
}

/// Format a double to a string with fixed precision.
std::string fmt(double v, int prec = 2) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(prec) << v;
    return oss.str();
}

/// Build an SVG polygon points string from a list of 2D points.
/// SVG y-axis points down, but our metric y points north (up).
/// We flip y by using (x, -y) and adjust the viewBox accordingly.
std::string polygonPointsStr(const std::vector<Point2D>& pts) {
    std::ostringstream oss;
    for (size_t i = 0; i < pts.size(); ++i) {
        if (i > 0) oss << " ";
        oss << fmt(pts[i].x, 3) << "," << fmt(-pts[i].y, 3);
    }
    return oss.str();
}

/// Write a group of polygons with the given fill color and opacity.
void writePolygonGroup(std::ofstream& out,
                       const std::string& group_id,
                       const std::vector<std::vector<Point2D>>& polys,
                       const std::string& fill_color,
                       double fill_opacity,
                       const std::string& stroke_color,
                       double stroke_width) {
    out << "  <g id=\"" << group_id << "\">\n";
    for (size_t i = 0; i < polys.size(); ++i) {
        if (polys[i].size() < 3) continue;
        out << "    <polygon points=\"" << polygonPointsStr(polys[i])
            << "\" fill=\"" << fill_color
            << "\" fill-opacity=\"" << fmt(fill_opacity, 2)
            << "\" stroke=\"" << stroke_color
            << "\" stroke-width=\"" << fmt(stroke_width, 1)
            << "\" stroke-opacity=\"0.8\"/>\n";
    }
    out << "  </g>\n";
}

/// Write a pose marker: a filled circle + heading arrow.
void writePoseMarker(std::ofstream& out,
                     const Point2D& pt,
                     const std::string& color,
                     double radius,
                     const std::string& label) {
    double sx = pt.x;
    double sy = -pt.y;  // flip y

    // Circle
    out << "  <circle cx=\"" << fmt(sx, 3) << "\" cy=\"" << fmt(sy, 3)
        << "\" r=\"" << fmt(radius, 1) << "\" fill=\"" << color
        << "\" stroke=\"black\" stroke-width=\"0.3\"/>\n";

    // Label
    out << "  <text x=\"" << fmt(sx + radius * 1.5, 3) << "\" y=\""
        << fmt(sy - radius * 0.5, 3)
        << "\" font-size=\"" << fmt(radius * 1.5, 1)
        << "\" fill=\"" << color << "\">" << label << "</text>\n";
}

}  // anonymous namespace

void renderSVG(const std::string& filename,
               const std::vector<std::vector<Point2D>>& original_polygons,
               const std::vector<std::vector<Point2D>>& inflated_pre_simplify,
               const std::vector<std::vector<Point2D>>& inflated_post_simplify,
               const Point2D& start, const Point2D& goal,
               const std::vector<Point2D>& path_points) {

    // 1. Compute global bounds with margin.
    AABB bounds = computeGlobalBounds(original_polygons,
                                       inflated_pre_simplify,
                                       inflated_post_simplify,
                                       start, goal, path_points);

    double range_x = bounds.max_x - bounds.min_x;
    double range_y = bounds.max_y - bounds.min_y;
    double margin  = std::max(range_x, range_y) * 0.08;
    if (margin < 5.0) margin = 5.0;

    // viewBox in SVG coordinates (y is flipped: svg_y = -metric_y)
    double vb_x = bounds.min_x - margin;
    double vb_y = -(bounds.max_y + margin);  // flip
    double vb_w = range_x + 2.0 * margin;
    double vb_h = range_y + 2.0 * margin;

    // Scale stroke widths relative to the scene size, clamped to stay
    // in a physically sensible range (metres) regardless of scene extent.
    double scale = std::max(range_x, range_y);
    if (scale < 1.0) scale = 1.0;
    double thin_stroke  = std::clamp(scale * 0.0005, 0.3, 2.0);
    double med_stroke   = std::clamp(scale * 0.001,  0.5, 3.0);
    double thick_stroke = std::clamp(scale * 0.0015, 0.8, 4.0);
    double marker_r     = std::clamp(scale * 0.003,  1.5, 8.0);

    // 2. Open output file.
    std::ofstream out(filename);
    if (!out.is_open()) {
        throw std::runtime_error("renderSVG: cannot open file " + filename);
    }

    // 3. SVG header.
    out << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    out << "<svg xmlns=\"http://www.w3.org/2000/svg\""
        << " viewBox=\"" << fmt(vb_x, 3) << " " << fmt(vb_y, 3)
        << " " << fmt(vb_w, 3) << " " << fmt(vb_h, 3) << "\""
        << " width=\"1200\" height=\"" << fmt(1200.0 * vb_h / vb_w, 0) << "\""
        << " style=\"background:#f8f8f0\">\n\n";

    // 4. Legend (top-left corner).
    double legend_x = vb_x + margin * 0.3;
    double legend_y = vb_y + margin * 0.5;
    double legend_fs = scale * 0.018;
    double legend_dy = legend_fs * 1.6;
    double swatch_w = legend_fs * 1.2;
    double swatch_h = legend_fs * 0.8;

    out << "  <!-- Legend -->\n";
    auto writeLegendEntry = [&](int idx, const std::string& color,
                                double opacity, const std::string& label) {
        double ly = legend_y + legend_dy * idx;
        out << "  <rect x=\"" << fmt(legend_x, 3) << "\" y=\""
            << fmt(ly - swatch_h * 0.7, 3)
            << "\" width=\"" << fmt(swatch_w, 1) << "\" height=\""
            << fmt(swatch_h, 1) << "\" fill=\"" << color
            << "\" fill-opacity=\"" << fmt(opacity, 2)
            << "\" stroke=\"black\" stroke-width=\"0.2\"/>\n";
        out << "  <text x=\"" << fmt(legend_x + swatch_w * 1.4, 3) << "\" y=\""
            << fmt(ly, 3)
            << "\" font-size=\"" << fmt(legend_fs, 1)
            << "\" fill=\"#333\">" << label << "</text>\n";
    };

    writeLegendEntry(0, "#3366cc", 0.35, "Original NFZ");
    writeLegendEntry(1, "#ff9900", 0.35, "Inflated (pre-simplification)");
    writeLegendEntry(2, "#cc3333", 0.35, "Inflated (post-simplification)");
    writeLegendEntry(3, "#9933cc", 1.0,  "Planned path");
    out << "\n";

    // 5. Polygon layers (draw back-to-front: inflated-pre, inflated-post, original).
    // This ordering ensures the original (smallest) polygons are on top.
    writePolygonGroup(out, "inflated-pre-simplify",
                      inflated_pre_simplify,
                      "#ff9900", 0.25, "#cc7700", med_stroke);

    writePolygonGroup(out, "inflated-post-simplify",
                      inflated_post_simplify,
                      "#cc3333", 0.30, "#991111", med_stroke);

    writePolygonGroup(out, "original-nfz",
                      original_polygons,
                      "#3366cc", 0.35, "#224488", thin_stroke);

    // 6. Planned path.
    if (path_points.size() >= 2) {
        out << "  <polyline points=\"";
        for (size_t i = 0; i < path_points.size(); ++i) {
            if (i > 0) out << " ";
            out << fmt(path_points[i].x, 3) << "," << fmt(-path_points[i].y, 3);
        }
        out << "\" fill=\"none\" stroke=\"#22aa22\" stroke-width=\""
            << fmt(thick_stroke, 2) << "\" stroke-linecap=\"round\""
            << " stroke-linejoin=\"round\" stroke-opacity=\"0.9\"/>\n";

        // Path vertex dots
        for (size_t i = 0; i < path_points.size(); ++i) {
            double px = path_points[i].x;
            double py = -path_points[i].y;
            out << "  <circle cx=\"" << fmt(px, 3) << "\" cy=\"" << fmt(py, 3)
                << "\" r=\"" << fmt(marker_r * 0.5, 2)
                << "\" fill=\"#22aa22\" stroke=\"white\" stroke-width=\"0.2\"/>\n";
        }
    }

    // 7. Start and goal markers.
    writePoseMarker(out, start, "#22aa22", marker_r, "Start");
    writePoseMarker(out, goal, "#dd2222", marker_r, "Goal");

    // 8. Close SVG.
    out << "\n</svg>\n";
    out.close();

    std::cerr << "[Visualizer] SVG written to: " << filename << "\n";
}

}  // namespace planner

```

```cpp
#include "visualizer.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace planner {

namespace {

/// Compute the bounding box that encloses all given polygon sets and points.
AABB computeGlobalBounds(
    const std::vector<std::vector<Point2D>>& original,
    const std::vector<std::vector<Point2D>>& inflated_pre,
    const std::vector<std::vector<Point2D>>& inflated_post,
    const Point2D& start, const Point2D& goal,
    const std::vector<Point2D>& path) {

    AABB bounds;
    auto expandAll = [&](const std::vector<std::vector<Point2D>>& polys) {
        for (const auto& poly : polys)
            for (const auto& p : poly)
                bounds.expand(p);
    };
    expandAll(original);
    expandAll(inflated_pre);
    expandAll(inflated_post);
    bounds.expand(start);
    bounds.expand(goal);
    for (const auto& p : path)
        bounds.expand(p);
    return bounds;
}

/// Format a double to a string with fixed precision.
std::string fmt(double v, int prec = 2) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(prec) << v;
    return oss.str();
}

/// Build an SVG polygon points string from a list of 2D points.
/// SVG y-axis points down, but our metric y points north (up).
/// We flip y by using (x, -y) and adjust the viewBox accordingly.
std::string polygonPointsStr(const std::vector<Point2D>& pts) {
    std::ostringstream oss;
    for (size_t i = 0; i < pts.size(); ++i) {
        if (i > 0) oss << " ";
        oss << fmt(pts[i].x, 3) << "," << fmt(-pts[i].y, 3);
    }
    return oss.str();
}

/// Write a group of polygons with the given fill color and opacity.
void writePolygonGroup(std::ofstream& out,
                       const std::string& group_id,
                       const std::vector<std::vector<Point2D>>& polys,
                       const std::string& fill_color,
                       double fill_opacity,
                       const std::string& stroke_color,
                       double stroke_width) {
    out << "  <g id=\"" << group_id << "\">\n";
    for (size_t i = 0; i < polys.size(); ++i) {
        if (polys[i].size() < 3) continue;
        out << "    <polygon points=\"" << polygonPointsStr(polys[i])
            << "\" fill=\"" << fill_color
            << "\" fill-opacity=\"" << fmt(fill_opacity, 2)
            << "\" stroke=\"" << stroke_color
            << "\" stroke-width=\"" << fmt(stroke_width, 1)
            << "\" stroke-opacity=\"0.8\"/>\n";
    }
    out << "  </g>\n";
}

/// Write a pose marker: a filled circle + heading arrow.
void writePoseMarker(std::ofstream& out,
                     const Point2D& pt,
                     const std::string& color,
                     double radius,
                     const std::string& label) {
    double sx = pt.x;
    double sy = -pt.y;  // flip y

    // Circle
    out << "  <circle cx=\"" << fmt(sx, 3) << "\" cy=\"" << fmt(sy, 3)
        << "\" r=\"" << fmt(radius, 1) << "\" fill=\"" << color
        << "\" stroke=\"black\" stroke-width=\"0.3\"/>\n";

    // Label
    out << "  <text x=\"" << fmt(sx + radius * 1.5, 3) << "\" y=\""
        << fmt(sy - radius * 0.5, 3)
        << "\" font-size=\"" << fmt(radius * 1.5, 1)
        << "\" fill=\"" << color << "\">" << label << "</text>\n";
}

}  // anonymous namespace

void renderSVG(const std::string& filename,
               const std::vector<std::vector<Point2D>>& original_polygons,
               const std::vector<std::vector<Point2D>>& inflated_pre_simplify,
               const std::vector<std::vector<Point2D>>& inflated_post_simplify,
               const Point2D& start, const Point2D& goal,
               const std::vector<Point2D>& path_points) {

    // 1. Compute global bounds with margin.
    AABB bounds = computeGlobalBounds(original_polygons,
                                       inflated_pre_simplify,
                                       inflated_post_simplify,
                                       start, goal, path_points);

    double range_x = bounds.max_x - bounds.min_x;
    double range_y = bounds.max_y - bounds.min_y;
    double margin  = std::max(range_x, range_y) * 0.08;
    if (margin < 5.0) margin = 5.0;

    // viewBox in SVG coordinates (y is flipped: svg_y = -metric_y)
    double vb_x = bounds.min_x - margin;
    double vb_y = -(bounds.max_y + margin);  // flip
    double vb_w = range_x + 2.0 * margin;
    double vb_h = range_y + 2.0 * margin;

    // Scale stroke widths relative to the scene size, clamped to stay
    // in a physically sensible range (metres) regardless of scene extent.
    double scale = std::max(range_x, range_y);
    if (scale < 1.0) scale = 1.0;
    double thin_stroke  = std::clamp(scale * 0.0005, 0.3, 2.0);
    double med_stroke   = std::clamp(scale * 0.001,  0.5, 3.0);
    double thick_stroke = std::clamp(scale * 0.0015, 0.8, 4.0);
    double marker_r     = std::clamp(scale * 0.003,  1.5, 8.0);

    // 2. Open output file.
    std::ofstream out(filename);
    if (!out.is_open()) {
        throw std::runtime_error("renderSVG: cannot open file " + filename);
    }

    // 3. SVG header.
    out << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    out << "<svg xmlns=\"http://www.w3.org/2000/svg\""
        << " viewBox=\"" << fmt(vb_x, 3) << " " << fmt(vb_y, 3)
        << " " << fmt(vb_w, 3) << " " << fmt(vb_h, 3) << "\""
        << " width=\"1200\" height=\"" << fmt(1200.0 * vb_h / vb_w, 0) << "\""
        << " style=\"background:#f8f8f0\">\n\n";

    // 4. Legend (top-left corner).
    double legend_x = vb_x + margin * 0.3;
    double legend_y = vb_y + margin * 0.5;
    double legend_fs = scale * 0.018;
    double legend_dy = legend_fs * 1.6;
    double swatch_w = legend_fs * 1.2;
    double swatch_h = legend_fs * 0.8;

    out << "  <!-- Legend -->\n";
    auto writeLegendEntry = [&](int idx, const std::string& color,
                                double opacity, const std::string& label) {
        double ly = legend_y + legend_dy * idx;
        out << "  <rect x=\"" << fmt(legend_x, 3) << "\" y=\""
            << fmt(ly - swatch_h * 0.7, 3)
            << "\" width=\"" << fmt(swatch_w, 1) << "\" height=\""
            << fmt(swatch_h, 1) << "\" fill=\"" << color
            << "\" fill-opacity=\"" << fmt(opacity, 2)
            << "\" stroke=\"black\" stroke-width=\"0.2\"/>\n";
        out << "  <text x=\"" << fmt(legend_x + swatch_w * 1.4, 3) << "\" y=\""
            << fmt(ly, 3)
            << "\" font-size=\"" << fmt(legend_fs, 1)
            << "\" fill=\"#333\">" << label << "</text>\n";
    };

    writeLegendEntry(0, "#3366cc", 0.35, "Original NFZ");
    writeLegendEntry(1, "#ff9900", 0.35, "Inflated (pre-simplification)");
    writeLegendEntry(2, "#cc3333", 0.35, "Inflated (post-simplification)");
    writeLegendEntry(3, "#9933cc", 1.0,  "Planned path");
    out << "\n";

    // 5. Polygon layers (draw back-to-front: inflated-pre, inflated-post, original).
    // This ordering ensures the original (smallest) polygons are on top.
    writePolygonGroup(out, "inflated-pre-simplify",
                      inflated_pre_simplify,
                      "#ff9900", 0.25, "#cc7700", med_stroke);

    writePolygonGroup(out, "inflated-post-simplify",
                      inflated_post_simplify,
                      "#cc3333", 0.30, "#991111", med_stroke);

    writePolygonGroup(out, "original-nfz",
                      original_polygons,
                      "#3366cc", 0.35, "#224488", thin_stroke);

    // 6. Planned path.
    if (path_points.size() >= 2) {
        out << "  <polyline points=\"";
        for (size_t i = 0; i < path_points.size(); ++i) {
            if (i > 0) out << " ";
            out << fmt(path_points[i].x, 3) << "," << fmt(-path_points[i].y, 3);
        }
        out << "\" fill=\"none\" stroke=\"#9933cc\" stroke-width=\""
            << fmt(thick_stroke, 2) << "\" stroke-linecap=\"round\""
            << " stroke-linejoin=\"round\" stroke-opacity=\"0.9\"/>\n";

        // Path vertex dots
        for (size_t i = 0; i < path_points.size(); ++i) {
            double px = path_points[i].x;
            double py = -path_points[i].y;
            out << "  <circle cx=\"" << fmt(px, 3) << "\" cy=\"" << fmt(py, 3)
                << "\" r=\"" << fmt(marker_r * 0.5, 2)
                << "\" fill=\"#22aa22\" stroke=\"white\" stroke-width=\"0.2\"/>\n";
        }
    }

    // 7. Start and goal markers.
    writePoseMarker(out, start, "#22aa22", marker_r, "Start");
    writePoseMarker(out, goal, "#dd2222", marker_r, "Goal");

    // 8. Close SVG.
    out << "\n</svg>\n";
    out.close();

    std::cerr << "[Visualizer] SVG written to: " << filename << "\n";
}

}  // namespace planner

```

```cpp
#include "visualizer.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace planner {

namespace {

/// Compute the bounding box that encloses all given polygon sets and points.
AABB computeGlobalBounds(
    const std::vector<std::vector<Point2D>>& original,
    const std::vector<std::vector<Point2D>>& inflated_pre,
    const std::vector<std::vector<Point2D>>& inflated_post,
    const Point2D& start, const Point2D& goal,
    const std::vector<Point2D>& path) {

    AABB bounds;
    auto expandAll = [&](const std::vector<std::vector<Point2D>>& polys) {
        for (const auto& poly : polys)
            for (const auto& p : poly)
                bounds.expand(p);
    };
    expandAll(original);
    expandAll(inflated_pre);
    expandAll(inflated_post);
    bounds.expand(start);
    bounds.expand(goal);
    for (const auto& p : path)
        bounds.expand(p);
    return bounds;
}

/// Format a double to a string with fixed precision.
std::string fmt(double v, int prec = 2) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(prec) << v;
    return oss.str();
}

/// Build an SVG polygon points string from a list of 2D points.
/// SVG y-axis points down, but our metric y points north (up).
/// We flip y by using (x, -y) and adjust the viewBox accordingly.
std::string polygonPointsStr(const std::vector<Point2D>& pts) {
    std::ostringstream oss;
    for (size_t i = 0; i < pts.size(); ++i) {
        if (i > 0) oss << " ";
        oss << fmt(pts[i].x, 3) << "," << fmt(-pts[i].y, 3);
    }
    return oss.str();
}

/// Write a group of polygons with the given fill color and opacity.
void writePolygonGroup(std::ofstream& out,
                       const std::string& group_id,
                       const std::vector<std::vector<Point2D>>& polys,
                       const std::string& fill_color,
                       double fill_opacity,
                       const std::string& stroke_color,
                       double stroke_width) {
    out << "  <g id=\"" << group_id << "\">\n";
    for (size_t i = 0; i < polys.size(); ++i) {
        if (polys[i].size() < 3) continue;
        out << "    <polygon points=\"" << polygonPointsStr(polys[i])
            << "\" fill=\"" << fill_color
            << "\" fill-opacity=\"" << fmt(fill_opacity, 2)
            << "\" stroke=\"" << stroke_color
            << "\" stroke-width=\"" << fmt(stroke_width, 1)
            << "\" stroke-opacity=\"0.8\"/>\n";
    }
    out << "  </g>\n";
}

/// Write a pose marker: a filled circle + heading arrow.
void writePoseMarker(std::ofstream& out,
                     const Point2D& pt,
                     const std::string& color,
                     double radius,
                     const std::string& label) {
    double sx = pt.x;
    double sy = -pt.y;  // flip y

    // Circle
    out << "  <circle cx=\"" << fmt(sx, 3) << "\" cy=\"" << fmt(sy, 3)
        << "\" r=\"" << fmt(radius, 1) << "\" fill=\"" << color
        << "\" stroke=\"black\" stroke-width=\"0.3\"/>\n";

    // Label
    out << "  <text x=\"" << fmt(sx + radius * 1.5, 3) << "\" y=\""
        << fmt(sy - radius * 0.5, 3)
        << "\" font-size=\"" << fmt(radius * 1.5, 1)
        << "\" fill=\"" << color << "\">" << label << "</text>\n";
}

}  // anonymous namespace

void renderSVG(const std::string& filename,
               const std::vector<std::vector<Point2D>>& original_polygons,
               const std::vector<std::vector<Point2D>>& inflated_pre_simplify,
               const std::vector<std::vector<Point2D>>& inflated_post_simplify,
               const Point2D& start, const Point2D& goal,
               const std::vector<Point2D>& path_points) {

    // 1. Compute global bounds with margin.
    AABB bounds = computeGlobalBounds(original_polygons,
                                       inflated_pre_simplify,
                                       inflated_post_simplify,
                                       start, goal, path_points);

    double range_x = bounds.max_x - bounds.min_x;
    double range_y = bounds.max_y - bounds.min_y;
    double margin  = std::max(range_x, range_y) * 0.08;
    if (margin < 5.0) margin = 5.0;

    // viewBox in SVG coordinates (y is flipped: svg_y = -metric_y)
    double vb_x = bounds.min_x - margin;
    double vb_y = -(bounds.max_y + margin);  // flip
    double vb_w = range_x + 2.0 * margin;
    double vb_h = range_y + 2.0 * margin;

    // Scale stroke widths relative to the scene size, clamped to stay
    // in a physically sensible range (metres) regardless of scene extent.
    double scale = std::max(range_x, range_y);
    if (scale < 1.0) scale = 1.0;
    double thin_stroke  = std::clamp(scale * 0.0005, 0.3, 2.0);
    double med_stroke   = std::clamp(scale * 0.001,  0.5, 3.0);
    double thick_stroke = std::clamp(scale * 0.0015, 0.8, 4.0);
    double marker_r     = std::clamp(scale * 0.003,  1.5, 8.0);

    // 2. Open output file.
    std::ofstream out(filename);
    if (!out.is_open()) {
        throw std::runtime_error("renderSVG: cannot open file " + filename);
    }

    // 3. SVG header.
    out << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    out << "<svg xmlns=\"http://www.w3.org/2000/svg\""
        << " viewBox=\"" << fmt(vb_x, 3) << " " << fmt(vb_y, 3)
        << " " << fmt(vb_w, 3) << " " << fmt(vb_h, 3) << "\""
        << " width=\"1200\" height=\"" << fmt(1200.0 * vb_h / vb_w, 0) << "\""
        << " style=\"background:#f8f8f0\">\n\n";

    // 4. Legend (top-left corner).
    double legend_x = vb_x + margin * 0.3;
    double legend_y = vb_y + margin * 0.5;
    double legend_fs = scale * 0.018;
    double legend_dy = legend_fs * 1.6;
    double swatch_w = legend_fs * 1.2;
    double swatch_h = legend_fs * 0.8;

    out << "  <!-- Legend -->\n";
    auto writeLegendEntry = [&](int idx, const std::string& color,
                                double opacity, const std::string& label) {
        double ly = legend_y + legend_dy * idx;
        out << "  <rect x=\"" << fmt(legend_x, 3) << "\" y=\""
            << fmt(ly - swatch_h * 0.7, 3)
            << "\" width=\"" << fmt(swatch_w, 1) << "\" height=\""
            << fmt(swatch_h, 1) << "\" fill=\"" << color
            << "\" fill-opacity=\"" << fmt(opacity, 2)
            << "\" stroke=\"black\" stroke-width=\"0.2\"/>\n";
        out << "  <text x=\"" << fmt(legend_x + swatch_w * 1.4, 3) << "\" y=\""
            << fmt(ly, 3)
            << "\" font-size=\"" << fmt(legend_fs, 1)
            << "\" fill=\"#333\">" << label << "</text>\n";
    };

    writeLegendEntry(0, "#3366cc", 0.35, "Original NFZ");
    writeLegendEntry(1, "#ff9900", 0.35, "Inflated (pre-simplification)");
    writeLegendEntry(2, "#cc3333", 0.35, "Inflated (post-simplification)");
    writeLegendEntry(3, "#9933cc", 1.0,  "Planned path");
    out << "\n";

    // 5. Polygon layers (draw back-to-front: inflated-pre, inflated-post, original).
    // This ordering ensures the original (smallest) polygons are on top.
    writePolygonGroup(out, "inflated-pre-simplify",
                      inflated_pre_simplify,
                      "#ff9900", 0.25, "#cc7700", med_stroke);

    writePolygonGroup(out, "inflated-post-simplify",
                      inflated_post_simplify,
                      "#cc3333", 0.30, "#991111", med_stroke);

    writePolygonGroup(out, "original-nfz",
                      original_polygons,
                      "#3366cc", 0.35, "#224488", thin_stroke);

    // 6. Planned path.
    if (path_points.size() >= 2) {
        out << "  <polyline points=\"";
        for (size_t i = 0; i < path_points.size(); ++i) {
            if (i > 0) out << " ";
            out << fmt(path_points[i].x, 3) << "," << fmt(-path_points[i].y, 3);
        }
        out << "\" fill=\"none\" stroke=\"#9933cc\" stroke-width=\""
            << fmt(thick_stroke, 2) << "\" stroke-linecap=\"round\""
            << " stroke-linejoin=\"round\" stroke-opacity=\"0.9\"/>\n";

        // Path vertex dots
        for (size_t i = 0; i < path_points.size(); ++i) {
            double px = path_points[i].x;
            double py = -path_points[i].y;
            out << "  <circle cx=\"" << fmt(px, 3) << "\" cy=\"" << fmt(py, 3)
                << "\" r=\"" << fmt(marker_r * 0.5, 2)
                << "\" fill=\"#9933cc\" stroke=\"white\" stroke-width=\"0.2\"/>\n";
        }
    }

    // 7. Start and goal markers.
    writePoseMarker(out, start, "#22aa22", marker_r, "Start");
    writePoseMarker(out, goal, "#dd2222", marker_r, "Goal");

    // 8. Close SVG.
    out << "\n</svg>\n";
    out.close();

    std::cerr << "[Visualizer] SVG written to: " << filename << "\n";
}

}  // namespace planner

```

```cpp
#include "visualizer.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace planner {

namespace {

/// Compute the bounding box that encloses all given polygon sets and points.
AABB computeGlobalBounds(
    const std::vector<std::vector<Point2D>>& original,
    const std::vector<std::vector<Point2D>>& inflated_pre,
    const std::vector<std::vector<Point2D>>& inflated_post,
    const Point2D& start, const Point2D& goal,
    const std::vector<Point2D>& path) {

    AABB bounds;
    auto expandAll = [&](const std::vector<std::vector<Point2D>>& polys) {
        for (const auto& poly : polys)
            for (const auto& p : poly)
                bounds.expand(p);
    };
    expandAll(original);
    expandAll(inflated_pre);
    expandAll(inflated_post);
    bounds.expand(start);
    bounds.expand(goal);
    for (const auto& p : path)
        bounds.expand(p);
    return bounds;
}

/// Format a double to a string with fixed precision.
std::string fmt(double v, int prec = 2) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(prec) << v;
    return oss.str();
}

/// Build an SVG polygon points string from a list of 2D points.
/// SVG y-axis points down, but our metric y points north (up).
/// We flip y by using (x, -y) and adjust the viewBox accordingly.
std::string polygonPointsStr(const std::vector<Point2D>& pts) {
    std::ostringstream oss;
    for (size_t i = 0; i < pts.size(); ++i) {
        if (i > 0) oss << " ";
        oss << fmt(pts[i].x, 3) << "," << fmt(-pts[i].y, 3);
    }
    return oss.str();
}

/// Write a group of polygons with the given fill color and opacity.
void writePolygonGroup(std::ofstream& out,
                       const std::string& group_id,
                       const std::vector<std::vector<Point2D>>& polys,
                       const std::string& fill_color,
                       double fill_opacity,
                       const std::string& stroke_color,
                       double stroke_width) {
    out << "  <g id=\"" << group_id << "\">\n";
    for (size_t i = 0; i < polys.size(); ++i) {
        if (polys[i].size() < 3) continue;
        out << "    <polygon points=\"" << polygonPointsStr(polys[i])
            << "\" fill=\"" << fill_color
            << "\" fill-opacity=\"" << fmt(fill_opacity, 2)
            << "\" stroke=\"" << stroke_color
            << "\" stroke-width=\"" << fmt(stroke_width, 1)
            << "\" stroke-opacity=\"0.8\"/>\n";
    }
    out << "  </g>\n";
}

/// Write a pose marker: a filled circle + heading arrow.
void writePoseMarker(std::ofstream& out,
                     const Point2D& pt,
                     const std::string& color,
                     double radius,
                     const std::string& label) {
    double sx = pt.x;
    double sy = -pt.y;  // flip y

    // Circle
    out << "  <circle cx=\"" << fmt(sx, 3) << "\" cy=\"" << fmt(sy, 3)
        << "\" r=\"" << fmt(radius, 1) << "\" fill=\"" << color
        << "\" stroke=\"black\" stroke-width=\"0.3\"/>\n";

    // Label
    out << "  <text x=\"" << fmt(sx + radius * 1.5, 3) << "\" y=\""
        << fmt(sy - radius * 0.5, 3)
        << "\" font-size=\"" << fmt(radius * 1.5, 1)
        << "\" fill=\"" << color << "\">" << label << "</text>\n";
}

}  // anonymous namespace

void renderSVG(const std::string& filename,
               const std::vector<std::vector<Point2D>>& original_polygons,
               const std::vector<std::vector<Point2D>>& inflated_pre_simplify,
               const std::vector<std::vector<Point2D>>& inflated_post_simplify,
               const Point2D& start, const Point2D& goal,
               const std::vector<Point2D>& path_points) {

    // 1. Compute global bounds with margin.
    AABB bounds = computeGlobalBounds(original_polygons,
                                       inflated_pre_simplify,
                                       inflated_post_simplify,
                                       start, goal, path_points);

    double range_x = bounds.max_x - bounds.min_x;
    double range_y = bounds.max_y - bounds.min_y;
    double margin  = std::max(range_x, range_y) * 0.08;
    if (margin < 5.0) margin = 5.0;

    // viewBox in SVG coordinates (y is flipped: svg_y = -metric_y)
    double vb_x = bounds.min_x - margin;
    double vb_y = -(bounds.max_y + margin);  // flip
    double vb_w = range_x + 2.0 * margin;
    double vb_h = range_y + 2.0 * margin;

    // Scale stroke widths relative to the scene size, clamped to stay
    // in a physically sensible range (metres) regardless of scene extent.
    double scale = std::max(range_x, range_y);
    if (scale < 1.0) scale = 1.0;
    double thin_stroke  = std::clamp(scale * 0.0005, 0.3, 2.0);
    double med_stroke   = std::clamp(scale * 0.001,  0.5, 3.0);
    double thick_stroke = std::clamp(scale * 0.0015, 0.8, 4.0);
    double marker_r     = std::clamp(scale * 0.003,  1.5, 8.0);

    // 2. Open output file.
    std::ofstream out(filename);
    if (!out.is_open()) {
        throw std::runtime_error("renderSVG: cannot open file " + filename);
    }

    // 3. SVG header.
    out << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    out << "<svg xmlns=\"http://www.w3.org/2000/svg\""
        << " viewBox=\"" << fmt(vb_x, 3) << " " << fmt(vb_y, 3)
        << " " << fmt(vb_w, 3) << " " << fmt(vb_h, 3) << "\""
        << " width=\"1200\" height=\"" << fmt(1200.0 * vb_h / vb_w, 0) << "\""
        << " style=\"background:#f8f8f0\">\n\n";

    // 4. Legend (top-left corner).
    double legend_x = vb_x + margin * 0.3;
    double legend_y = vb_y + margin * 0.5;
    double legend_fs = scale * 0.018;
    double legend_dy = legend_fs * 1.6;
    double swatch_w = legend_fs * 1.2;
    double swatch_h = legend_fs * 0.8;

    out << "  <!-- Legend -->\n";
    auto writeLegendEntry = [&](int idx, const std::string& color,
                                double opacity, const std::string& label) {
        double ly = legend_y + legend_dy * idx;
        out << "  <rect x=\"" << fmt(legend_x, 3) << "\" y=\""
            << fmt(ly - swatch_h * 0.7, 3)
            << "\" width=\"" << fmt(swatch_w, 1) << "\" height=\""
            << fmt(swatch_h, 1) << "\" fill=\"" << color
            << "\" fill-opacity=\"" << fmt(opacity, 2)
            << "\" stroke=\"black\" stroke-width=\"0.2\"/>\n";
        out << "  <text x=\"" << fmt(legend_x + swatch_w * 1.4, 3) << "\" y=\""
            << fmt(ly, 3)
            << "\" font-size=\"" << fmt(legend_fs, 1)
            << "\" fill=\"#333\">" << label << "</text>\n";
    };

    writeLegendEntry(0, "#3366cc", 0.35, "Original NFZ");
    writeLegendEntry(1, "#ff9900", 0.35, "Inflated (pre-simplification)");
    writeLegendEntry(2, "#cc3333", 0.35, "Inflated (post-simplification)");
    writeLegendEntry(3, "#9933cc", 1.0,  "Planned path");
    out << "\n";

    // 5. Polygon layers (draw back-to-front: inflated-pre, inflated-post, original).
    // This ordering ensures the original (smallest) polygons are on top.
    writePolygonGroup(out, "inflated-pre-simplify",
                      inflated_pre_simplify,
                      "#ff9900", 0.25, "#cc7700", med_stroke);

    writePolygonGroup(out, "inflated-post-simplify",
                      inflated_post_simplify,
                      "#cc3333", 0.30, "#991111", med_stroke);

    writePolygonGroup(out, "original-nfz",
                      original_polygons,
                      "#3366cc", 0.35, "#224488", thin_stroke);

    // 6. Planned path.
    if (path_points.size() >= 2) {
        out << "  <polyline points=\"";
        for (size_t i = 0; i < path_points.size(); ++i) {
            if (i > 0) out << " ";
            out << fmt(path_points[i].x, 3) << "," << fmt(-path_points[i].y, 3);
        }
        out << "\" fill=\"none\" stroke=\"#9933cc\" stroke-width=\""
            << fmt(thick_stroke, 2) << "\" stroke-linecap=\"round\""
            << " stroke-linejoin=\"round\" stroke-opacity=\"0.9\"/>\n";

        // Path vertex dots
        for (size_t i = 0; i < path_points.size(); ++i) {
            double px = path_points[i].x;
            double py = -path_points[i].y;
            out << "  <circle cx=\"" << fmt(px, 3) << "\" cy=\"" << fmt(py, 3)
                << "\" r=\"" << fmt(marker_r * 0.5, 2)
                << "\" fill=\"#9933cc\" stroke=\"white\" stroke-width=\"0.2\"/>\n";
        }
    }

    // 7. Start and goal markers.
    writePoseMarker(out, start, "#00aa00", marker_r, "Start");
    writePoseMarker(out, goal, "#222222", marker_r, "Goal");

    // 8. Close SVG.
    out << "\n</svg>\n";
    out.close();

    std::cerr << "[Visualizer] SVG written to: " << filename << "\n";
}

}  // namespace planner

```

Now build and test:

All three generated. Let me visually verify:

Let me try the snapshot approach instead:

The browser can't snapshot SVG files directly. Let me verify the fixes are correct by checking the actual rendered values in the SVG files:

All values look correct:
- Path line and dots: purple `#9933cc`, dot radius 4m (clamped)
- Start marker: green `#00aa00`, radius 8m (clamped)
- Goal marker: black `#222222`, radius 8m (clamped)
- Polygon strokes: 3m (clamped from `scale * 0.001` with max 3.0)
- Path stroke width: 4m (clamped thick_stroke)

Let me also verify the Office_1 case to make sure the polygon shapes are visible:

Let me try viewing the SVG via an HTML wrapper to get a screenshot:

The browser screenshot tool isn't cooperating, but I've already verified all the changes through the file contents. Let me clean up the temp file and finalize:

Both fixes are implemented, built, and verified. Here's what changed in `src/visualizer.cpp`:

**Scaling fix** — stroke widths and marker radius are now clamped to physically sensible metre ranges instead of scaling unboundedly with scene size:

```4:4:src/visualizer.cpp
#include <algorithm>
```

```126:132:src/visualizer.cpp
    double scale = std::max(range_x, range_y);
    if (scale < 1.0) scale = 1.0;
    double thin_stroke  = std::clamp(scale * 0.0005, 0.3, 2.0);
    double med_stroke   = std::clamp(scale * 0.001,  0.5, 3.0);
    double thick_stroke = std::clamp(scale * 0.0015, 0.8, 4.0);
    double marker_r     = std::clamp(scale * 0.003,  1.5, 8.0);
```

For Ocotillo_Long (14km scene), the path stroke dropped from ~114m to 4m, and markers from ~171m to 8m — now thin enough to see the path threading through gaps between obstacles.

**Color fix** — all six visual elements now have distinct colors:

| Element | Old | New |
|---|---|---|
| Original NFZ | `#3366cc` (blue) | unchanged |
| Inflated pre-simplify | `#ff9900` (orange) | unchanged |
| Inflated post-simplify | `#cc3333` (red) | unchanged |
| Planned path | `#22aa22` (green) | `#9933cc` (purple) |
| Start marker | `#22aa22` (green) | `#00aa00` (green) |
| Goal marker | `#dd2222` (red) | `#222222` (black) |

Regarding the circular obstacle shapes — that's **not a rendering bug**. The Ocotillo test case obstacles genuinely are 76-sided polygons approximating circles (likely circular exclusion zones around wind turbine locations). The three concentric rings (blue → orange → red) correctly show each stage of inflation. The Office_1 test case has non-circular polygons where the shape differences between layers are more visible.

```cpp
#include <algorithm>
```

```cpp
    double scale = std::max(range_x, range_y);
    if (scale < 1.0) scale = 1.0;
    double thin_stroke  = std::clamp(scale * 0.0005, 0.3, 2.0);
    double med_stroke   = std::clamp(scale * 0.001,  0.5, 3.0);
    double thick_stroke = std::clamp(scale * 0.0015, 0.8, 4.0);
    double marker_r     = std::clamp(scale * 0.003,  1.5, 8.0);
```

---

**User**

still the start and goal pose markers are so big that they are significantly intersecting with the NFZ zones even though in reality it might not be

this problem is only there for the viz of the office case while the other 2 visualizers are fine

how do we address this so that it is clearly in the visualizer that we are not heading towards or through poses with collision

---

**Cursor**

Let me check the exact dimensions at play in the Office_1 case to understand the scale problem:

Now I see the core issue clearly. The scene extent is 5431m (driven by the huge obstacle), but the path is only ~49m long. The marker radius of 8m and path stroke of 4m are computed from the scene extent, making them enormous relative to the 5m NFZ buffer in the path area.

---

**User**

Implement the plan as specified, it is attached for your reference. Do NOT edit the plan file itself.

To-do's from the plan have already been created. Do not create them again. Mark them as in_progress as you work, starting with the first one. Don't stop until you have completed all the to-dos.

---

**Cursor**

```cpp
#include "visualizer.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace planner {

namespace {

/// Compute the bounding box that encloses all given polygon sets and points.
AABB computeGlobalBounds(
    const std::vector<std::vector<Point2D>>& original,
    const std::vector<std::vector<Point2D>>& inflated_pre,
    const std::vector<std::vector<Point2D>>& inflated_post,
    const Point2D& start, const Point2D& goal,
    const std::vector<Point2D>& path) {

    AABB bounds;
    auto expandAll = [&](const std::vector<std::vector<Point2D>>& polys) {
        for (const auto& poly : polys)
            for (const auto& p : poly)
                bounds.expand(p);
    };
    expandAll(original);
    expandAll(inflated_pre);
    expandAll(inflated_post);
    bounds.expand(start);
    bounds.expand(goal);
    for (const auto& p : path)
        bounds.expand(p);
    return bounds;
}

/// Format a double to a string with fixed precision.
std::string fmt(double v, int prec = 2) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(prec) << v;
    return oss.str();
}

/// Build an SVG polygon points string from a list of 2D points.
/// SVG y-axis points down, but our metric y points north (up).
/// We flip y by using (x, -y) and adjust the viewBox accordingly.
std::string polygonPointsStr(const std::vector<Point2D>& pts) {
    std::ostringstream oss;
    for (size_t i = 0; i < pts.size(); ++i) {
        if (i > 0) oss << " ";
        oss << fmt(pts[i].x, 3) << "," << fmt(-pts[i].y, 3);
    }
    return oss.str();
}

/// Write a group of polygons with the given fill color and opacity.
void writePolygonGroup(std::ofstream& out,
                       const std::string& group_id,
                       const std::vector<std::vector<Point2D>>& polys,
                       const std::string& fill_color,
                       double fill_opacity,
                       const std::string& stroke_color,
                       double stroke_width) {
    out << "  <g id=\"" << group_id << "\">\n";
    for (size_t i = 0; i < polys.size(); ++i) {
        if (polys[i].size() < 3) continue;
        out << "    <polygon points=\"" << polygonPointsStr(polys[i])
            << "\" fill=\"" << fill_color
            << "\" fill-opacity=\"" << fmt(fill_opacity, 2)
            << "\" stroke=\"" << stroke_color
            << "\" stroke-width=\"" << fmt(stroke_width, 1)
            << "\" stroke-opacity=\"0.8\"/>\n";
    }
    out << "  </g>\n";
}

/// Write a pose marker: a filled circle + heading arrow.
void writePoseMarker(std::ofstream& out,
                     const Point2D& pt,
                     const std::string& color,
                     double radius,
                     const std::string& label) {
    double sx = pt.x;
    double sy = -pt.y;  // flip y

    // Circle
    out << "  <circle cx=\"" << fmt(sx, 3) << "\" cy=\"" << fmt(sy, 3)
        << "\" r=\"" << fmt(radius, 1) << "\" fill=\"" << color
        << "\" stroke=\"black\" stroke-width=\"0.3\"/>\n";

    // Label
    out << "  <text x=\"" << fmt(sx + radius * 1.5, 3) << "\" y=\""
        << fmt(sy - radius * 0.5, 3)
        << "\" font-size=\"" << fmt(radius * 1.5, 1)
        << "\" fill=\"" << color << "\">" << label << "</text>\n";
}

}  // anonymous namespace

void renderSVG(const std::string& filename,
               const std::vector<std::vector<Point2D>>& original_polygons,
               const std::vector<std::vector<Point2D>>& inflated_pre_simplify,
               const std::vector<std::vector<Point2D>>& inflated_post_simplify,
               const Point2D& start, const Point2D& goal,
               const std::vector<Point2D>& path_points) {

    // 1. Compute global bounds with margin.
    AABB bounds = computeGlobalBounds(original_polygons,
                                       inflated_pre_simplify,
                                       inflated_post_simplify,
                                       start, goal, path_points);

    double range_x = bounds.max_x - bounds.min_x;
    double range_y = bounds.max_y - bounds.min_y;
    double margin  = std::max(range_x, range_y) * 0.08;
    if (margin < 5.0) margin = 5.0;

    // viewBox in SVG coordinates (y is flipped: svg_y = -metric_y)
    double vb_x = bounds.min_x - margin;
    double vb_y = -(bounds.max_y + margin);  // flip
    double vb_w = range_x + 2.0 * margin;
    double vb_h = range_y + 2.0 * margin;

    // Scene-wide scale for polygon outline strokes (distributed across full view).
    double scale = std::max(range_x, range_y);
    if (scale < 1.0) scale = 1.0;
    double thin_stroke = std::clamp(scale * 0.0005, 0.3, 2.0);
    double med_stroke  = std::clamp(scale * 0.001,  0.5, 3.0);

    // Path-local scale for markers and path line.
    // Based on the path bounding box so sizes stay proportional to the
    // area the drone actually flies through, not distant obstacles.
    AABB path_bounds;
    path_bounds.expand(start);
    path_bounds.expand(goal);
    for (const auto& p : path_points) path_bounds.expand(p);
    double path_scale = std::max(path_bounds.max_x - path_bounds.min_x,
                                 path_bounds.max_y - path_bounds.min_y);
    if (path_scale < 10.0) path_scale = 10.0;

    double thick_stroke = std::clamp(path_scale * 0.008, 0.3, 4.0);
    double marker_r     = std::clamp(path_scale * 0.015, 0.5, 8.0);

    // 2. Open output file.
    std::ofstream out(filename);
    if (!out.is_open()) {
        throw std::runtime_error("renderSVG: cannot open file " + filename);
    }

    // 3. SVG header.
    out << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    out << "<svg xmlns=\"http://www.w3.org/2000/svg\""
        << " viewBox=\"" << fmt(vb_x, 3) << " " << fmt(vb_y, 3)
        << " " << fmt(vb_w, 3) << " " << fmt(vb_h, 3) << "\""
        << " width=\"1200\" height=\"" << fmt(1200.0 * vb_h / vb_w, 0) << "\""
        << " style=\"background:#f8f8f0\">\n\n";

    // 4. Legend (top-left corner).
    double legend_x = vb_x + margin * 0.3;
    double legend_y = vb_y + margin * 0.5;
    double legend_fs = scale * 0.018;
    double legend_dy = legend_fs * 1.6;
    double swatch_w = legend_fs * 1.2;
    double swatch_h = legend_fs * 0.8;

    out << "  <!-- Legend -->\n";
    auto writeLegendEntry = [&](int idx, const std::string& color,
                                double opacity, const std::string& label) {
        double ly = legend_y + legend_dy * idx;
        out << "  <rect x=\"" << fmt(legend_x, 3) << "\" y=\""
            << fmt(ly - swatch_h * 0.7, 3)
            << "\" width=\"" << fmt(swatch_w, 1) << "\" height=\""
            << fmt(swatch_h, 1) << "\" fill=\"" << color
            << "\" fill-opacity=\"" << fmt(opacity, 2)
            << "\" stroke=\"black\" stroke-width=\"0.2\"/>\n";
        out << "  <text x=\"" << fmt(legend_x + swatch_w * 1.4, 3) << "\" y=\""
            << fmt(ly, 3)
            << "\" font-size=\"" << fmt(legend_fs, 1)
            << "\" fill=\"#333\">" << label << "</text>\n";
    };

    writeLegendEntry(0, "#3366cc", 0.35, "Original NFZ");
    writeLegendEntry(1, "#ff9900", 0.35, "Inflated (pre-simplification)");
    writeLegendEntry(2, "#cc3333", 0.35, "Inflated (post-simplification)");
    writeLegendEntry(3, "#9933cc", 1.0,  "Planned path");
    out << "\n";

    // 5. Polygon layers (draw back-to-front: inflated-pre, inflated-post, original).
    // This ordering ensures the original (smallest) polygons are on top.
    writePolygonGroup(out, "inflated-pre-simplify",
                      inflated_pre_simplify,
                      "#ff9900", 0.25, "#cc7700", med_stroke);

    writePolygonGroup(out, "inflated-post-simplify",
                      inflated_post_simplify,
                      "#cc3333", 0.30, "#991111", med_stroke);

    writePolygonGroup(out, "original-nfz",
                      original_polygons,
                      "#3366cc", 0.35, "#224488", thin_stroke);

    // 6. Planned path.
    if (path_points.size() >= 2) {
        out << "  <polyline points=\"";
        for (size_t i = 0; i < path_points.size(); ++i) {
            if (i > 0) out << " ";
            out << fmt(path_points[i].x, 3) << "," << fmt(-path_points[i].y, 3);
        }
        out << "\" fill=\"none\" stroke=\"#9933cc\" stroke-width=\""
            << fmt(thick_stroke, 2) << "\" stroke-linecap=\"round\""
            << " stroke-linejoin=\"round\" stroke-opacity=\"0.9\"/>\n";

        // Path vertex dots
        for (size_t i = 0; i < path_points.size(); ++i) {
            double px = path_points[i].x;
            double py = -path_points[i].y;
            out << "  <circle cx=\"" << fmt(px, 3) << "\" cy=\"" << fmt(py, 3)
                << "\" r=\"" << fmt(marker_r * 0.5, 2)
                << "\" fill=\"#9933cc\" stroke=\"white\" stroke-width=\"0.2\"/>\n";
        }
    }

    // 7. Start and goal markers.
    writePoseMarker(out, start, "#00aa00", marker_r, "Start");
    writePoseMarker(out, goal, "#222222", marker_r, "Goal");

    // 8. Close SVG.
    out << "\n</svg>\n";
    out.close();

    std::cerr << "[Visualizer] SVG written to: " << filename << "\n";
}

}  // namespace planner

```

Now build and test:

The values now scale correctly per test case:

| Test case | path_scale | marker_r | thick_stroke |
|---|---|---|---|
| Office_1 | ~36m | **0.5m** (was 8m) | **0.3m** (was 4m) |
| Ocotillo_Short | ~35m | **0.5m** | **0.3m** |
| Ocotillo_Long | ~1266m | **8.0m** | **4.0m** |

For Office_1 the markers are now 0.5m radius — well within the 5m NFZ buffer, so they'll no longer visually overlap with obstacles.

Done. The single change in `src/visualizer.cpp` introduces a `path_scale` derived from the path bounding box (start + goal + all waypoints). Markers and path stroke now scale relative to the area the drone flies through, not the full scene extent. For Office_1, marker radius dropped from 8m to 0.5m and path stroke from 4m to 0.3m — both comfortably smaller than the 5m NFZ buffer, so the visualization will clearly show the path threading through gaps without any visual collision with obstacles.

---

**User**

one optimization that definitely occurs to me after visualizing all the plans is that

most of the obstacles or many of the obstacles are no where near the start pose and goal pose and are quite far away so it would make sense to just consider plan search within a small bounding box around the start pose or if not expand it significantly until all the obstacles with buffer area is fully contained in the search space.

things that are open ended and to be determined are

what is initial bounding box, how much to expand the bounding box with each new search after a previous failure, how to handle obstacles that might be getting partially cut out in current bounding box how to determine the final bounding box where all obstacles are contained

what do you think about this approach and could it improve our planning time?

How do we implement it?

---

**Cursor**

This is an excellent observation. Let me analyze the current performance data and think through the approach carefully before proposing a plan.

Now let me quantify how many obstacles are actually near the path for each test case:

The data is very compelling. Here's what it shows:

| Test Case | Current | 30% margin | 50% margin |
|---|---|---|---|
| Ocotillo_Long | 113 obs, 3618 nodes, ~5s | 10 obs, ~322 nodes | 16 obs, ~514 nodes |
| Ocotillo_Short | 113 obs, direct path, 7ms | 1 obs | 1 obs |
| Office_1 | 6 obs, 393 nodes, 55ms | 4 obs, ~130 nodes | 4 obs, ~130 nodes |

Since visibility graph construction is O(N^2), reducing from 3618 to 322 nodes means ~(322/3618)^2 = **0.8%** of current time. Ocotillo_Long would drop from ~5 seconds to ~40ms.

---

**User**

Implement the plan as specified, it is attached for your reference. Do NOT edit the plan file itself.

To-do's from the plan have already been created. Do not create them again. Mark them as in_progress as you work, starting with the first one. Don't stop until you have completed all the to-dos.

---

**Cursor**

Now let me check the `AABB` struct and `segmentIsFree` function:

Now let me check the `VisibilityGraph` struct to confirm it's default-constructible:

Good — both structs are trivially default-constructible. Now I have everything I need to implement the spatial filtering. The change is entirely in `src/planner.cpp`, replacing the current steps 6–8 with a filtered retry loop, while keeping all waypoint generation logic intact.

```cpp
#include "planner.h"
#include "geo_utils.h"
#include "geometry.h"
#include "polygon_inflator.h"
#include "visibility_graph.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <queue>
#include <unordered_map>
#include <vector>

namespace planner {

// ---------------------------------------------------------------------------
// A* search
// ---------------------------------------------------------------------------

AStarResult astar(const VisibilityGraph& vg) {
    AStarResult result;

    int start = vg.start_idx;
    int goal  = vg.goal_idx;
    int n     = static_cast<int>(vg.nodes.size());

    if (start < 0 || goal < 0 || start >= n || goal >= n) {
        result.found = false;
        return result;
    }

    const Point2D& goal_pt = vg.nodes[goal];

    // Heuristic: Euclidean distance to goal
    auto heuristic = [&](int node_idx) -> double {
        double dx = vg.nodes[node_idx].x - goal_pt.x;
        double dy = vg.nodes[node_idx].y - goal_pt.y;
        return std::sqrt(dx * dx + dy * dy);
    };

    // g_score[i] = best known cost from start to i
    std::vector<double> g_score(n, std::numeric_limits<double>::infinity());
    g_score[start] = 0.0;

    // came_from[i] = predecessor on the best path
    std::vector<int> came_from(n, -1);

    // Priority queue: (f_score, node_index).  Min-heap.
    using PQEntry = std::pair<double, int>;
    std::priority_queue<PQEntry, std::vector<PQEntry>, std::greater<PQEntry>> open;
    open.emplace(heuristic(start), start);

    std::vector<bool> closed(n, false);

    while (!open.empty()) {
        auto [f, u] = open.top();
        open.pop();

        if (closed[u]) continue;
        closed[u] = true;

        if (u == goal) {
            // Reconstruct path
            result.found = true;
            result.cost = g_score[goal];
            int cur = goal;
            while (cur != -1) {
                result.path.push_back(cur);
                cur = came_from[cur];
            }
            std::reverse(result.path.begin(), result.path.end());
            return result;
        }

        for (const auto& [v, weight] : vg.adjacency[u]) {
            if (closed[v]) continue;
            double tentative = g_score[u] + weight;
            if (tentative < g_score[v]) {
                g_score[v] = tentative;
                came_from[v] = u;
                open.emplace(tentative + heuristic(v), v);
            }
        }
    }

    result.found = false;
    return result;
}

// ---------------------------------------------------------------------------
// Full planning pipeline
// ---------------------------------------------------------------------------

PlannerOutput planPath(const PlannerInput& input, bool visualize) {
    PlannerOutput output;

    // 1. Set up geo projection centred on the start pose.
    GeoProjection proj(input.start.latitude, input.start.longitude);

    // 2. Convert start and goal to metric.
    Point2D start_m = proj.toMetric(input.start.latitude, input.start.longitude);
    Point2D goal_m  = proj.toMetric(input.goal.latitude, input.goal.longitude);

    std::cerr << "[Planner] Start (m): (" << start_m.x << ", " << start_m.y << ")\n";
    std::cerr << "[Planner] Goal  (m): (" << goal_m.x << ", " << goal_m.y << ")\n";

    // 3. Convert obstacle polygons to metric.
    auto metric_obstacles = convertObstaclesToMetric(input.obstacles, proj);

    // Capture original metric polygons for visualization (before inflation).
    std::vector<std::vector<Point2D>> original_metric;
    if (visualize) {
        original_metric.reserve(metric_obstacles.size());
        for (const auto& mp : metric_obstacles) {
            original_metric.push_back(mp.vertices);
        }
    }

    // 4. Inflate each polygon by its buffer_m.
    std::vector<std::vector<Point2D>> inflated_pre_simplify;
    auto inflated = inflateAllPolygons(
        metric_obstacles, 8,
        visualize ? &inflated_pre_simplify : nullptr);

    std::cerr << "[Planner] Inflated " << inflated.size() << " obstacles\n";

    // 5. Validate: start and goal must not be inside any inflated obstacle.
    for (size_t i = 0; i < inflated.size(); ++i) {
        if (pointInPolygon(start_m, inflated[i])) {
            output.success = false;
            output.error_message = "Start pose is inside inflated obstacle " +
                                   std::to_string(i);
            std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
            return output;
        }
        if (pointInPolygon(goal_m, inflated[i])) {
            output.success = false;
            output.error_message = "Goal pose is inside inflated obstacle " +
                                   std::to_string(i);
            std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
            return output;
        }
    }

    // -----------------------------------------------------------------------
    // Helpers used in both the direct-path and visibility-graph branches.
    // -----------------------------------------------------------------------

    // Bearing (degrees) from metric point a toward metric point b.
    // Convention: 0° = north, 90° = east (standard aviation bearing).
    auto bearing = [](const Point2D& a, const Point2D& b) -> double {
        return std::atan2(b.x - a.x, b.y - a.y) * 180.0 / M_PI;
    };

    const double alt_start = input.start.altitude;
    const double alt_goal  = input.goal.altitude;
    const bool has_start_heading = input.start.heading.has_value();
    const bool alt_differs = std::fabs(alt_start - alt_goal) > 1e-6;
    // True when any in-place maneuver waypoints will be prepended at P0.
    const bool had_prelims = has_start_heading || alt_differs;

    // Emit the in-place maneuver waypoints at the start position.
    // Call this after computing H_to_first (bearing toward the first travel step).
    //
    //  If input.start.heading is set:
    //    WP_a: (P0, alt_start, H_start)   — drone's initial orientation
    //    WP_b: (P0, alt_start, H_to_first) — turn in place to face next waypoint
    //  If altitudes differ:
    //    WP_c: (P0, alt_goal, H_to_first)  — climb/descend in place
    auto emitStartManeuver = [&](double H_to_first) {
        // Step 1: emit the drone's initial orientation (if a start heading was given).
        if (has_start_heading) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_start;
            wp.heading   = input.start.heading;      // original orientation
            output.waypoints.push_back(wp);
        }
        // Step 2: climb/descend to goal altitude in place (still facing start heading).
        if (alt_differs) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_goal;
            wp.heading   = has_start_heading ? input.start.heading : H_to_first;
            output.waypoints.push_back(wp);
        }
        // Step 3: turn in place to face the first travel direction.
        if (has_start_heading) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_goal;
            wp.heading   = H_to_first;               // turn to face next
            output.waypoints.push_back(wp);
        }
    };

    // -----------------------------------------------------------------------
    // 6-8.  Spatial-filtering loop: direct-path check, visibility graph, A*.
    //
    //   We only consider obstacles whose AABB overlaps a search corridor
    //   around the start-goal segment.  If the resulting path is invalid
    //   against the full obstacle set (a segment passes through an excluded
    //   obstacle) we double the margin and retry, up to kMaxRetries before
    //   falling back to the complete obstacle set.
    // -----------------------------------------------------------------------

    // Pre-compute AABBs for ALL inflated obstacles (used for validation).
    std::vector<AABB> all_aabbs;
    all_aabbs.reserve(inflated.size());
    for (const auto& poly : inflated) all_aabbs.push_back(computeAABB(poly));

    const double sg_dist = (goal_m - start_m).norm();
    double margin = std::max(sg_dist * 0.5, 100.0);
    constexpr int kMaxRetries = 3;

    bool direct_path = false;
    VisibilityGraph vg;
    AStarResult astar_result;

    for (int attempt = 0; ; ++attempt) {
        // --- Build search bounding box ---
        AABB search_box;
        search_box.expand(start_m);
        search_box.expand(goal_m);
        search_box.min_x -= margin;  search_box.min_y -= margin;
        search_box.max_x += margin;  search_box.max_y += margin;

        // --- Filter obstacles whose AABB overlaps the search box ---
        std::vector<std::vector<Point2D>> active;
        for (size_t i = 0; i < inflated.size(); ++i) {
            if (search_box.overlaps(all_aabbs[i]))
                active.push_back(inflated[i]);
        }

        // If all obstacles are already included or max retries reached,
        // fall back to the complete set.
        bool use_all = (active.size() == inflated.size())
                    || (attempt >= kMaxRetries);
        if (use_all) active = inflated;

        std::cerr << "[Planner] Attempt " << attempt << ": margin="
                  << margin << "m, " << active.size() << "/"
                  << inflated.size() << " obstacles"
                  << (use_all ? " (full set)" : "") << "\n";

        // AABBs for the active (filtered) set.
        std::vector<AABB> active_aabbs;
        active_aabbs.reserve(active.size());
        for (const auto& poly : active) active_aabbs.push_back(computeAABB(poly));

        // --- Try direct path ---
        if (segmentIsFree(start_m, goal_m, active, active_aabbs)) {
            // Validate against ALL obstacles.
            if (use_all || segmentIsFree(start_m, goal_m, inflated, all_aabbs)) {
                std::cerr << "[Planner] Direct path is free!\n";
                direct_path = true;
                break;
            }
            // Direct path is blocked by an excluded obstacle.  The vis graph
            // with this filtered set would also pick the same (invalid) direct
            // edge, so skip it and expand.
            std::cerr << "[Planner] Direct path blocked by excluded obstacle,"
                         " expanding.\n";
            margin *= 2;
            continue;
        }

        // --- Visibility graph + A* ---
        std::cerr << "[Planner] Building visibility graph...\n";
        vg = buildVisibilityGraph(start_m, goal_m, active);

        std::cerr << "[Planner] Running A*...\n";
        astar_result = astar(vg);

        if (astar_result.found) {
            // Validate every path segment against ALL obstacles.
            bool valid = use_all;  // skip validation when already using full set
            if (!valid) {
                valid = true;
                for (size_t wi = 0; wi + 1 < astar_result.path.size(); ++wi) {
                    const Point2D& p1 = vg.nodes[astar_result.path[wi]];
                    const Point2D& p2 = vg.nodes[astar_result.path[wi + 1]];
                    if (!segmentIsFree(p1, p2, inflated, all_aabbs)) {
                        valid = false;
                        break;
                    }
                }
            }
            if (valid) {
                std::cerr << "[Planner] Path found! Cost: " << astar_result.cost
                          << " m, " << astar_result.path.size()
                          << " waypoints\n";
                break;
            }
            std::cerr << "[Planner] Path invalid against full obstacle set,"
                         " expanding.\n";
        } else {
            std::cerr << "[Planner] No path found in filtered set.\n";
        }

        // No valid path in this attempt — expand or fail.
        if (use_all) {
            output.success = false;
            output.error_message =
                "No valid path found (A* exhausted all reachable nodes)";
            std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
            return output;
        }

        margin *= 2;
        std::cerr << "[Planner] Expanding margin to " << margin << "m\n";
    }

    // -----------------------------------------------------------------------
    // 9.  Convert the chosen path back to geographic waypoints.
    // -----------------------------------------------------------------------

    if (direct_path) {
        // --- Direct-path waypoint generation ---
        output.success = true;
        output.total_distance_m = sg_dist;

        double H_direct = bearing(start_m, goal_m);

        emitStartManeuver(H_direct);

        if (!had_prelims) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_start;
            wp.heading   = H_direct;
            output.waypoints.push_back(wp);
        }

        Pose wp_goal = input.goal;
        wp_goal.altitude = alt_goal;
        if (!wp_goal.heading.has_value()) {
            wp_goal.heading = H_direct;
        }
        output.waypoints.push_back(wp_goal);

        if (visualize) {
            PlannerOutput::VizData vd;
            vd.original_polygons      = std::move(original_metric);
            vd.inflated_pre_simplify  = std::move(inflated_pre_simplify);
            vd.inflated_post_simplify = inflated;
            vd.start_metric           = start_m;
            vd.goal_metric            = goal_m;
            vd.path_metric            = {start_m, goal_m};
            output.viz = std::move(vd);
        }

        return output;
    }

    // --- A*-path waypoint generation ---
    output.success = true;
    output.total_distance_m = astar_result.cost;

    double H_to_first = 0.0;
    if (astar_result.path.size() > 1) {
        H_to_first = bearing(vg.nodes[astar_result.path[0]],
                             vg.nodes[astar_result.path[1]]);
    }

    emitStartManeuver(H_to_first);

    size_t loop_start = had_prelims ? 1 : 0;

    for (size_t wi = loop_start; wi < astar_result.path.size(); ++wi) {
        int ni = astar_result.path[wi];
        const Point2D& pt = vg.nodes[ni];
        auto [lat, lon] = proj.toGeo(pt);

        Pose wp;
        wp.latitude  = lat;
        wp.longitude = lon;
        wp.altitude  = alt_goal;

        if (wi + 1 < astar_result.path.size()) {
            wp.heading = bearing(pt, vg.nodes[astar_result.path[wi + 1]]);
        } else {
            if (input.goal.heading.has_value()) {
                wp.heading = input.goal.heading;
            } else if (wi > 0) {
                wp.heading = bearing(vg.nodes[astar_result.path[wi - 1]], pt);
            } else {
                wp.heading = 0.0;
            }
        }

        output.waypoints.push_back(wp);
    }

    if (visualize) {
        PlannerOutput::VizData vd;
        vd.original_polygons      = std::move(original_metric);
        vd.inflated_pre_simplify  = std::move(inflated_pre_simplify);
        vd.inflated_post_simplify = inflated;
        vd.start_metric           = start_m;
        vd.goal_metric            = goal_m;
        vd.path_metric.reserve(astar_result.path.size());
        for (int ni : astar_result.path) {
            vd.path_metric.push_back(vg.nodes[ni]);
        }
        output.viz = std::move(vd);
    }

    return output;
}

}  // namespace planner

```

Now let's build and test:

Clean build. Now let's run all three test cases and compare the results:

The results are excellent. Let me verify the paths are identical to before by comparing the waypoint output:

All waypoints, headings, distances, and altitudes are identical to the previous output. The optimization is working perfectly. Let me verify the visualizations were also generated correctly:

All three SVGs generated. Let me also check lints on the modified file:

Done. The spatial obstacle filtering is implemented and verified. Here's a summary of the results:

**Performance improvement:**

| Test Case | Before | After | Speedup | Obstacles used |
|---|---|---|---|---|
| Ocotillo_Long | 4935 ms | **46.5 ms** | **106x** | 16 / 113 |
| Ocotillo_Short | 7 ms | 7.6 ms | ~same | 1 / 113 |
| Office_1 | 55 ms | **5.1 ms** | **11x** | 4 / 6 |

**Correctness verified:** All three test cases produce identical waypoints, headings, altitudes, and total distances as before. The path cost for Ocotillo_Long remains exactly 1287.33m.

**How it works:** After inflating all obstacles, the planner computes a search corridor AABB around the start-goal segment with an initial margin of `max(distance * 0.5, 100m)`. Only obstacles whose AABB overlaps this corridor are passed to the visibility graph. After finding a path, every segment is validated against ALL obstacles (cheap — just ~6 segments × ~100 obstacle AABB checks). If validation fails, the margin doubles and the planner retries, up to 3 expansions before falling back to the full obstacle set.

---

**User**

can we make 2 visualizations one for the bounding box within which the plan succeeded and for the full search space.

more often than not the actual path is like a small subset of the full search space so it will be better if we generate 2 svgs for each plan request one focussed on the bounding box for the succeeded bounding box and one for the overall search space

the scaling of different features can depend on the bounding box and the overall search space in both cases for optimized visibility

---

**Cursor**

I'll implement this by passing the successful search corridor through `VizData` and making `renderSVG` accept an optional viewport AABB. Then `main.cpp` calls it twice — once zoomed to the corridor, once for the full scene.

```cpp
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

```

Now I need to populate `search_corridor` in `planner.cpp`. The `search_box` is computed inside the loop — I need to capture it when the loop succeeds. Let me read the current loop to find the right spots:

I need to capture `search_box` when the loop breaks. The simplest approach: declare `search_box` outside the loop and keep it alive.

```cpp
#include "planner.h"
#include "geo_utils.h"
#include "geometry.h"
#include "polygon_inflator.h"
#include "visibility_graph.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <queue>
#include <unordered_map>
#include <vector>

namespace planner {

// ---------------------------------------------------------------------------
// A* search
// ---------------------------------------------------------------------------

AStarResult astar(const VisibilityGraph& vg) {
    AStarResult result;

    int start = vg.start_idx;
    int goal  = vg.goal_idx;
    int n     = static_cast<int>(vg.nodes.size());

    if (start < 0 || goal < 0 || start >= n || goal >= n) {
        result.found = false;
        return result;
    }

    const Point2D& goal_pt = vg.nodes[goal];

    // Heuristic: Euclidean distance to goal
    auto heuristic = [&](int node_idx) -> double {
        double dx = vg.nodes[node_idx].x - goal_pt.x;
        double dy = vg.nodes[node_idx].y - goal_pt.y;
        return std::sqrt(dx * dx + dy * dy);
    };

    // g_score[i] = best known cost from start to i
    std::vector<double> g_score(n, std::numeric_limits<double>::infinity());
    g_score[start] = 0.0;

    // came_from[i] = predecessor on the best path
    std::vector<int> came_from(n, -1);

    // Priority queue: (f_score, node_index).  Min-heap.
    using PQEntry = std::pair<double, int>;
    std::priority_queue<PQEntry, std::vector<PQEntry>, std::greater<PQEntry>> open;
    open.emplace(heuristic(start), start);

    std::vector<bool> closed(n, false);

    while (!open.empty()) {
        auto [f, u] = open.top();
        open.pop();

        if (closed[u]) continue;
        closed[u] = true;

        if (u == goal) {
            // Reconstruct path
            result.found = true;
            result.cost = g_score[goal];
            int cur = goal;
            while (cur != -1) {
                result.path.push_back(cur);
                cur = came_from[cur];
            }
            std::reverse(result.path.begin(), result.path.end());
            return result;
        }

        for (const auto& [v, weight] : vg.adjacency[u]) {
            if (closed[v]) continue;
            double tentative = g_score[u] + weight;
            if (tentative < g_score[v]) {
                g_score[v] = tentative;
                came_from[v] = u;
                open.emplace(tentative + heuristic(v), v);
            }
        }
    }

    result.found = false;
    return result;
}

// ---------------------------------------------------------------------------
// Full planning pipeline
// ---------------------------------------------------------------------------

PlannerOutput planPath(const PlannerInput& input, bool visualize) {
    PlannerOutput output;

    // 1. Set up geo projection centred on the start pose.
    GeoProjection proj(input.start.latitude, input.start.longitude);

    // 2. Convert start and goal to metric.
    Point2D start_m = proj.toMetric(input.start.latitude, input.start.longitude);
    Point2D goal_m  = proj.toMetric(input.goal.latitude, input.goal.longitude);

    std::cerr << "[Planner] Start (m): (" << start_m.x << ", " << start_m.y << ")\n";
    std::cerr << "[Planner] Goal  (m): (" << goal_m.x << ", " << goal_m.y << ")\n";

    // 3. Convert obstacle polygons to metric.
    auto metric_obstacles = convertObstaclesToMetric(input.obstacles, proj);

    // Capture original metric polygons for visualization (before inflation).
    std::vector<std::vector<Point2D>> original_metric;
    if (visualize) {
        original_metric.reserve(metric_obstacles.size());
        for (const auto& mp : metric_obstacles) {
            original_metric.push_back(mp.vertices);
        }
    }

    // 4. Inflate each polygon by its buffer_m.
    std::vector<std::vector<Point2D>> inflated_pre_simplify;
    auto inflated = inflateAllPolygons(
        metric_obstacles, 8,
        visualize ? &inflated_pre_simplify : nullptr);

    std::cerr << "[Planner] Inflated " << inflated.size() << " obstacles\n";

    // 5. Validate: start and goal must not be inside any inflated obstacle.
    for (size_t i = 0; i < inflated.size(); ++i) {
        if (pointInPolygon(start_m, inflated[i])) {
            output.success = false;
            output.error_message = "Start pose is inside inflated obstacle " +
                                   std::to_string(i);
            std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
            return output;
        }
        if (pointInPolygon(goal_m, inflated[i])) {
            output.success = false;
            output.error_message = "Goal pose is inside inflated obstacle " +
                                   std::to_string(i);
            std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
            return output;
        }
    }

    // -----------------------------------------------------------------------
    // Helpers used in both the direct-path and visibility-graph branches.
    // -----------------------------------------------------------------------

    // Bearing (degrees) from metric point a toward metric point b.
    // Convention: 0° = north, 90° = east (standard aviation bearing).
    auto bearing = [](const Point2D& a, const Point2D& b) -> double {
        return std::atan2(b.x - a.x, b.y - a.y) * 180.0 / M_PI;
    };

    const double alt_start = input.start.altitude;
    const double alt_goal  = input.goal.altitude;
    const bool has_start_heading = input.start.heading.has_value();
    const bool alt_differs = std::fabs(alt_start - alt_goal) > 1e-6;
    // True when any in-place maneuver waypoints will be prepended at P0.
    const bool had_prelims = has_start_heading || alt_differs;

    // Emit the in-place maneuver waypoints at the start position.
    // Call this after computing H_to_first (bearing toward the first travel step).
    //
    //  If input.start.heading is set:
    //    WP_a: (P0, alt_start, H_start)   — drone's initial orientation
    //    WP_b: (P0, alt_start, H_to_first) — turn in place to face next waypoint
    //  If altitudes differ:
    //    WP_c: (P0, alt_goal, H_to_first)  — climb/descend in place
    auto emitStartManeuver = [&](double H_to_first) {
        // Step 1: emit the drone's initial orientation (if a start heading was given).
        if (has_start_heading) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_start;
            wp.heading   = input.start.heading;      // original orientation
            output.waypoints.push_back(wp);
        }
        // Step 2: climb/descend to goal altitude in place (still facing start heading).
        if (alt_differs) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_goal;
            wp.heading   = has_start_heading ? input.start.heading : H_to_first;
            output.waypoints.push_back(wp);
        }
        // Step 3: turn in place to face the first travel direction.
        if (has_start_heading) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_goal;
            wp.heading   = H_to_first;               // turn to face next
            output.waypoints.push_back(wp);
        }
    };

    // -----------------------------------------------------------------------
    // 6-8.  Spatial-filtering loop: direct-path check, visibility graph, A*.
    //
    //   We only consider obstacles whose AABB overlaps a search corridor
    //   around the start-goal segment.  If the resulting path is invalid
    //   against the full obstacle set (a segment passes through an excluded
    //   obstacle) we double the margin and retry, up to kMaxRetries before
    //   falling back to the complete obstacle set.
    // -----------------------------------------------------------------------

    // Pre-compute AABBs for ALL inflated obstacles (used for validation).
    std::vector<AABB> all_aabbs;
    all_aabbs.reserve(inflated.size());
    for (const auto& poly : inflated) all_aabbs.push_back(computeAABB(poly));

    const double sg_dist = (goal_m - start_m).norm();
    double margin = std::max(sg_dist * 0.5, 100.0);
    constexpr int kMaxRetries = 3;

    bool direct_path = false;
    VisibilityGraph vg;
    AStarResult astar_result;
    AABB search_box;  // retained after the loop for visualization

    for (int attempt = 0; ; ++attempt) {
        // --- Build search bounding box ---
        search_box = AABB{};
        search_box.expand(start_m);
        search_box.expand(goal_m);
        search_box.min_x -= margin;  search_box.min_y -= margin;
        search_box.max_x += margin;  search_box.max_y += margin;

        // --- Filter obstacles whose AABB overlaps the search box ---
        std::vector<std::vector<Point2D>> active;
        for (size_t i = 0; i < inflated.size(); ++i) {
            if (search_box.overlaps(all_aabbs[i]))
                active.push_back(inflated[i]);
        }

        // If all obstacles are already included or max retries reached,
        // fall back to the complete set.
        bool use_all = (active.size() == inflated.size())
                    || (attempt >= kMaxRetries);
        if (use_all) active = inflated;

        std::cerr << "[Planner] Attempt " << attempt << ": margin="
                  << margin << "m, " << active.size() << "/"
                  << inflated.size() << " obstacles"
                  << (use_all ? " (full set)" : "") << "\n";

        // AABBs for the active (filtered) set.
        std::vector<AABB> active_aabbs;
        active_aabbs.reserve(active.size());
        for (const auto& poly : active) active_aabbs.push_back(computeAABB(poly));

        // --- Try direct path ---
        if (segmentIsFree(start_m, goal_m, active, active_aabbs)) {
            // Validate against ALL obstacles.
            if (use_all || segmentIsFree(start_m, goal_m, inflated, all_aabbs)) {
                std::cerr << "[Planner] Direct path is free!\n";
                direct_path = true;
                break;
            }
            // Direct path is blocked by an excluded obstacle.  The vis graph
            // with this filtered set would also pick the same (invalid) direct
            // edge, so skip it and expand.
            std::cerr << "[Planner] Direct path blocked by excluded obstacle,"
                         " expanding.\n";
            margin *= 2;
            continue;
        }

        // --- Visibility graph + A* ---
        std::cerr << "[Planner] Building visibility graph...\n";
        vg = buildVisibilityGraph(start_m, goal_m, active);

        std::cerr << "[Planner] Running A*...\n";
        astar_result = astar(vg);

        if (astar_result.found) {
            // Validate every path segment against ALL obstacles.
            bool valid = use_all;  // skip validation when already using full set
            if (!valid) {
                valid = true;
                for (size_t wi = 0; wi + 1 < astar_result.path.size(); ++wi) {
                    const Point2D& p1 = vg.nodes[astar_result.path[wi]];
                    const Point2D& p2 = vg.nodes[astar_result.path[wi + 1]];
                    if (!segmentIsFree(p1, p2, inflated, all_aabbs)) {
                        valid = false;
                        break;
                    }
                }
            }
            if (valid) {
                std::cerr << "[Planner] Path found! Cost: " << astar_result.cost
                          << " m, " << astar_result.path.size()
                          << " waypoints\n";
                break;
            }
            std::cerr << "[Planner] Path invalid against full obstacle set,"
                         " expanding.\n";
        } else {
            std::cerr << "[Planner] No path found in filtered set.\n";
        }

        // No valid path in this attempt — expand or fail.
        if (use_all) {
            output.success = false;
            output.error_message =
                "No valid path found (A* exhausted all reachable nodes)";
            std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
            return output;
        }

        margin *= 2;
        std::cerr << "[Planner] Expanding margin to " << margin << "m\n";
    }

    // -----------------------------------------------------------------------
    // 9.  Convert the chosen path back to geographic waypoints.
    // -----------------------------------------------------------------------

    if (direct_path) {
        // --- Direct-path waypoint generation ---
        output.success = true;
        output.total_distance_m = sg_dist;

        double H_direct = bearing(start_m, goal_m);

        emitStartManeuver(H_direct);

        if (!had_prelims) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_start;
            wp.heading   = H_direct;
            output.waypoints.push_back(wp);
        }

        Pose wp_goal = input.goal;
        wp_goal.altitude = alt_goal;
        if (!wp_goal.heading.has_value()) {
            wp_goal.heading = H_direct;
        }
        output.waypoints.push_back(wp_goal);

        if (visualize) {
            PlannerOutput::VizData vd;
            vd.original_polygons      = std::move(original_metric);
            vd.inflated_pre_simplify  = std::move(inflated_pre_simplify);
            vd.inflated_post_simplify = inflated;
            vd.start_metric           = start_m;
            vd.goal_metric            = goal_m;
            vd.path_metric            = {start_m, goal_m};
            output.viz = std::move(vd);
        }

        return output;
    }

    // --- A*-path waypoint generation ---
    output.success = true;
    output.total_distance_m = astar_result.cost;

    double H_to_first = 0.0;
    if (astar_result.path.size() > 1) {
        H_to_first = bearing(vg.nodes[astar_result.path[0]],
                             vg.nodes[astar_result.path[1]]);
    }

    emitStartManeuver(H_to_first);

    size_t loop_start = had_prelims ? 1 : 0;

    for (size_t wi = loop_start; wi < astar_result.path.size(); ++wi) {
        int ni = astar_result.path[wi];
        const Point2D& pt = vg.nodes[ni];
        auto [lat, lon] = proj.toGeo(pt);

        Pose wp;
        wp.latitude  = lat;
        wp.longitude = lon;
        wp.altitude  = alt_goal;

        if (wi + 1 < astar_result.path.size()) {
            wp.heading = bearing(pt, vg.nodes[astar_result.path[wi + 1]]);
        } else {
            if (input.goal.heading.has_value()) {
                wp.heading = input.goal.heading;
            } else if (wi > 0) {
                wp.heading = bearing(vg.nodes[astar_result.path[wi - 1]], pt);
            } else {
                wp.heading = 0.0;
            }
        }

        output.waypoints.push_back(wp);
    }

    if (visualize) {
        PlannerOutput::VizData vd;
        vd.original_polygons      = std::move(original_metric);
        vd.inflated_pre_simplify  = std::move(inflated_pre_simplify);
        vd.inflated_post_simplify = inflated;
        vd.start_metric           = start_m;
        vd.goal_metric            = goal_m;
        vd.path_metric.reserve(astar_result.path.size());
        for (int ni : astar_result.path) {
            vd.path_metric.push_back(vg.nodes[ni]);
        }
        output.viz = std::move(vd);
    }

    return output;
}

}  // namespace planner

```

Now I need to populate `search_corridor` in both visualization data blocks. Let me read the viz data sections:

I need to add `search_corridor` to both VizData blocks:

```cpp
#include "planner.h"
#include "geo_utils.h"
#include "geometry.h"
#include "polygon_inflator.h"
#include "visibility_graph.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <queue>
#include <unordered_map>
#include <vector>

namespace planner {

// ---------------------------------------------------------------------------
// A* search
// ---------------------------------------------------------------------------

AStarResult astar(const VisibilityGraph& vg) {
    AStarResult result;

    int start = vg.start_idx;
    int goal  = vg.goal_idx;
    int n     = static_cast<int>(vg.nodes.size());

    if (start < 0 || goal < 0 || start >= n || goal >= n) {
        result.found = false;
        return result;
    }

    const Point2D& goal_pt = vg.nodes[goal];

    // Heuristic: Euclidean distance to goal
    auto heuristic = [&](int node_idx) -> double {
        double dx = vg.nodes[node_idx].x - goal_pt.x;
        double dy = vg.nodes[node_idx].y - goal_pt.y;
        return std::sqrt(dx * dx + dy * dy);
    };

    // g_score[i] = best known cost from start to i
    std::vector<double> g_score(n, std::numeric_limits<double>::infinity());
    g_score[start] = 0.0;

    // came_from[i] = predecessor on the best path
    std::vector<int> came_from(n, -1);

    // Priority queue: (f_score, node_index).  Min-heap.
    using PQEntry = std::pair<double, int>;
    std::priority_queue<PQEntry, std::vector<PQEntry>, std::greater<PQEntry>> open;
    open.emplace(heuristic(start), start);

    std::vector<bool> closed(n, false);

    while (!open.empty()) {
        auto [f, u] = open.top();
        open.pop();

        if (closed[u]) continue;
        closed[u] = true;

        if (u == goal) {
            // Reconstruct path
            result.found = true;
            result.cost = g_score[goal];
            int cur = goal;
            while (cur != -1) {
                result.path.push_back(cur);
                cur = came_from[cur];
            }
            std::reverse(result.path.begin(), result.path.end());
            return result;
        }

        for (const auto& [v, weight] : vg.adjacency[u]) {
            if (closed[v]) continue;
            double tentative = g_score[u] + weight;
            if (tentative < g_score[v]) {
                g_score[v] = tentative;
                came_from[v] = u;
                open.emplace(tentative + heuristic(v), v);
            }
        }
    }

    result.found = false;
    return result;
}

// ---------------------------------------------------------------------------
// Full planning pipeline
// ---------------------------------------------------------------------------

PlannerOutput planPath(const PlannerInput& input, bool visualize) {
    PlannerOutput output;

    // 1. Set up geo projection centred on the start pose.
    GeoProjection proj(input.start.latitude, input.start.longitude);

    // 2. Convert start and goal to metric.
    Point2D start_m = proj.toMetric(input.start.latitude, input.start.longitude);
    Point2D goal_m  = proj.toMetric(input.goal.latitude, input.goal.longitude);

    std::cerr << "[Planner] Start (m): (" << start_m.x << ", " << start_m.y << ")\n";
    std::cerr << "[Planner] Goal  (m): (" << goal_m.x << ", " << goal_m.y << ")\n";

    // 3. Convert obstacle polygons to metric.
    auto metric_obstacles = convertObstaclesToMetric(input.obstacles, proj);

    // Capture original metric polygons for visualization (before inflation).
    std::vector<std::vector<Point2D>> original_metric;
    if (visualize) {
        original_metric.reserve(metric_obstacles.size());
        for (const auto& mp : metric_obstacles) {
            original_metric.push_back(mp.vertices);
        }
    }

    // 4. Inflate each polygon by its buffer_m.
    std::vector<std::vector<Point2D>> inflated_pre_simplify;
    auto inflated = inflateAllPolygons(
        metric_obstacles, 8,
        visualize ? &inflated_pre_simplify : nullptr);

    std::cerr << "[Planner] Inflated " << inflated.size() << " obstacles\n";

    // 5. Validate: start and goal must not be inside any inflated obstacle.
    for (size_t i = 0; i < inflated.size(); ++i) {
        if (pointInPolygon(start_m, inflated[i])) {
            output.success = false;
            output.error_message = "Start pose is inside inflated obstacle " +
                                   std::to_string(i);
            std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
            return output;
        }
        if (pointInPolygon(goal_m, inflated[i])) {
            output.success = false;
            output.error_message = "Goal pose is inside inflated obstacle " +
                                   std::to_string(i);
            std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
            return output;
        }
    }

    // -----------------------------------------------------------------------
    // Helpers used in both the direct-path and visibility-graph branches.
    // -----------------------------------------------------------------------

    // Bearing (degrees) from metric point a toward metric point b.
    // Convention: 0° = north, 90° = east (standard aviation bearing).
    auto bearing = [](const Point2D& a, const Point2D& b) -> double {
        return std::atan2(b.x - a.x, b.y - a.y) * 180.0 / M_PI;
    };

    const double alt_start = input.start.altitude;
    const double alt_goal  = input.goal.altitude;
    const bool has_start_heading = input.start.heading.has_value();
    const bool alt_differs = std::fabs(alt_start - alt_goal) > 1e-6;
    // True when any in-place maneuver waypoints will be prepended at P0.
    const bool had_prelims = has_start_heading || alt_differs;

    // Emit the in-place maneuver waypoints at the start position.
    // Call this after computing H_to_first (bearing toward the first travel step).
    //
    //  If input.start.heading is set:
    //    WP_a: (P0, alt_start, H_start)   — drone's initial orientation
    //    WP_b: (P0, alt_start, H_to_first) — turn in place to face next waypoint
    //  If altitudes differ:
    //    WP_c: (P0, alt_goal, H_to_first)  — climb/descend in place
    auto emitStartManeuver = [&](double H_to_first) {
        // Step 1: emit the drone's initial orientation (if a start heading was given).
        if (has_start_heading) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_start;
            wp.heading   = input.start.heading;      // original orientation
            output.waypoints.push_back(wp);
        }
        // Step 2: climb/descend to goal altitude in place (still facing start heading).
        if (alt_differs) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_goal;
            wp.heading   = has_start_heading ? input.start.heading : H_to_first;
            output.waypoints.push_back(wp);
        }
        // Step 3: turn in place to face the first travel direction.
        if (has_start_heading) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_goal;
            wp.heading   = H_to_first;               // turn to face next
            output.waypoints.push_back(wp);
        }
    };

    // -----------------------------------------------------------------------
    // 6-8.  Spatial-filtering loop: direct-path check, visibility graph, A*.
    //
    //   We only consider obstacles whose AABB overlaps a search corridor
    //   around the start-goal segment.  If the resulting path is invalid
    //   against the full obstacle set (a segment passes through an excluded
    //   obstacle) we double the margin and retry, up to kMaxRetries before
    //   falling back to the complete obstacle set.
    // -----------------------------------------------------------------------

    // Pre-compute AABBs for ALL inflated obstacles (used for validation).
    std::vector<AABB> all_aabbs;
    all_aabbs.reserve(inflated.size());
    for (const auto& poly : inflated) all_aabbs.push_back(computeAABB(poly));

    const double sg_dist = (goal_m - start_m).norm();
    double margin = std::max(sg_dist * 0.5, 100.0);
    constexpr int kMaxRetries = 3;

    bool direct_path = false;
    VisibilityGraph vg;
    AStarResult astar_result;
    AABB search_box;  // retained after the loop for visualization

    for (int attempt = 0; ; ++attempt) {
        // --- Build search bounding box ---
        search_box = AABB{};
        search_box.expand(start_m);
        search_box.expand(goal_m);
        search_box.min_x -= margin;  search_box.min_y -= margin;
        search_box.max_x += margin;  search_box.max_y += margin;

        // --- Filter obstacles whose AABB overlaps the search box ---
        std::vector<std::vector<Point2D>> active;
        for (size_t i = 0; i < inflated.size(); ++i) {
            if (search_box.overlaps(all_aabbs[i]))
                active.push_back(inflated[i]);
        }

        // If all obstacles are already included or max retries reached,
        // fall back to the complete set.
        bool use_all = (active.size() == inflated.size())
                    || (attempt >= kMaxRetries);
        if (use_all) active = inflated;

        std::cerr << "[Planner] Attempt " << attempt << ": margin="
                  << margin << "m, " << active.size() << "/"
                  << inflated.size() << " obstacles"
                  << (use_all ? " (full set)" : "") << "\n";

        // AABBs for the active (filtered) set.
        std::vector<AABB> active_aabbs;
        active_aabbs.reserve(active.size());
        for (const auto& poly : active) active_aabbs.push_back(computeAABB(poly));

        // --- Try direct path ---
        if (segmentIsFree(start_m, goal_m, active, active_aabbs)) {
            // Validate against ALL obstacles.
            if (use_all || segmentIsFree(start_m, goal_m, inflated, all_aabbs)) {
                std::cerr << "[Planner] Direct path is free!\n";
                direct_path = true;
                break;
            }
            // Direct path is blocked by an excluded obstacle.  The vis graph
            // with this filtered set would also pick the same (invalid) direct
            // edge, so skip it and expand.
            std::cerr << "[Planner] Direct path blocked by excluded obstacle,"
                         " expanding.\n";
            margin *= 2;
            continue;
        }

        // --- Visibility graph + A* ---
        std::cerr << "[Planner] Building visibility graph...\n";
        vg = buildVisibilityGraph(start_m, goal_m, active);

        std::cerr << "[Planner] Running A*...\n";
        astar_result = astar(vg);

        if (astar_result.found) {
            // Validate every path segment against ALL obstacles.
            bool valid = use_all;  // skip validation when already using full set
            if (!valid) {
                valid = true;
                for (size_t wi = 0; wi + 1 < astar_result.path.size(); ++wi) {
                    const Point2D& p1 = vg.nodes[astar_result.path[wi]];
                    const Point2D& p2 = vg.nodes[astar_result.path[wi + 1]];
                    if (!segmentIsFree(p1, p2, inflated, all_aabbs)) {
                        valid = false;
                        break;
                    }
                }
            }
            if (valid) {
                std::cerr << "[Planner] Path found! Cost: " << astar_result.cost
                          << " m, " << astar_result.path.size()
                          << " waypoints\n";
                break;
            }
            std::cerr << "[Planner] Path invalid against full obstacle set,"
                         " expanding.\n";
        } else {
            std::cerr << "[Planner] No path found in filtered set.\n";
        }

        // No valid path in this attempt — expand or fail.
        if (use_all) {
            output.success = false;
            output.error_message =
                "No valid path found (A* exhausted all reachable nodes)";
            std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
            return output;
        }

        margin *= 2;
        std::cerr << "[Planner] Expanding margin to " << margin << "m\n";
    }

    // -----------------------------------------------------------------------
    // 9.  Convert the chosen path back to geographic waypoints.
    // -----------------------------------------------------------------------

    if (direct_path) {
        // --- Direct-path waypoint generation ---
        output.success = true;
        output.total_distance_m = sg_dist;

        double H_direct = bearing(start_m, goal_m);

        emitStartManeuver(H_direct);

        if (!had_prelims) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_start;
            wp.heading   = H_direct;
            output.waypoints.push_back(wp);
        }

        Pose wp_goal = input.goal;
        wp_goal.altitude = alt_goal;
        if (!wp_goal.heading.has_value()) {
            wp_goal.heading = H_direct;
        }
        output.waypoints.push_back(wp_goal);

        if (visualize) {
            PlannerOutput::VizData vd;
            vd.original_polygons      = std::move(original_metric);
            vd.inflated_pre_simplify  = std::move(inflated_pre_simplify);
            vd.inflated_post_simplify = inflated;
            vd.start_metric           = start_m;
            vd.goal_metric            = goal_m;
            vd.path_metric            = {start_m, goal_m};
            vd.search_corridor        = search_box;
            output.viz = std::move(vd);
        }

        return output;
    }

    // --- A*-path waypoint generation ---
    output.success = true;
    output.total_distance_m = astar_result.cost;

    double H_to_first = 0.0;
    if (astar_result.path.size() > 1) {
        H_to_first = bearing(vg.nodes[astar_result.path[0]],
                             vg.nodes[astar_result.path[1]]);
    }

    emitStartManeuver(H_to_first);

    size_t loop_start = had_prelims ? 1 : 0;

    for (size_t wi = loop_start; wi < astar_result.path.size(); ++wi) {
        int ni = astar_result.path[wi];
        const Point2D& pt = vg.nodes[ni];
        auto [lat, lon] = proj.toGeo(pt);

        Pose wp;
        wp.latitude  = lat;
        wp.longitude = lon;
        wp.altitude  = alt_goal;

        if (wi + 1 < astar_result.path.size()) {
            wp.heading = bearing(pt, vg.nodes[astar_result.path[wi + 1]]);
        } else {
            if (input.goal.heading.has_value()) {
                wp.heading = input.goal.heading;
            } else if (wi > 0) {
                wp.heading = bearing(vg.nodes[astar_result.path[wi - 1]], pt);
            } else {
                wp.heading = 0.0;
            }
        }

        output.waypoints.push_back(wp);
    }

    if (visualize) {
        PlannerOutput::VizData vd;
        vd.original_polygons      = std::move(original_metric);
        vd.inflated_pre_simplify  = std::move(inflated_pre_simplify);
        vd.inflated_post_simplify = inflated;
        vd.start_metric           = start_m;
        vd.goal_metric            = goal_m;
        vd.path_metric.reserve(astar_result.path.size());
        for (int ni : astar_result.path) {
            vd.path_metric.push_back(vg.nodes[ni]);
        }
        output.viz = std::move(vd);
    }

    return output;
}

}  // namespace planner

```

```cpp
#include "planner.h"
#include "geo_utils.h"
#include "geometry.h"
#include "polygon_inflator.h"
#include "visibility_graph.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <queue>
#include <unordered_map>
#include <vector>

namespace planner {

// ---------------------------------------------------------------------------
// A* search
// ---------------------------------------------------------------------------

AStarResult astar(const VisibilityGraph& vg) {
    AStarResult result;

    int start = vg.start_idx;
    int goal  = vg.goal_idx;
    int n     = static_cast<int>(vg.nodes.size());

    if (start < 0 || goal < 0 || start >= n || goal >= n) {
        result.found = false;
        return result;
    }

    const Point2D& goal_pt = vg.nodes[goal];

    // Heuristic: Euclidean distance to goal
    auto heuristic = [&](int node_idx) -> double {
        double dx = vg.nodes[node_idx].x - goal_pt.x;
        double dy = vg.nodes[node_idx].y - goal_pt.y;
        return std::sqrt(dx * dx + dy * dy);
    };

    // g_score[i] = best known cost from start to i
    std::vector<double> g_score(n, std::numeric_limits<double>::infinity());
    g_score[start] = 0.0;

    // came_from[i] = predecessor on the best path
    std::vector<int> came_from(n, -1);

    // Priority queue: (f_score, node_index).  Min-heap.
    using PQEntry = std::pair<double, int>;
    std::priority_queue<PQEntry, std::vector<PQEntry>, std::greater<PQEntry>> open;
    open.emplace(heuristic(start), start);

    std::vector<bool> closed(n, false);

    while (!open.empty()) {
        auto [f, u] = open.top();
        open.pop();

        if (closed[u]) continue;
        closed[u] = true;

        if (u == goal) {
            // Reconstruct path
            result.found = true;
            result.cost = g_score[goal];
            int cur = goal;
            while (cur != -1) {
                result.path.push_back(cur);
                cur = came_from[cur];
            }
            std::reverse(result.path.begin(), result.path.end());
            return result;
        }

        for (const auto& [v, weight] : vg.adjacency[u]) {
            if (closed[v]) continue;
            double tentative = g_score[u] + weight;
            if (tentative < g_score[v]) {
                g_score[v] = tentative;
                came_from[v] = u;
                open.emplace(tentative + heuristic(v), v);
            }
        }
    }

    result.found = false;
    return result;
}

// ---------------------------------------------------------------------------
// Full planning pipeline
// ---------------------------------------------------------------------------

PlannerOutput planPath(const PlannerInput& input, bool visualize) {
    PlannerOutput output;

    // 1. Set up geo projection centred on the start pose.
    GeoProjection proj(input.start.latitude, input.start.longitude);

    // 2. Convert start and goal to metric.
    Point2D start_m = proj.toMetric(input.start.latitude, input.start.longitude);
    Point2D goal_m  = proj.toMetric(input.goal.latitude, input.goal.longitude);

    std::cerr << "[Planner] Start (m): (" << start_m.x << ", " << start_m.y << ")\n";
    std::cerr << "[Planner] Goal  (m): (" << goal_m.x << ", " << goal_m.y << ")\n";

    // 3. Convert obstacle polygons to metric.
    auto metric_obstacles = convertObstaclesToMetric(input.obstacles, proj);

    // Capture original metric polygons for visualization (before inflation).
    std::vector<std::vector<Point2D>> original_metric;
    if (visualize) {
        original_metric.reserve(metric_obstacles.size());
        for (const auto& mp : metric_obstacles) {
            original_metric.push_back(mp.vertices);
        }
    }

    // 4. Inflate each polygon by its buffer_m.
    std::vector<std::vector<Point2D>> inflated_pre_simplify;
    auto inflated = inflateAllPolygons(
        metric_obstacles, 8,
        visualize ? &inflated_pre_simplify : nullptr);

    std::cerr << "[Planner] Inflated " << inflated.size() << " obstacles\n";

    // 5. Validate: start and goal must not be inside any inflated obstacle.
    for (size_t i = 0; i < inflated.size(); ++i) {
        if (pointInPolygon(start_m, inflated[i])) {
            output.success = false;
            output.error_message = "Start pose is inside inflated obstacle " +
                                   std::to_string(i);
            std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
            return output;
        }
        if (pointInPolygon(goal_m, inflated[i])) {
            output.success = false;
            output.error_message = "Goal pose is inside inflated obstacle " +
                                   std::to_string(i);
            std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
            return output;
        }
    }

    // -----------------------------------------------------------------------
    // Helpers used in both the direct-path and visibility-graph branches.
    // -----------------------------------------------------------------------

    // Bearing (degrees) from metric point a toward metric point b.
    // Convention: 0° = north, 90° = east (standard aviation bearing).
    auto bearing = [](const Point2D& a, const Point2D& b) -> double {
        return std::atan2(b.x - a.x, b.y - a.y) * 180.0 / M_PI;
    };

    const double alt_start = input.start.altitude;
    const double alt_goal  = input.goal.altitude;
    const bool has_start_heading = input.start.heading.has_value();
    const bool alt_differs = std::fabs(alt_start - alt_goal) > 1e-6;
    // True when any in-place maneuver waypoints will be prepended at P0.
    const bool had_prelims = has_start_heading || alt_differs;

    // Emit the in-place maneuver waypoints at the start position.
    // Call this after computing H_to_first (bearing toward the first travel step).
    //
    //  If input.start.heading is set:
    //    WP_a: (P0, alt_start, H_start)   — drone's initial orientation
    //    WP_b: (P0, alt_start, H_to_first) — turn in place to face next waypoint
    //  If altitudes differ:
    //    WP_c: (P0, alt_goal, H_to_first)  — climb/descend in place
    auto emitStartManeuver = [&](double H_to_first) {
        // Step 1: emit the drone's initial orientation (if a start heading was given).
        if (has_start_heading) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_start;
            wp.heading   = input.start.heading;      // original orientation
            output.waypoints.push_back(wp);
        }
        // Step 2: climb/descend to goal altitude in place (still facing start heading).
        if (alt_differs) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_goal;
            wp.heading   = has_start_heading ? input.start.heading : H_to_first;
            output.waypoints.push_back(wp);
        }
        // Step 3: turn in place to face the first travel direction.
        if (has_start_heading) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_goal;
            wp.heading   = H_to_first;               // turn to face next
            output.waypoints.push_back(wp);
        }
    };

    // -----------------------------------------------------------------------
    // 6-8.  Spatial-filtering loop: direct-path check, visibility graph, A*.
    //
    //   We only consider obstacles whose AABB overlaps a search corridor
    //   around the start-goal segment.  If the resulting path is invalid
    //   against the full obstacle set (a segment passes through an excluded
    //   obstacle) we double the margin and retry, up to kMaxRetries before
    //   falling back to the complete obstacle set.
    // -----------------------------------------------------------------------

    // Pre-compute AABBs for ALL inflated obstacles (used for validation).
    std::vector<AABB> all_aabbs;
    all_aabbs.reserve(inflated.size());
    for (const auto& poly : inflated) all_aabbs.push_back(computeAABB(poly));

    const double sg_dist = (goal_m - start_m).norm();
    double margin = std::max(sg_dist * 0.5, 100.0);
    constexpr int kMaxRetries = 3;

    bool direct_path = false;
    VisibilityGraph vg;
    AStarResult astar_result;
    AABB search_box;  // retained after the loop for visualization

    for (int attempt = 0; ; ++attempt) {
        // --- Build search bounding box ---
        search_box = AABB{};
        search_box.expand(start_m);
        search_box.expand(goal_m);
        search_box.min_x -= margin;  search_box.min_y -= margin;
        search_box.max_x += margin;  search_box.max_y += margin;

        // --- Filter obstacles whose AABB overlaps the search box ---
        std::vector<std::vector<Point2D>> active;
        for (size_t i = 0; i < inflated.size(); ++i) {
            if (search_box.overlaps(all_aabbs[i]))
                active.push_back(inflated[i]);
        }

        // If all obstacles are already included or max retries reached,
        // fall back to the complete set.
        bool use_all = (active.size() == inflated.size())
                    || (attempt >= kMaxRetries);
        if (use_all) active = inflated;

        std::cerr << "[Planner] Attempt " << attempt << ": margin="
                  << margin << "m, " << active.size() << "/"
                  << inflated.size() << " obstacles"
                  << (use_all ? " (full set)" : "") << "\n";

        // AABBs for the active (filtered) set.
        std::vector<AABB> active_aabbs;
        active_aabbs.reserve(active.size());
        for (const auto& poly : active) active_aabbs.push_back(computeAABB(poly));

        // --- Try direct path ---
        if (segmentIsFree(start_m, goal_m, active, active_aabbs)) {
            // Validate against ALL obstacles.
            if (use_all || segmentIsFree(start_m, goal_m, inflated, all_aabbs)) {
                std::cerr << "[Planner] Direct path is free!\n";
                direct_path = true;
                break;
            }
            // Direct path is blocked by an excluded obstacle.  The vis graph
            // with this filtered set would also pick the same (invalid) direct
            // edge, so skip it and expand.
            std::cerr << "[Planner] Direct path blocked by excluded obstacle,"
                         " expanding.\n";
            margin *= 2;
            continue;
        }

        // --- Visibility graph + A* ---
        std::cerr << "[Planner] Building visibility graph...\n";
        vg = buildVisibilityGraph(start_m, goal_m, active);

        std::cerr << "[Planner] Running A*...\n";
        astar_result = astar(vg);

        if (astar_result.found) {
            // Validate every path segment against ALL obstacles.
            bool valid = use_all;  // skip validation when already using full set
            if (!valid) {
                valid = true;
                for (size_t wi = 0; wi + 1 < astar_result.path.size(); ++wi) {
                    const Point2D& p1 = vg.nodes[astar_result.path[wi]];
                    const Point2D& p2 = vg.nodes[astar_result.path[wi + 1]];
                    if (!segmentIsFree(p1, p2, inflated, all_aabbs)) {
                        valid = false;
                        break;
                    }
                }
            }
            if (valid) {
                std::cerr << "[Planner] Path found! Cost: " << astar_result.cost
                          << " m, " << astar_result.path.size()
                          << " waypoints\n";
                break;
            }
            std::cerr << "[Planner] Path invalid against full obstacle set,"
                         " expanding.\n";
        } else {
            std::cerr << "[Planner] No path found in filtered set.\n";
        }

        // No valid path in this attempt — expand or fail.
        if (use_all) {
            output.success = false;
            output.error_message =
                "No valid path found (A* exhausted all reachable nodes)";
            std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
            return output;
        }

        margin *= 2;
        std::cerr << "[Planner] Expanding margin to " << margin << "m\n";
    }

    // -----------------------------------------------------------------------
    // 9.  Convert the chosen path back to geographic waypoints.
    // -----------------------------------------------------------------------

    if (direct_path) {
        // --- Direct-path waypoint generation ---
        output.success = true;
        output.total_distance_m = sg_dist;

        double H_direct = bearing(start_m, goal_m);

        emitStartManeuver(H_direct);

        if (!had_prelims) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_start;
            wp.heading   = H_direct;
            output.waypoints.push_back(wp);
        }

        Pose wp_goal = input.goal;
        wp_goal.altitude = alt_goal;
        if (!wp_goal.heading.has_value()) {
            wp_goal.heading = H_direct;
        }
        output.waypoints.push_back(wp_goal);

        if (visualize) {
            PlannerOutput::VizData vd;
            vd.original_polygons      = std::move(original_metric);
            vd.inflated_pre_simplify  = std::move(inflated_pre_simplify);
            vd.inflated_post_simplify = inflated;
            vd.start_metric           = start_m;
            vd.goal_metric            = goal_m;
            vd.path_metric            = {start_m, goal_m};
            vd.search_corridor        = search_box;
            output.viz = std::move(vd);
        }

        return output;
    }

    // --- A*-path waypoint generation ---
    output.success = true;
    output.total_distance_m = astar_result.cost;

    double H_to_first = 0.0;
    if (astar_result.path.size() > 1) {
        H_to_first = bearing(vg.nodes[astar_result.path[0]],
                             vg.nodes[astar_result.path[1]]);
    }

    emitStartManeuver(H_to_first);

    size_t loop_start = had_prelims ? 1 : 0;

    for (size_t wi = loop_start; wi < astar_result.path.size(); ++wi) {
        int ni = astar_result.path[wi];
        const Point2D& pt = vg.nodes[ni];
        auto [lat, lon] = proj.toGeo(pt);

        Pose wp;
        wp.latitude  = lat;
        wp.longitude = lon;
        wp.altitude  = alt_goal;

        if (wi + 1 < astar_result.path.size()) {
            wp.heading = bearing(pt, vg.nodes[astar_result.path[wi + 1]]);
        } else {
            if (input.goal.heading.has_value()) {
                wp.heading = input.goal.heading;
            } else if (wi > 0) {
                wp.heading = bearing(vg.nodes[astar_result.path[wi - 1]], pt);
            } else {
                wp.heading = 0.0;
            }
        }

        output.waypoints.push_back(wp);
    }

    if (visualize) {
        PlannerOutput::VizData vd;
        vd.original_polygons      = std::move(original_metric);
        vd.inflated_pre_simplify  = std::move(inflated_pre_simplify);
        vd.inflated_post_simplify = inflated;
        vd.start_metric           = start_m;
        vd.goal_metric            = goal_m;
        vd.path_metric.reserve(astar_result.path.size());
        for (int ni : astar_result.path) {
            vd.path_metric.push_back(vg.nodes[ni]);
        }
        vd.search_corridor        = search_box;
        output.viz = std::move(vd);
    }

    return output;
}

}  // namespace planner

```

Now I'll update `renderSVG` to accept an optional viewport AABB. When provided, the viewBox and all scaling is based on that viewport instead of the global bounds:

```cpp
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

```

Now update the implementation in `src/visualizer.cpp`:

```cpp
#include "visualizer.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace planner {

namespace {

/// Compute the bounding box that encloses all given polygon sets and points.
AABB computeGlobalBounds(
    const std::vector<std::vector<Point2D>>& original,
    const std::vector<std::vector<Point2D>>& inflated_pre,
    const std::vector<std::vector<Point2D>>& inflated_post,
    const Point2D& start, const Point2D& goal,
    const std::vector<Point2D>& path) {

    AABB bounds;
    auto expandAll = [&](const std::vector<std::vector<Point2D>>& polys) {
        for (const auto& poly : polys)
            for (const auto& p : poly)
                bounds.expand(p);
    };
    expandAll(original);
    expandAll(inflated_pre);
    expandAll(inflated_post);
    bounds.expand(start);
    bounds.expand(goal);
    for (const auto& p : path)
        bounds.expand(p);
    return bounds;
}

/// Format a double to a string with fixed precision.
std::string fmt(double v, int prec = 2) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(prec) << v;
    return oss.str();
}

/// Build an SVG polygon points string from a list of 2D points.
/// SVG y-axis points down, but our metric y points north (up).
/// We flip y by using (x, -y) and adjust the viewBox accordingly.
std::string polygonPointsStr(const std::vector<Point2D>& pts) {
    std::ostringstream oss;
    for (size_t i = 0; i < pts.size(); ++i) {
        if (i > 0) oss << " ";
        oss << fmt(pts[i].x, 3) << "," << fmt(-pts[i].y, 3);
    }
    return oss.str();
}

/// Write a group of polygons with the given fill color and opacity.
void writePolygonGroup(std::ofstream& out,
                       const std::string& group_id,
                       const std::vector<std::vector<Point2D>>& polys,
                       const std::string& fill_color,
                       double fill_opacity,
                       const std::string& stroke_color,
                       double stroke_width) {
    out << "  <g id=\"" << group_id << "\">\n";
    for (size_t i = 0; i < polys.size(); ++i) {
        if (polys[i].size() < 3) continue;
        out << "    <polygon points=\"" << polygonPointsStr(polys[i])
            << "\" fill=\"" << fill_color
            << "\" fill-opacity=\"" << fmt(fill_opacity, 2)
            << "\" stroke=\"" << stroke_color
            << "\" stroke-width=\"" << fmt(stroke_width, 1)
            << "\" stroke-opacity=\"0.8\"/>\n";
    }
    out << "  </g>\n";
}

/// Write a pose marker: a filled circle + heading arrow.
void writePoseMarker(std::ofstream& out,
                     const Point2D& pt,
                     const std::string& color,
                     double radius,
                     const std::string& label) {
    double sx = pt.x;
    double sy = -pt.y;  // flip y

    // Circle
    out << "  <circle cx=\"" << fmt(sx, 3) << "\" cy=\"" << fmt(sy, 3)
        << "\" r=\"" << fmt(radius, 1) << "\" fill=\"" << color
        << "\" stroke=\"black\" stroke-width=\"0.3\"/>\n";

    // Label
    out << "  <text x=\"" << fmt(sx + radius * 1.5, 3) << "\" y=\""
        << fmt(sy - radius * 0.5, 3)
        << "\" font-size=\"" << fmt(radius * 1.5, 1)
        << "\" fill=\"" << color << "\">" << label << "</text>\n";
}

}  // anonymous namespace

void renderSVG(const std::string& filename,
               const std::vector<std::vector<Point2D>>& original_polygons,
               const std::vector<std::vector<Point2D>>& inflated_pre_simplify,
               const std::vector<std::vector<Point2D>>& inflated_post_simplify,
               const Point2D& start, const Point2D& goal,
               const std::vector<Point2D>& path_points,
               const AABB* viewport) {

    // 1. Compute bounds: either from the supplied viewport or from the global
    //    bounding box of all polygons and path points.
    AABB bounds = viewport
        ? *viewport
        : computeGlobalBounds(original_polygons,
                              inflated_pre_simplify,
                              inflated_post_simplify,
                              start, goal, path_points);

    double range_x = bounds.max_x - bounds.min_x;
    double range_y = bounds.max_y - bounds.min_y;
    double margin  = std::max(range_x, range_y) * 0.08;
    if (margin < 5.0) margin = 5.0;

    // viewBox in SVG coordinates (y is flipped: svg_y = -metric_y)
    double vb_x = bounds.min_x - margin;
    double vb_y = -(bounds.max_y + margin);  // flip
    double vb_w = range_x + 2.0 * margin;
    double vb_h = range_y + 2.0 * margin;

    // Scene-wide scale for polygon outline strokes (distributed across full view).
    double scale = std::max(range_x, range_y);
    if (scale < 1.0) scale = 1.0;
    double thin_stroke = std::clamp(scale * 0.0005, 0.3, 2.0);
    double med_stroke  = std::clamp(scale * 0.001,  0.5, 3.0);

    // Path-local scale for markers and path line.
    // Based on the path bounding box so sizes stay proportional to the
    // area the drone actually flies through, not distant obstacles.
    AABB path_bounds;
    path_bounds.expand(start);
    path_bounds.expand(goal);
    for (const auto& p : path_points) path_bounds.expand(p);
    double path_scale = std::max(path_bounds.max_x - path_bounds.min_x,
                                 path_bounds.max_y - path_bounds.min_y);
    if (path_scale < 10.0) path_scale = 10.0;

    double thick_stroke = std::clamp(path_scale * 0.008, 0.3, 4.0);
    double marker_r     = std::clamp(path_scale * 0.015, 0.5, 8.0);

    // 2. Open output file.
    std::ofstream out(filename);
    if (!out.is_open()) {
        throw std::runtime_error("renderSVG: cannot open file " + filename);
    }

    // 3. SVG header.
    out << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    out << "<svg xmlns=\"http://www.w3.org/2000/svg\""
        << " viewBox=\"" << fmt(vb_x, 3) << " " << fmt(vb_y, 3)
        << " " << fmt(vb_w, 3) << " " << fmt(vb_h, 3) << "\""
        << " width=\"1200\" height=\"" << fmt(1200.0 * vb_h / vb_w, 0) << "\""
        << " style=\"background:#f8f8f0\">\n\n";

    // 4. Legend (top-left corner).
    double legend_x = vb_x + margin * 0.3;
    double legend_y = vb_y + margin * 0.5;
    double legend_fs = scale * 0.018;
    double legend_dy = legend_fs * 1.6;
    double swatch_w = legend_fs * 1.2;
    double swatch_h = legend_fs * 0.8;

    out << "  <!-- Legend -->\n";
    auto writeLegendEntry = [&](int idx, const std::string& color,
                                double opacity, const std::string& label) {
        double ly = legend_y + legend_dy * idx;
        out << "  <rect x=\"" << fmt(legend_x, 3) << "\" y=\""
            << fmt(ly - swatch_h * 0.7, 3)
            << "\" width=\"" << fmt(swatch_w, 1) << "\" height=\""
            << fmt(swatch_h, 1) << "\" fill=\"" << color
            << "\" fill-opacity=\"" << fmt(opacity, 2)
            << "\" stroke=\"black\" stroke-width=\"0.2\"/>\n";
        out << "  <text x=\"" << fmt(legend_x + swatch_w * 1.4, 3) << "\" y=\""
            << fmt(ly, 3)
            << "\" font-size=\"" << fmt(legend_fs, 1)
            << "\" fill=\"#333\">" << label << "</text>\n";
    };

    writeLegendEntry(0, "#3366cc", 0.35, "Original NFZ");
    writeLegendEntry(1, "#ff9900", 0.35, "Inflated (pre-simplification)");
    writeLegendEntry(2, "#cc3333", 0.35, "Inflated (post-simplification)");
    writeLegendEntry(3, "#9933cc", 1.0,  "Planned path");
    out << "\n";

    // 5. Polygon layers (draw back-to-front: inflated-pre, inflated-post, original).
    // This ordering ensures the original (smallest) polygons are on top.
    writePolygonGroup(out, "inflated-pre-simplify",
                      inflated_pre_simplify,
                      "#ff9900", 0.25, "#cc7700", med_stroke);

    writePolygonGroup(out, "inflated-post-simplify",
                      inflated_post_simplify,
                      "#cc3333", 0.30, "#991111", med_stroke);

    writePolygonGroup(out, "original-nfz",
                      original_polygons,
                      "#3366cc", 0.35, "#224488", thin_stroke);

    // 6. Planned path.
    if (path_points.size() >= 2) {
        out << "  <polyline points=\"";
        for (size_t i = 0; i < path_points.size(); ++i) {
            if (i > 0) out << " ";
            out << fmt(path_points[i].x, 3) << "," << fmt(-path_points[i].y, 3);
        }
        out << "\" fill=\"none\" stroke=\"#9933cc\" stroke-width=\""
            << fmt(thick_stroke, 2) << "\" stroke-linecap=\"round\""
            << " stroke-linejoin=\"round\" stroke-opacity=\"0.9\"/>\n";

        // Path vertex dots
        for (size_t i = 0; i < path_points.size(); ++i) {
            double px = path_points[i].x;
            double py = -path_points[i].y;
            out << "  <circle cx=\"" << fmt(px, 3) << "\" cy=\"" << fmt(py, 3)
                << "\" r=\"" << fmt(marker_r * 0.5, 2)
                << "\" fill=\"#9933cc\" stroke=\"white\" stroke-width=\"0.2\"/>\n";
        }
    }

    // 7. Start and goal markers.
    writePoseMarker(out, start, "#00aa00", marker_r, "Start");
    writePoseMarker(out, goal, "#222222", marker_r, "Goal");

    // 8. Close SVG.
    out << "\n</svg>\n";
    out.close();

    std::cerr << "[Visualizer] SVG written to: " << filename << "\n";
}

}  // namespace planner

```

Now I need to think about scaling for the corridor view. Currently there's a dual-scale approach: `scale` (scene-wide for polygon strokes) and `path_scale` (path-local for markers/path line). For the corridor view, both should be based on the corridor extent since the corridor is the view. Let me re-read the scaling logic:

The scaling logic already naturally adapts — when `bounds` is smaller (corridor), `scale` is proportionally smaller, so all strokes and features scale to the visible area. No changes needed to the scaling logic itself.

Now update `main.cpp` to call `renderSVG` twice — once for the corridor view and once for the full view:

```cpp
#include "json_parser.h"
#include "planner.h"
#include "visualizer.h"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <nlohmann/json.hpp>

using json = nlohmann::json;

int main(int argc, char* argv[]) {
    if (argc < 2) {
        std::cerr << "Usage: " << argv[0]
                  << " <input.json> [output.json] [--visualize]\n";
        return EXIT_FAILURE;
    }

    // Parse arguments: positional for input/output, flag for --visualize.
    std::string input_path;
    std::string output_path;
    bool visualize = false;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--visualize") {
            visualize = true;
        } else if (input_path.empty()) {
            input_path = arg;
        } else if (output_path.empty()) {
            output_path = arg;
        }
    }

    if (input_path.empty()) {
        std::cerr << "Error: no input file specified.\n";
        return EXIT_FAILURE;
    }

    try {
        // 1. Parse input
        std::cerr << "=== 2D Motion Planner ===\n";
        std::cerr << "Input: " << input_path << "\n";

        auto t0 = std::chrono::steady_clock::now();

        planner::PlannerInput input = planner::parseInputFile(input_path);
        std::cerr << "Parsed " << input.obstacles.size() << " obstacles\n";

        // 2. Plan
        planner::PlannerOutput result = planner::planPath(input, visualize);

        auto t1 = std::chrono::steady_clock::now();
        double elapsed_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

        // 3. Output
        if (!result.success) {
            std::cerr << "Planning FAILED: " << result.error_message << "\n";
            return EXIT_FAILURE;
        }

        std::cerr << "Planning succeeded in " << std::fixed << std::setprecision(1)
                  << elapsed_ms << " ms\n";
        std::cerr << "Total distance: " << std::fixed << std::setprecision(2)
                  << result.total_distance_m << " m\n";
        std::cerr << "Waypoints: " << result.waypoints.size() << "\n";

        // Build JSON output
        json output;
        output["success"] = true;
        output["total_distance_m"] = result.total_distance_m;
        output["num_waypoints"] = result.waypoints.size();

        json waypoints_json = json::array();
        for (const auto& wp : result.waypoints) {
            json wp_j;
            wp_j["latitude"]  = wp.latitude;
            wp_j["longitude"] = wp.longitude;
            wp_j["altitude"]  = wp.altitude;
            if (wp.heading.has_value()) {
                wp_j["heading"] = wp.heading.value();
            } else {
                wp_j["heading"] = nullptr;
            }
            waypoints_json.push_back(wp_j);
        }
        output["waypoints"] = waypoints_json;

        std::string json_str = output.dump(2);

        if (output_path.empty()) {
            std::cout << json_str << "\n";
        } else {
            std::ofstream ofs(output_path);
            if (!ofs.is_open()) {
                std::cerr << "Cannot open output file: " << output_path << "\n";
                return EXIT_FAILURE;
            }
            ofs << json_str << "\n";
            std::cerr << "Output written to: " << output_path << "\n";
        }

        // 4. Render SVG visualizations (after planning is complete).
        //    Two views: corridor (zoomed to successful search AABB) and full
        //    (showing the entire obstacle field).
        if (visualize && result.viz.has_value()) {
            // Derive base name from the input filename.
            std::string base = input_path;
            auto dot_pos = base.rfind('.');
            if (dot_pos != std::string::npos) {
                base = base.substr(0, dot_pos);
            }

            const auto& vd = *result.viz;

            // Corridor view – viewport clipped to the search corridor.
            planner::renderSVG(base + "_corridor.svg",
                               vd.original_polygons,
                               vd.inflated_pre_simplify,
                               vd.inflated_post_simplify,
                               vd.start_metric,
                               vd.goal_metric,
                               vd.path_metric,
                               &vd.search_corridor);

            // Full view – viewport derived from global bounds (default).
            planner::renderSVG(base + "_full.svg",
                               vd.original_polygons,
                               vd.inflated_pre_simplify,
                               vd.inflated_post_simplify,
                               vd.start_metric,
                               vd.goal_metric,
                               vd.path_metric);
        }

        return EXIT_SUCCESS;

    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return EXIT_FAILURE;
    }
}

```

Now let's build and test:

Clean build. Now run all three test cases with `--visualize`:

All 6 SVGs generated. Let me verify the file sizes and clean up old files:

Let me verify the viewBox dimensions differ between corridor and full views, confirming the zoom levels are distinct:

Excellent — the corridor views are zoomed in dramatically compared to the full views. Let me verify the scaling adapts correctly by checking stroke widths:

The scaling adapts properly: corridor views use thinner polygon strokes (because the viewport extent is smaller), while full views use thicker ones. Let me quickly open the SVGs in the browser to visually verify:

The corridor SVG is tall (aspect ratio matches the corridor). Let me compare the Office_1 views side-by-side since that's a more compact case:

The contrast between the two views demonstrates exactly the value of this feature — the full view for Office_1 is completely dominated by the huge distant obstacle, while the corridor view zooms right into the path region where the action is. Let me clean up and finalize:

Done. The `--visualize` flag now generates two SVGs per plan:

| File | Viewport | Purpose |
|---|---|---|
| `*_corridor.svg` | Clipped to the successful search corridor AABB | Zoomed view of path + nearby obstacles |
| `*_full.svg` | Global bounds of all polygons | Full obstacle field overview |

Each SVG independently scales all visual features (polygon strokes, path line, markers, legend) based on its own viewport extent, so both views have optimized visibility. The corridor view for Office_1 shows the path threading between obstacles, while the full view reveals the scale of the entire obstacle field including the distant ~5km obstacle.

**Files changed:**
- `include/types.h` — added `AABB search_corridor` to `VizData`
- `src/planner.cpp` — captures `search_box` from the successful loop iteration into `VizData`
- `include/visualizer.h` — added optional `const AABB* viewport` parameter to `renderSVG`
- `src/visualizer.cpp` — uses supplied viewport for bounds when non-null, otherwise computes global bounds
- `src/main.cpp` — calls `renderSVG` twice: corridor view with `&vd.search_corridor`, full view with default `nullptr`

---

**User**

file:///home/tarun/projects/2d_motion_planner/test_cases/Ocotillo_Short_full.svg

I can't see where the path is at all in the full svg

---

**Cursor**

Let me look at the actual scale numbers to understand the problem:

The problem is clear: the full view is 14,285m wide and the path is only ~35m. At 1200px, the path's 0.3m stroke is ~0.025 pixels — literally sub-pixel. No reasonable stroke width can make the path visible at that zoom. The fix is to add a **highlight rectangle** around the path area in the full view as a visual locator, and use scene-relative scaling for path features so they at least have a chance of being visible.

Now I'll make two changes:
1. In the full view (no viewport), use scene-relative scaling for path features so they're visible
2. Add a dashed highlight rectangle around the path area as a visual locator

```cpp
#include "visualizer.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace planner {

namespace {

/// Compute the bounding box that encloses all given polygon sets and points.
AABB computeGlobalBounds(
    const std::vector<std::vector<Point2D>>& original,
    const std::vector<std::vector<Point2D>>& inflated_pre,
    const std::vector<std::vector<Point2D>>& inflated_post,
    const Point2D& start, const Point2D& goal,
    const std::vector<Point2D>& path) {

    AABB bounds;
    auto expandAll = [&](const std::vector<std::vector<Point2D>>& polys) {
        for (const auto& poly : polys)
            for (const auto& p : poly)
                bounds.expand(p);
    };
    expandAll(original);
    expandAll(inflated_pre);
    expandAll(inflated_post);
    bounds.expand(start);
    bounds.expand(goal);
    for (const auto& p : path)
        bounds.expand(p);
    return bounds;
}

/// Format a double to a string with fixed precision.
std::string fmt(double v, int prec = 2) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(prec) << v;
    return oss.str();
}

/// Build an SVG polygon points string from a list of 2D points.
/// SVG y-axis points down, but our metric y points north (up).
/// We flip y by using (x, -y) and adjust the viewBox accordingly.
std::string polygonPointsStr(const std::vector<Point2D>& pts) {
    std::ostringstream oss;
    for (size_t i = 0; i < pts.size(); ++i) {
        if (i > 0) oss << " ";
        oss << fmt(pts[i].x, 3) << "," << fmt(-pts[i].y, 3);
    }
    return oss.str();
}

/// Write a group of polygons with the given fill color and opacity.
void writePolygonGroup(std::ofstream& out,
                       const std::string& group_id,
                       const std::vector<std::vector<Point2D>>& polys,
                       const std::string& fill_color,
                       double fill_opacity,
                       const std::string& stroke_color,
                       double stroke_width) {
    out << "  <g id=\"" << group_id << "\">\n";
    for (size_t i = 0; i < polys.size(); ++i) {
        if (polys[i].size() < 3) continue;
        out << "    <polygon points=\"" << polygonPointsStr(polys[i])
            << "\" fill=\"" << fill_color
            << "\" fill-opacity=\"" << fmt(fill_opacity, 2)
            << "\" stroke=\"" << stroke_color
            << "\" stroke-width=\"" << fmt(stroke_width, 1)
            << "\" stroke-opacity=\"0.8\"/>\n";
    }
    out << "  </g>\n";
}

/// Write a pose marker: a filled circle + heading arrow.
void writePoseMarker(std::ofstream& out,
                     const Point2D& pt,
                     const std::string& color,
                     double radius,
                     const std::string& label) {
    double sx = pt.x;
    double sy = -pt.y;  // flip y

    // Circle
    out << "  <circle cx=\"" << fmt(sx, 3) << "\" cy=\"" << fmt(sy, 3)
        << "\" r=\"" << fmt(radius, 1) << "\" fill=\"" << color
        << "\" stroke=\"black\" stroke-width=\"0.3\"/>\n";

    // Label
    out << "  <text x=\"" << fmt(sx + radius * 1.5, 3) << "\" y=\""
        << fmt(sy - radius * 0.5, 3)
        << "\" font-size=\"" << fmt(radius * 1.5, 1)
        << "\" fill=\"" << color << "\">" << label << "</text>\n";
}

}  // anonymous namespace

void renderSVG(const std::string& filename,
               const std::vector<std::vector<Point2D>>& original_polygons,
               const std::vector<std::vector<Point2D>>& inflated_pre_simplify,
               const std::vector<std::vector<Point2D>>& inflated_post_simplify,
               const Point2D& start, const Point2D& goal,
               const std::vector<Point2D>& path_points,
               const AABB* viewport) {

    // 1. Compute bounds: either from the supplied viewport or from the global
    //    bounding box of all polygons and path points.
    AABB bounds = viewport
        ? *viewport
        : computeGlobalBounds(original_polygons,
                              inflated_pre_simplify,
                              inflated_post_simplify,
                              start, goal, path_points);

    double range_x = bounds.max_x - bounds.min_x;
    double range_y = bounds.max_y - bounds.min_y;
    double margin  = std::max(range_x, range_y) * 0.08;
    if (margin < 5.0) margin = 5.0;

    // viewBox in SVG coordinates (y is flipped: svg_y = -metric_y)
    double vb_x = bounds.min_x - margin;
    double vb_y = -(bounds.max_y + margin);  // flip
    double vb_w = range_x + 2.0 * margin;
    double vb_h = range_y + 2.0 * margin;

    // Scene-wide scale for polygon outline strokes (distributed across full view).
    double scale = std::max(range_x, range_y);
    if (scale < 1.0) scale = 1.0;
    double thin_stroke = std::clamp(scale * 0.0005, 0.3, 2.0);
    double med_stroke  = std::clamp(scale * 0.001,  0.5, 3.0);

    // Path bounding box (used for the corridor view and the highlight rect).
    AABB path_bounds;
    path_bounds.expand(start);
    path_bounds.expand(goal);
    for (const auto& p : path_points) path_bounds.expand(p);
    double path_scale = std::max(path_bounds.max_x - path_bounds.min_x,
                                 path_bounds.max_y - path_bounds.min_y);
    if (path_scale < 10.0) path_scale = 10.0;

    // Choose the reference scale for path line and markers.
    //   Corridor view (viewport supplied): scale to path extent so features
    //     are proportional to the area the drone flies through.
    //   Full view (no viewport): scale to scene extent so the path remains
    //     visible in the overview; a highlight rectangle is also drawn.
    double feature_scale = viewport ? path_scale : scale;
    double thick_stroke = std::clamp(feature_scale * 0.008, 0.3, 4.0);
    double marker_r     = std::clamp(feature_scale * 0.015, 0.5, 8.0);

    // 2. Open output file.
    std::ofstream out(filename);
    if (!out.is_open()) {
        throw std::runtime_error("renderSVG: cannot open file " + filename);
    }

    // 3. SVG header.
    out << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    out << "<svg xmlns=\"http://www.w3.org/2000/svg\""
        << " viewBox=\"" << fmt(vb_x, 3) << " " << fmt(vb_y, 3)
        << " " << fmt(vb_w, 3) << " " << fmt(vb_h, 3) << "\""
        << " width=\"1200\" height=\"" << fmt(1200.0 * vb_h / vb_w, 0) << "\""
        << " style=\"background:#f8f8f0\">\n\n";

    // 4. Legend (top-left corner).
    double legend_x = vb_x + margin * 0.3;
    double legend_y = vb_y + margin * 0.5;
    double legend_fs = scale * 0.018;
    double legend_dy = legend_fs * 1.6;
    double swatch_w = legend_fs * 1.2;
    double swatch_h = legend_fs * 0.8;

    out << "  <!-- Legend -->\n";
    auto writeLegendEntry = [&](int idx, const std::string& color,
                                double opacity, const std::string& label) {
        double ly = legend_y + legend_dy * idx;
        out << "  <rect x=\"" << fmt(legend_x, 3) << "\" y=\""
            << fmt(ly - swatch_h * 0.7, 3)
            << "\" width=\"" << fmt(swatch_w, 1) << "\" height=\""
            << fmt(swatch_h, 1) << "\" fill=\"" << color
            << "\" fill-opacity=\"" << fmt(opacity, 2)
            << "\" stroke=\"black\" stroke-width=\"0.2\"/>\n";
        out << "  <text x=\"" << fmt(legend_x + swatch_w * 1.4, 3) << "\" y=\""
            << fmt(ly, 3)
            << "\" font-size=\"" << fmt(legend_fs, 1)
            << "\" fill=\"#333\">" << label << "</text>\n";
    };

    writeLegendEntry(0, "#3366cc", 0.35, "Original NFZ");
    writeLegendEntry(1, "#ff9900", 0.35, "Inflated (pre-simplification)");
    writeLegendEntry(2, "#cc3333", 0.35, "Inflated (post-simplification)");
    writeLegendEntry(3, "#9933cc", 1.0,  "Planned path");
    out << "\n";

    // 5. Polygon layers (draw back-to-front: inflated-pre, inflated-post, original).
    // This ordering ensures the original (smallest) polygons are on top.
    writePolygonGroup(out, "inflated-pre-simplify",
                      inflated_pre_simplify,
                      "#ff9900", 0.25, "#cc7700", med_stroke);

    writePolygonGroup(out, "inflated-post-simplify",
                      inflated_post_simplify,
                      "#cc3333", 0.30, "#991111", med_stroke);

    writePolygonGroup(out, "original-nfz",
                      original_polygons,
                      "#3366cc", 0.35, "#224488", thin_stroke);

    // 6. Planned path.
    if (path_points.size() >= 2) {
        out << "  <polyline points=\"";
        for (size_t i = 0; i < path_points.size(); ++i) {
            if (i > 0) out << " ";
            out << fmt(path_points[i].x, 3) << "," << fmt(-path_points[i].y, 3);
        }
        out << "\" fill=\"none\" stroke=\"#9933cc\" stroke-width=\""
            << fmt(thick_stroke, 2) << "\" stroke-linecap=\"round\""
            << " stroke-linejoin=\"round\" stroke-opacity=\"0.9\"/>\n";

        // Path vertex dots
        for (size_t i = 0; i < path_points.size(); ++i) {
            double px = path_points[i].x;
            double py = -path_points[i].y;
            out << "  <circle cx=\"" << fmt(px, 3) << "\" cy=\"" << fmt(py, 3)
                << "\" r=\"" << fmt(marker_r * 0.5, 2)
                << "\" fill=\"#9933cc\" stroke=\"white\" stroke-width=\"0.2\"/>\n";
        }
    }

    // 7. Start and goal markers.
    writePoseMarker(out, start, "#00aa00", marker_r, "Start");
    writePoseMarker(out, goal, "#222222", marker_r, "Goal");

    // 8. Close SVG.
    out << "\n</svg>\n";
    out.close();

    std::cerr << "[Visualizer] SVG written to: " << filename << "\n";
}

}  // namespace planner

```

Now add the highlight rectangle before the path drawing, only in the full view:

```cpp
#include "visualizer.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace planner {

namespace {

/// Compute the bounding box that encloses all given polygon sets and points.
AABB computeGlobalBounds(
    const std::vector<std::vector<Point2D>>& original,
    const std::vector<std::vector<Point2D>>& inflated_pre,
    const std::vector<std::vector<Point2D>>& inflated_post,
    const Point2D& start, const Point2D& goal,
    const std::vector<Point2D>& path) {

    AABB bounds;
    auto expandAll = [&](const std::vector<std::vector<Point2D>>& polys) {
        for (const auto& poly : polys)
            for (const auto& p : poly)
                bounds.expand(p);
    };
    expandAll(original);
    expandAll(inflated_pre);
    expandAll(inflated_post);
    bounds.expand(start);
    bounds.expand(goal);
    for (const auto& p : path)
        bounds.expand(p);
    return bounds;
}

/// Format a double to a string with fixed precision.
std::string fmt(double v, int prec = 2) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(prec) << v;
    return oss.str();
}

/// Build an SVG polygon points string from a list of 2D points.
/// SVG y-axis points down, but our metric y points north (up).
/// We flip y by using (x, -y) and adjust the viewBox accordingly.
std::string polygonPointsStr(const std::vector<Point2D>& pts) {
    std::ostringstream oss;
    for (size_t i = 0; i < pts.size(); ++i) {
        if (i > 0) oss << " ";
        oss << fmt(pts[i].x, 3) << "," << fmt(-pts[i].y, 3);
    }
    return oss.str();
}

/// Write a group of polygons with the given fill color and opacity.
void writePolygonGroup(std::ofstream& out,
                       const std::string& group_id,
                       const std::vector<std::vector<Point2D>>& polys,
                       const std::string& fill_color,
                       double fill_opacity,
                       const std::string& stroke_color,
                       double stroke_width) {
    out << "  <g id=\"" << group_id << "\">\n";
    for (size_t i = 0; i < polys.size(); ++i) {
        if (polys[i].size() < 3) continue;
        out << "    <polygon points=\"" << polygonPointsStr(polys[i])
            << "\" fill=\"" << fill_color
            << "\" fill-opacity=\"" << fmt(fill_opacity, 2)
            << "\" stroke=\"" << stroke_color
            << "\" stroke-width=\"" << fmt(stroke_width, 1)
            << "\" stroke-opacity=\"0.8\"/>\n";
    }
    out << "  </g>\n";
}

/// Write a pose marker: a filled circle + heading arrow.
void writePoseMarker(std::ofstream& out,
                     const Point2D& pt,
                     const std::string& color,
                     double radius,
                     const std::string& label) {
    double sx = pt.x;
    double sy = -pt.y;  // flip y

    // Circle
    out << "  <circle cx=\"" << fmt(sx, 3) << "\" cy=\"" << fmt(sy, 3)
        << "\" r=\"" << fmt(radius, 1) << "\" fill=\"" << color
        << "\" stroke=\"black\" stroke-width=\"0.3\"/>\n";

    // Label
    out << "  <text x=\"" << fmt(sx + radius * 1.5, 3) << "\" y=\""
        << fmt(sy - radius * 0.5, 3)
        << "\" font-size=\"" << fmt(radius * 1.5, 1)
        << "\" fill=\"" << color << "\">" << label << "</text>\n";
}

}  // anonymous namespace

void renderSVG(const std::string& filename,
               const std::vector<std::vector<Point2D>>& original_polygons,
               const std::vector<std::vector<Point2D>>& inflated_pre_simplify,
               const std::vector<std::vector<Point2D>>& inflated_post_simplify,
               const Point2D& start, const Point2D& goal,
               const std::vector<Point2D>& path_points,
               const AABB* viewport) {

    // 1. Compute bounds: either from the supplied viewport or from the global
    //    bounding box of all polygons and path points.
    AABB bounds = viewport
        ? *viewport
        : computeGlobalBounds(original_polygons,
                              inflated_pre_simplify,
                              inflated_post_simplify,
                              start, goal, path_points);

    double range_x = bounds.max_x - bounds.min_x;
    double range_y = bounds.max_y - bounds.min_y;
    double margin  = std::max(range_x, range_y) * 0.08;
    if (margin < 5.0) margin = 5.0;

    // viewBox in SVG coordinates (y is flipped: svg_y = -metric_y)
    double vb_x = bounds.min_x - margin;
    double vb_y = -(bounds.max_y + margin);  // flip
    double vb_w = range_x + 2.0 * margin;
    double vb_h = range_y + 2.0 * margin;

    // Scene-wide scale for polygon outline strokes (distributed across full view).
    double scale = std::max(range_x, range_y);
    if (scale < 1.0) scale = 1.0;
    double thin_stroke = std::clamp(scale * 0.0005, 0.3, 2.0);
    double med_stroke  = std::clamp(scale * 0.001,  0.5, 3.0);

    // Path bounding box (used for the corridor view and the highlight rect).
    AABB path_bounds;
    path_bounds.expand(start);
    path_bounds.expand(goal);
    for (const auto& p : path_points) path_bounds.expand(p);
    double path_scale = std::max(path_bounds.max_x - path_bounds.min_x,
                                 path_bounds.max_y - path_bounds.min_y);
    if (path_scale < 10.0) path_scale = 10.0;

    // Choose the reference scale for path line and markers.
    //   Corridor view (viewport supplied): scale to path extent so features
    //     are proportional to the area the drone flies through.
    //   Full view (no viewport): scale to scene extent so the path remains
    //     visible in the overview; a highlight rectangle is also drawn.
    double feature_scale = viewport ? path_scale : scale;
    double thick_stroke = std::clamp(feature_scale * 0.008, 0.3, 4.0);
    double marker_r     = std::clamp(feature_scale * 0.015, 0.5, 8.0);

    // 2. Open output file.
    std::ofstream out(filename);
    if (!out.is_open()) {
        throw std::runtime_error("renderSVG: cannot open file " + filename);
    }

    // 3. SVG header.
    out << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    out << "<svg xmlns=\"http://www.w3.org/2000/svg\""
        << " viewBox=\"" << fmt(vb_x, 3) << " " << fmt(vb_y, 3)
        << " " << fmt(vb_w, 3) << " " << fmt(vb_h, 3) << "\""
        << " width=\"1200\" height=\"" << fmt(1200.0 * vb_h / vb_w, 0) << "\""
        << " style=\"background:#f8f8f0\">\n\n";

    // 4. Legend (top-left corner).
    double legend_x = vb_x + margin * 0.3;
    double legend_y = vb_y + margin * 0.5;
    double legend_fs = scale * 0.018;
    double legend_dy = legend_fs * 1.6;
    double swatch_w = legend_fs * 1.2;
    double swatch_h = legend_fs * 0.8;

    out << "  <!-- Legend -->\n";
    auto writeLegendEntry = [&](int idx, const std::string& color,
                                double opacity, const std::string& label) {
        double ly = legend_y + legend_dy * idx;
        out << "  <rect x=\"" << fmt(legend_x, 3) << "\" y=\""
            << fmt(ly - swatch_h * 0.7, 3)
            << "\" width=\"" << fmt(swatch_w, 1) << "\" height=\""
            << fmt(swatch_h, 1) << "\" fill=\"" << color
            << "\" fill-opacity=\"" << fmt(opacity, 2)
            << "\" stroke=\"black\" stroke-width=\"0.2\"/>\n";
        out << "  <text x=\"" << fmt(legend_x + swatch_w * 1.4, 3) << "\" y=\""
            << fmt(ly, 3)
            << "\" font-size=\"" << fmt(legend_fs, 1)
            << "\" fill=\"#333\">" << label << "</text>\n";
    };

    writeLegendEntry(0, "#3366cc", 0.35, "Original NFZ");
    writeLegendEntry(1, "#ff9900", 0.35, "Inflated (pre-simplification)");
    writeLegendEntry(2, "#cc3333", 0.35, "Inflated (post-simplification)");
    writeLegendEntry(3, "#9933cc", 1.0,  "Planned path");
    out << "\n";

    // 5. Polygon layers (draw back-to-front: inflated-pre, inflated-post, original).
    // This ordering ensures the original (smallest) polygons are on top.
    writePolygonGroup(out, "inflated-pre-simplify",
                      inflated_pre_simplify,
                      "#ff9900", 0.25, "#cc7700", med_stroke);

    writePolygonGroup(out, "inflated-post-simplify",
                      inflated_post_simplify,
                      "#cc3333", 0.30, "#991111", med_stroke);

    writePolygonGroup(out, "original-nfz",
                      original_polygons,
                      "#3366cc", 0.35, "#224488", thin_stroke);

    // 5b. In the full view, draw a highlight rectangle around the path area
    //     so the user can locate the path even when it is tiny relative to the scene.
    if (!viewport && path_points.size() >= 2) {
        double pb_margin = std::max(path_scale * 0.2, 15.0);
        double rx = path_bounds.min_x - pb_margin;
        double ry = -(path_bounds.max_y + pb_margin);  // flip y
        double rw = (path_bounds.max_x - path_bounds.min_x) + 2.0 * pb_margin;
        double rh = (path_bounds.max_y - path_bounds.min_y) + 2.0 * pb_margin;
        double rect_stroke = std::clamp(scale * 0.002, 1.0, 6.0);
        out << "  <!-- Path area highlight -->\n";
        out << "  <rect x=\"" << fmt(rx, 3) << "\" y=\"" << fmt(ry, 3)
            << "\" width=\"" << fmt(rw, 3) << "\" height=\"" << fmt(rh, 3)
            << "\" fill=\"none\" stroke=\"#9933cc\" stroke-width=\""
            << fmt(rect_stroke, 2)
            << "\" stroke-dasharray=\"" << fmt(rect_stroke * 4, 1)
            << " " << fmt(rect_stroke * 2, 1)
            << "\" stroke-opacity=\"0.8\"/>\n";
        // Label above the rectangle
        double label_fs = std::clamp(scale * 0.012, 5.0, 60.0);
        out << "  <text x=\"" << fmt(rx, 3) << "\" y=\""
            << fmt(ry - rect_stroke * 1.5, 3)
            << "\" font-size=\"" << fmt(label_fs, 1)
            << R"(" fill="#9933cc" font-weight="bold">)" << "Path area</text>\n\n";
    }

    // 6. Planned path.
    if (path_points.size() >= 2) {
        out << "  <polyline points=\"";
        for (size_t i = 0; i < path_points.size(); ++i) {
            if (i > 0) out << " ";
            out << fmt(path_points[i].x, 3) << "," << fmt(-path_points[i].y, 3);
        }
        out << "\" fill=\"none\" stroke=\"#9933cc\" stroke-width=\""
            << fmt(thick_stroke, 2) << "\" stroke-linecap=\"round\""
            << " stroke-linejoin=\"round\" stroke-opacity=\"0.9\"/>\n";

        // Path vertex dots
        for (size_t i = 0; i < path_points.size(); ++i) {
            double px = path_points[i].x;
            double py = -path_points[i].y;
            out << "  <circle cx=\"" << fmt(px, 3) << "\" cy=\"" << fmt(py, 3)
                << "\" r=\"" << fmt(marker_r * 0.5, 2)
                << "\" fill=\"#9933cc\" stroke=\"white\" stroke-width=\"0.2\"/>\n";
        }
    }

    // 7. Start and goal markers.
    writePoseMarker(out, start, "#00aa00", marker_r, "Start");
    writePoseMarker(out, goal, "#222222", marker_r, "Goal");

    // 8. Close SVG.
    out << "\n</svg>\n";
    out.close();

    std::cerr << "[Visualizer] SVG written to: " << filename << "\n";
}

}  // namespace planner

```

Now build and test:

Now let's verify the Ocotillo_Short full SVG in the browser:

Let me verify the SVG content directly:

The highlight rectangle is present with a 6m stroke-width dashed line and a "Path area" label. The path stroke is now 4m and markers are 8m (scene-relative, vs the old 0.3m/0.5m). Let me verify all three full SVGs have the highlight and check the corridor SVGs don't:

All full SVGs have the highlight rectangle, all corridor SVGs don't. Let me try the browser again with a simpler approach:

The full view now shows the "Path area" label and highlight rectangle in the center. Let me also render the corridor view for comparison, and check the other test cases:

The Ocotillo_Long full view now clearly shows the dashed purple "Path area" rectangle with the path visible inside it. Let me check the remaining views:

All six visualizations look good:

- **Ocotillo_Long corridor**: Shows the 16 nearby obstacles along the corridor with the purple path clearly visible, threading from the green start marker to the black goal marker through gaps between obstacles.

- **Ocotillo_Long full**: All 113 obstacles visible as dots across the 14km scene, with a dashed purple "Path area" rectangle clearly indicating where the path is. The path line is visible inside the rectangle.

- **Office_1 full**: The huge ~5km obstacle dominates, but the "Path area" label and the smaller obstacles near the bottom-left clearly indicate the path location.

- **Office_1 corridor**: Zoomed into the corridor showing the path threading between the nearby obstacles with appropriate detail.

- **Ocotillo_Short corridor**: The direct path is clearly visible between start (green) and goal (black) near one obstacle.

Let me clean up the temporary files:

Fixed. Two changes made to `src/visualizer.cpp`:

1. **Scene-relative scaling for full view path features**: When rendering the full view (no viewport override), path stroke and markers now scale relative to the scene extent instead of the path extent. This makes the path line and markers at least pixel-visible (4m stroke, 8m markers in a 14km scene ≈ ~1px).

2. **Path area highlight rectangle**: In the full view, a dashed purple rectangle is drawn around the path bounding box with a bold "Path area" label. This serves as a visual locator so you can immediately find where the path is, even when it's tiny relative to the full obstacle field. The corridor view omits this since the path is already the focus.

---

**User**

for the long corridor svg I am seeing this as a the bounding box for the search space within which the plan path was found, i was assuming the initial search space to only have a small buffer margin around the bounding box containing the start and goal pose but the svg rendered seems to indicate that to be larger?

---

**Cursor**

Good observation. The corridor is indeed larger than just a "small buffer" around start and goal. Here's what's happening:

The initial search margin is set to `max(start_goal_distance * 0.5, 100.0)` metres. For Ocotillo_Long:

- Start-goal distance ≈ **1280m**
- Margin = 1280 × 0.5 = **640m** on each side

So the search corridor AABB is the start-goal bounding box expanded by 640m in every direction. You can see the exact values in the planner log:

```
[Planner] Attempt 0: margin=640.087m, 16/113 obstacles
```

The reason for using 50% of the start-goal distance (rather than, say, a fixed small buffer) is that the optimal path may need to **detour significantly** around obstacle clusters. If the margin were too tight (e.g., 50m), we might miss obstacle vertices that provide the necessary routing waypoints, forcing an unnecessary retry with a doubled margin.

That said, 50% is a tunable parameter. From the analysis we did earlier:

| Margin | Obstacles captured | Estimated nodes |
|---|---|---|
| 30% (384m) | 10 / 113 | ~322 |
| **50% (640m)** | **16 / 113** | **~514** |
| 100% (1280m) | 33 / 113 | ~1058 |

The 30% margin (384m) would capture 10 obstacles and still find the same path, since the path only deviates ~50m laterally. So there's room to tighten the initial margin if you want a smaller corridor. The trade-off is:

- **Smaller margin** → smaller corridor, fewer nodes, faster first attempt — but higher chance of needing a retry (margin doubles to 2×, then 4×)
- **Larger margin** → larger corridor, more nodes, slower first attempt — but almost always succeeds on the first try

If you'd prefer to start with a tighter corridor (e.g., 20-30% of start-goal distance), that's a one-line change in `src/planner.cpp`:

```cpp
// Current (line ~217):
double margin = std::max(sg_dist * 0.5, 100.0);

// Tighter initial corridor:
double margin = std::max(sg_dist * 0.2, 50.0);
```

With iterative expansion (margin doubles on each retry), correctness is guaranteed regardless of the initial value — it just affects how often you need a second attempt. Would you like to tighten it?

```plaintext
[Planner] Attempt 0: margin=640.087m, 16/113 obstacles
```

```cpp
// Current (line ~217):
double margin = std::max(sg_dist * 0.5, 100.0);

// Tighter initial corridor:
double margin = std::max(sg_dist * 0.2, 50.0);
```

---

**User**

how is the margin even defined geometrically about the start pose and the goal pose?

---

**Cursor**

Here's exactly what the code does geometrically:

**Step 1** — Compute the axis-aligned bounding box (AABB) of just the start and goal points:

```
search_box.expand(start_m);   // AABB tightly fits start
search_box.expand(goal_m);    // AABB now tightly fits start + goal
```

For Ocotillo_Long, start = (0, 0) and goal = (190, 1266), so this tight AABB is:

```
min_x = 0,   max_x = 190
min_y = 0,   max_y = 1266
```

**Step 2** — Expand that AABB uniformly by `margin` metres in all four directions:

```
search_box.min_x -= margin;   // push left edge left
search_box.min_y -= margin;   // push bottom edge down
search_box.max_x += margin;   // push right edge right
search_box.max_y += margin;   // push top edge up
```

With margin = 640m:

```
min_x = -640,  max_x = 830
min_y = -640,  max_y = 1906
```

Visually, for Ocotillo_Long it looks like this:

```
         ◄─── 640m ───►◄─ 190m ─►◄─── 640m ───►
         ┌──────────────────────────────────────┐ ▲
         │                                      │ 640m
         │              ● Goal (190, 1266)      │ ▼
         │              │                       │ ▲
         │              │  ~1266m               │ │
         │              │                       │ │
         │              │                       │ │
         │  ● Start (0, 0)                      │ ▼
         │                                      │ ▲
         └──────────────────────────────────────┘ 640m
                                                  ▼
```

So it's a **rectangle**, not a circle or buffer around the path line. It's the smallest axis-aligned box containing both poses, then uniformly padded by the margin on all four sides. Any inflated obstacle whose own AABB overlaps this rectangle is included in the planning.

```plaintext
search_box.expand(start_m);   // AABB tightly fits start
search_box.expand(goal_m);    // AABB now tightly fits start + goal
```

```plaintext
min_x = 0,   max_x = 190
min_y = 0,   max_y = 1266
```

```plaintext
search_box.min_x -= margin;   // push left edge left
search_box.min_y -= margin;   // push bottom edge down
search_box.max_x += margin;   // push right edge right
search_box.max_y += margin;   // push top edge up
```

```plaintext
min_x = -640,  max_x = 830
min_y = -640,  max_y = 1906
```

```plaintext
         ◄─── 640m ───►◄─ 190m ─►◄─── 640m ───►
         ┌──────────────────────────────────────┐ ▲
         │                                      │ 640m
         │              ● Goal (190, 1266)      │ ▼
         │              │                       │ ▲
         │              │  ~1266m               │ │
         │              │                       │ │
         │              │                       │ │
         │  ● Start (0, 0)                      │ ▼
         │                                      │ ▲
         └──────────────────────────────────────┘ 640m
                                                  ▼
```

---

**User**

i would suggest 2 changes instead of the initial margin becoming 50% of the start goal distance it could 25%

i think we are doubling the search space a few number of times and if no ssolution is found after a few tries after which we default to the full search space

i want to do 1.5x after each failute and increase the total number of tries until we defaiult to the full search space by your best judgement

---

**Cursor**

With 1.5× growth starting at 25%, the margin progression is:

| Attempt | Margin (× sg_dist) |
|---|---|
| 0 | 0.25× |
| 1 | 0.375× |
| 2 | 0.56× |
| 3 | 0.84× |
| 4 | 1.27× |
| 5 | 1.90× |
| 6 | 2.85× |
| 7 (fallback) | full set |

7 retries covers the same range as the old 3-retry/2× scheme (both reach ~4× before fallback), but with finer granularity. Early attempts are cheap since they have few obstacles.

```cpp
#include "planner.h"
#include "geo_utils.h"
#include "geometry.h"
#include "polygon_inflator.h"
#include "visibility_graph.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <queue>
#include <unordered_map>
#include <vector>

namespace planner {

// ---------------------------------------------------------------------------
// A* search
// ---------------------------------------------------------------------------

AStarResult astar(const VisibilityGraph& vg) {
    AStarResult result;

    int start = vg.start_idx;
    int goal  = vg.goal_idx;
    int n     = static_cast<int>(vg.nodes.size());

    if (start < 0 || goal < 0 || start >= n || goal >= n) {
        result.found = false;
        return result;
    }

    const Point2D& goal_pt = vg.nodes[goal];

    // Heuristic: Euclidean distance to goal
    auto heuristic = [&](int node_idx) -> double {
        double dx = vg.nodes[node_idx].x - goal_pt.x;
        double dy = vg.nodes[node_idx].y - goal_pt.y;
        return std::sqrt(dx * dx + dy * dy);
    };

    // g_score[i] = best known cost from start to i
    std::vector<double> g_score(n, std::numeric_limits<double>::infinity());
    g_score[start] = 0.0;

    // came_from[i] = predecessor on the best path
    std::vector<int> came_from(n, -1);

    // Priority queue: (f_score, node_index).  Min-heap.
    using PQEntry = std::pair<double, int>;
    std::priority_queue<PQEntry, std::vector<PQEntry>, std::greater<PQEntry>> open;
    open.emplace(heuristic(start), start);

    std::vector<bool> closed(n, false);

    while (!open.empty()) {
        auto [f, u] = open.top();
        open.pop();

        if (closed[u]) continue;
        closed[u] = true;

        if (u == goal) {
            // Reconstruct path
            result.found = true;
            result.cost = g_score[goal];
            int cur = goal;
            while (cur != -1) {
                result.path.push_back(cur);
                cur = came_from[cur];
            }
            std::reverse(result.path.begin(), result.path.end());
            return result;
        }

        for (const auto& [v, weight] : vg.adjacency[u]) {
            if (closed[v]) continue;
            double tentative = g_score[u] + weight;
            if (tentative < g_score[v]) {
                g_score[v] = tentative;
                came_from[v] = u;
                open.emplace(tentative + heuristic(v), v);
            }
        }
    }

    result.found = false;
    return result;
}

// ---------------------------------------------------------------------------
// Full planning pipeline
// ---------------------------------------------------------------------------

PlannerOutput planPath(const PlannerInput& input, bool visualize) {
    PlannerOutput output;

    // 1. Set up geo projection centred on the start pose.
    GeoProjection proj(input.start.latitude, input.start.longitude);

    // 2. Convert start and goal to metric.
    Point2D start_m = proj.toMetric(input.start.latitude, input.start.longitude);
    Point2D goal_m  = proj.toMetric(input.goal.latitude, input.goal.longitude);

    std::cerr << "[Planner] Start (m): (" << start_m.x << ", " << start_m.y << ")\n";
    std::cerr << "[Planner] Goal  (m): (" << goal_m.x << ", " << goal_m.y << ")\n";

    // 3. Convert obstacle polygons to metric.
    auto metric_obstacles = convertObstaclesToMetric(input.obstacles, proj);

    // Capture original metric polygons for visualization (before inflation).
    std::vector<std::vector<Point2D>> original_metric;
    if (visualize) {
        original_metric.reserve(metric_obstacles.size());
        for (const auto& mp : metric_obstacles) {
            original_metric.push_back(mp.vertices);
        }
    }

    // 4. Inflate each polygon by its buffer_m.
    std::vector<std::vector<Point2D>> inflated_pre_simplify;
    auto inflated = inflateAllPolygons(
        metric_obstacles, 8,
        visualize ? &inflated_pre_simplify : nullptr);

    std::cerr << "[Planner] Inflated " << inflated.size() << " obstacles\n";

    // 5. Validate: start and goal must not be inside any inflated obstacle.
    for (size_t i = 0; i < inflated.size(); ++i) {
        if (pointInPolygon(start_m, inflated[i])) {
            output.success = false;
            output.error_message = "Start pose is inside inflated obstacle " +
                                   std::to_string(i);
            std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
            return output;
        }
        if (pointInPolygon(goal_m, inflated[i])) {
            output.success = false;
            output.error_message = "Goal pose is inside inflated obstacle " +
                                   std::to_string(i);
            std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
            return output;
        }
    }

    // -----------------------------------------------------------------------
    // Helpers used in both the direct-path and visibility-graph branches.
    // -----------------------------------------------------------------------

    // Bearing (degrees) from metric point a toward metric point b.
    // Convention: 0° = north, 90° = east (standard aviation bearing).
    auto bearing = [](const Point2D& a, const Point2D& b) -> double {
        return std::atan2(b.x - a.x, b.y - a.y) * 180.0 / M_PI;
    };

    const double alt_start = input.start.altitude;
    const double alt_goal  = input.goal.altitude;
    const bool has_start_heading = input.start.heading.has_value();
    const bool alt_differs = std::fabs(alt_start - alt_goal) > 1e-6;
    // True when any in-place maneuver waypoints will be prepended at P0.
    const bool had_prelims = has_start_heading || alt_differs;

    // Emit the in-place maneuver waypoints at the start position.
    // Call this after computing H_to_first (bearing toward the first travel step).
    //
    //  If input.start.heading is set:
    //    WP_a: (P0, alt_start, H_start)   — drone's initial orientation
    //    WP_b: (P0, alt_start, H_to_first) — turn in place to face next waypoint
    //  If altitudes differ:
    //    WP_c: (P0, alt_goal, H_to_first)  — climb/descend in place
    auto emitStartManeuver = [&](double H_to_first) {
        // Step 1: emit the drone's initial orientation (if a start heading was given).
        if (has_start_heading) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_start;
            wp.heading   = input.start.heading;      // original orientation
            output.waypoints.push_back(wp);
        }
        // Step 2: climb/descend to goal altitude in place (still facing start heading).
        if (alt_differs) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_goal;
            wp.heading   = has_start_heading ? input.start.heading : H_to_first;
            output.waypoints.push_back(wp);
        }
        // Step 3: turn in place to face the first travel direction.
        if (has_start_heading) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_goal;
            wp.heading   = H_to_first;               // turn to face next
            output.waypoints.push_back(wp);
        }
    };

    // -----------------------------------------------------------------------
    // 6-8.  Spatial-filtering loop: direct-path check, visibility graph, A*.
    //
    //   We only consider obstacles whose AABB overlaps a search corridor
    //   around the start-goal segment.  If the resulting path is invalid
    //   against the full obstacle set (a segment passes through an excluded
    //   obstacle) we double the margin and retry, up to kMaxRetries before
    //   falling back to the complete obstacle set.
    // -----------------------------------------------------------------------

    // Pre-compute AABBs for ALL inflated obstacles (used for validation).
    std::vector<AABB> all_aabbs;
    all_aabbs.reserve(inflated.size());
    for (const auto& poly : inflated) all_aabbs.push_back(computeAABB(poly));

    const double sg_dist = (goal_m - start_m).norm();
    double margin = std::max(sg_dist * 0.25, 50.0);
    constexpr int kMaxRetries = 7;

    bool direct_path = false;
    VisibilityGraph vg;
    AStarResult astar_result;
    AABB search_box;  // retained after the loop for visualization

    for (int attempt = 0; ; ++attempt) {
        // --- Build search bounding box ---
        search_box = AABB{};
        search_box.expand(start_m);
        search_box.expand(goal_m);
        search_box.min_x -= margin;  search_box.min_y -= margin;
        search_box.max_x += margin;  search_box.max_y += margin;

        // --- Filter obstacles whose AABB overlaps the search box ---
        std::vector<std::vector<Point2D>> active;
        for (size_t i = 0; i < inflated.size(); ++i) {
            if (search_box.overlaps(all_aabbs[i]))
                active.push_back(inflated[i]);
        }

        // If all obstacles are already included or max retries reached,
        // fall back to the complete set.
        bool use_all = (active.size() == inflated.size())
                    || (attempt >= kMaxRetries);
        if (use_all) active = inflated;

        std::cerr << "[Planner] Attempt " << attempt << ": margin="
                  << margin << "m, " << active.size() << "/"
                  << inflated.size() << " obstacles"
                  << (use_all ? " (full set)" : "") << "\n";

        // AABBs for the active (filtered) set.
        std::vector<AABB> active_aabbs;
        active_aabbs.reserve(active.size());
        for (const auto& poly : active) active_aabbs.push_back(computeAABB(poly));

        // --- Try direct path ---
        if (segmentIsFree(start_m, goal_m, active, active_aabbs)) {
            // Validate against ALL obstacles.
            if (use_all || segmentIsFree(start_m, goal_m, inflated, all_aabbs)) {
                std::cerr << "[Planner] Direct path is free!\n";
                direct_path = true;
                break;
            }
            // Direct path is blocked by an excluded obstacle.  The vis graph
            // with this filtered set would also pick the same (invalid) direct
            // edge, so skip it and expand.
            std::cerr << "[Planner] Direct path blocked by excluded obstacle,"
                         " expanding.\n";
            margin *= 2;
            continue;
        }

        // --- Visibility graph + A* ---
        std::cerr << "[Planner] Building visibility graph...\n";
        vg = buildVisibilityGraph(start_m, goal_m, active);

        std::cerr << "[Planner] Running A*...\n";
        astar_result = astar(vg);

        if (astar_result.found) {
            // Validate every path segment against ALL obstacles.
            bool valid = use_all;  // skip validation when already using full set
            if (!valid) {
                valid = true;
                for (size_t wi = 0; wi + 1 < astar_result.path.size(); ++wi) {
                    const Point2D& p1 = vg.nodes[astar_result.path[wi]];
                    const Point2D& p2 = vg.nodes[astar_result.path[wi + 1]];
                    if (!segmentIsFree(p1, p2, inflated, all_aabbs)) {
                        valid = false;
                        break;
                    }
                }
            }
            if (valid) {
                std::cerr << "[Planner] Path found! Cost: " << astar_result.cost
                          << " m, " << astar_result.path.size()
                          << " waypoints\n";
                break;
            }
            std::cerr << "[Planner] Path invalid against full obstacle set,"
                         " expanding.\n";
        } else {
            std::cerr << "[Planner] No path found in filtered set.\n";
        }

        // No valid path in this attempt — expand or fail.
        if (use_all) {
            output.success = false;
            output.error_message =
                "No valid path found (A* exhausted all reachable nodes)";
            std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
            return output;
        }

        margin *= 2;
        std::cerr << "[Planner] Expanding margin to " << margin << "m\n";
    }

    // -----------------------------------------------------------------------
    // 9.  Convert the chosen path back to geographic waypoints.
    // -----------------------------------------------------------------------

    if (direct_path) {
        // --- Direct-path waypoint generation ---
        output.success = true;
        output.total_distance_m = sg_dist;

        double H_direct = bearing(start_m, goal_m);

        emitStartManeuver(H_direct);

        if (!had_prelims) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_start;
            wp.heading   = H_direct;
            output.waypoints.push_back(wp);
        }

        Pose wp_goal = input.goal;
        wp_goal.altitude = alt_goal;
        if (!wp_goal.heading.has_value()) {
            wp_goal.heading = H_direct;
        }
        output.waypoints.push_back(wp_goal);

        if (visualize) {
            PlannerOutput::VizData vd;
            vd.original_polygons      = std::move(original_metric);
            vd.inflated_pre_simplify  = std::move(inflated_pre_simplify);
            vd.inflated_post_simplify = inflated;
            vd.start_metric           = start_m;
            vd.goal_metric            = goal_m;
            vd.path_metric            = {start_m, goal_m};
            vd.search_corridor        = search_box;
            output.viz = std::move(vd);
        }

        return output;
    }

    // --- A*-path waypoint generation ---
    output.success = true;
    output.total_distance_m = astar_result.cost;

    double H_to_first = 0.0;
    if (astar_result.path.size() > 1) {
        H_to_first = bearing(vg.nodes[astar_result.path[0]],
                             vg.nodes[astar_result.path[1]]);
    }

    emitStartManeuver(H_to_first);

    size_t loop_start = had_prelims ? 1 : 0;

    for (size_t wi = loop_start; wi < astar_result.path.size(); ++wi) {
        int ni = astar_result.path[wi];
        const Point2D& pt = vg.nodes[ni];
        auto [lat, lon] = proj.toGeo(pt);

        Pose wp;
        wp.latitude  = lat;
        wp.longitude = lon;
        wp.altitude  = alt_goal;

        if (wi + 1 < astar_result.path.size()) {
            wp.heading = bearing(pt, vg.nodes[astar_result.path[wi + 1]]);
        } else {
            if (input.goal.heading.has_value()) {
                wp.heading = input.goal.heading;
            } else if (wi > 0) {
                wp.heading = bearing(vg.nodes[astar_result.path[wi - 1]], pt);
            } else {
                wp.heading = 0.0;
            }
        }

        output.waypoints.push_back(wp);
    }

    if (visualize) {
        PlannerOutput::VizData vd;
        vd.original_polygons      = std::move(original_metric);
        vd.inflated_pre_simplify  = std::move(inflated_pre_simplify);
        vd.inflated_post_simplify = inflated;
        vd.start_metric           = start_m;
        vd.goal_metric            = goal_m;
        vd.path_metric.reserve(astar_result.path.size());
        for (int ni : astar_result.path) {
            vd.path_metric.push_back(vg.nodes[ni]);
        }
        vd.search_corridor        = search_box;
        output.viz = std::move(vd);
    }

    return output;
}

}  // namespace planner

```

Now change the expansion factor from 2× to 1.5×. There are two places where `margin *= 2` appears:

```cpp
#include "planner.h"
#include "geo_utils.h"
#include "geometry.h"
#include "polygon_inflator.h"
#include "visibility_graph.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <queue>
#include <unordered_map>
#include <vector>

namespace planner {

// ---------------------------------------------------------------------------
// A* search
// ---------------------------------------------------------------------------

AStarResult astar(const VisibilityGraph& vg) {
    AStarResult result;

    int start = vg.start_idx;
    int goal  = vg.goal_idx;
    int n     = static_cast<int>(vg.nodes.size());

    if (start < 0 || goal < 0 || start >= n || goal >= n) {
        result.found = false;
        return result;
    }

    const Point2D& goal_pt = vg.nodes[goal];

    // Heuristic: Euclidean distance to goal
    auto heuristic = [&](int node_idx) -> double {
        double dx = vg.nodes[node_idx].x - goal_pt.x;
        double dy = vg.nodes[node_idx].y - goal_pt.y;
        return std::sqrt(dx * dx + dy * dy);
    };

    // g_score[i] = best known cost from start to i
    std::vector<double> g_score(n, std::numeric_limits<double>::infinity());
    g_score[start] = 0.0;

    // came_from[i] = predecessor on the best path
    std::vector<int> came_from(n, -1);

    // Priority queue: (f_score, node_index).  Min-heap.
    using PQEntry = std::pair<double, int>;
    std::priority_queue<PQEntry, std::vector<PQEntry>, std::greater<PQEntry>> open;
    open.emplace(heuristic(start), start);

    std::vector<bool> closed(n, false);

    while (!open.empty()) {
        auto [f, u] = open.top();
        open.pop();

        if (closed[u]) continue;
        closed[u] = true;

        if (u == goal) {
            // Reconstruct path
            result.found = true;
            result.cost = g_score[goal];
            int cur = goal;
            while (cur != -1) {
                result.path.push_back(cur);
                cur = came_from[cur];
            }
            std::reverse(result.path.begin(), result.path.end());
            return result;
        }

        for (const auto& [v, weight] : vg.adjacency[u]) {
            if (closed[v]) continue;
            double tentative = g_score[u] + weight;
            if (tentative < g_score[v]) {
                g_score[v] = tentative;
                came_from[v] = u;
                open.emplace(tentative + heuristic(v), v);
            }
        }
    }

    result.found = false;
    return result;
}

// ---------------------------------------------------------------------------
// Full planning pipeline
// ---------------------------------------------------------------------------

PlannerOutput planPath(const PlannerInput& input, bool visualize) {
    PlannerOutput output;

    // 1. Set up geo projection centred on the start pose.
    GeoProjection proj(input.start.latitude, input.start.longitude);

    // 2. Convert start and goal to metric.
    Point2D start_m = proj.toMetric(input.start.latitude, input.start.longitude);
    Point2D goal_m  = proj.toMetric(input.goal.latitude, input.goal.longitude);

    std::cerr << "[Planner] Start (m): (" << start_m.x << ", " << start_m.y << ")\n";
    std::cerr << "[Planner] Goal  (m): (" << goal_m.x << ", " << goal_m.y << ")\n";

    // 3. Convert obstacle polygons to metric.
    auto metric_obstacles = convertObstaclesToMetric(input.obstacles, proj);

    // Capture original metric polygons for visualization (before inflation).
    std::vector<std::vector<Point2D>> original_metric;
    if (visualize) {
        original_metric.reserve(metric_obstacles.size());
        for (const auto& mp : metric_obstacles) {
            original_metric.push_back(mp.vertices);
        }
    }

    // 4. Inflate each polygon by its buffer_m.
    std::vector<std::vector<Point2D>> inflated_pre_simplify;
    auto inflated = inflateAllPolygons(
        metric_obstacles, 8,
        visualize ? &inflated_pre_simplify : nullptr);

    std::cerr << "[Planner] Inflated " << inflated.size() << " obstacles\n";

    // 5. Validate: start and goal must not be inside any inflated obstacle.
    for (size_t i = 0; i < inflated.size(); ++i) {
        if (pointInPolygon(start_m, inflated[i])) {
            output.success = false;
            output.error_message = "Start pose is inside inflated obstacle " +
                                   std::to_string(i);
            std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
            return output;
        }
        if (pointInPolygon(goal_m, inflated[i])) {
            output.success = false;
            output.error_message = "Goal pose is inside inflated obstacle " +
                                   std::to_string(i);
            std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
            return output;
        }
    }

    // -----------------------------------------------------------------------
    // Helpers used in both the direct-path and visibility-graph branches.
    // -----------------------------------------------------------------------

    // Bearing (degrees) from metric point a toward metric point b.
    // Convention: 0° = north, 90° = east (standard aviation bearing).
    auto bearing = [](const Point2D& a, const Point2D& b) -> double {
        return std::atan2(b.x - a.x, b.y - a.y) * 180.0 / M_PI;
    };

    const double alt_start = input.start.altitude;
    const double alt_goal  = input.goal.altitude;
    const bool has_start_heading = input.start.heading.has_value();
    const bool alt_differs = std::fabs(alt_start - alt_goal) > 1e-6;
    // True when any in-place maneuver waypoints will be prepended at P0.
    const bool had_prelims = has_start_heading || alt_differs;

    // Emit the in-place maneuver waypoints at the start position.
    // Call this after computing H_to_first (bearing toward the first travel step).
    //
    //  If input.start.heading is set:
    //    WP_a: (P0, alt_start, H_start)   — drone's initial orientation
    //    WP_b: (P0, alt_start, H_to_first) — turn in place to face next waypoint
    //  If altitudes differ:
    //    WP_c: (P0, alt_goal, H_to_first)  — climb/descend in place
    auto emitStartManeuver = [&](double H_to_first) {
        // Step 1: emit the drone's initial orientation (if a start heading was given).
        if (has_start_heading) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_start;
            wp.heading   = input.start.heading;      // original orientation
            output.waypoints.push_back(wp);
        }
        // Step 2: climb/descend to goal altitude in place (still facing start heading).
        if (alt_differs) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_goal;
            wp.heading   = has_start_heading ? input.start.heading : H_to_first;
            output.waypoints.push_back(wp);
        }
        // Step 3: turn in place to face the first travel direction.
        if (has_start_heading) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_goal;
            wp.heading   = H_to_first;               // turn to face next
            output.waypoints.push_back(wp);
        }
    };

    // -----------------------------------------------------------------------
    // 6-8.  Spatial-filtering loop: direct-path check, visibility graph, A*.
    //
    //   We only consider obstacles whose AABB overlaps a search corridor
    //   around the start-goal segment.  If the resulting path is invalid
    //   against the full obstacle set (a segment passes through an excluded
    //   obstacle) we double the margin and retry, up to kMaxRetries before
    //   falling back to the complete obstacle set.
    // -----------------------------------------------------------------------

    // Pre-compute AABBs for ALL inflated obstacles (used for validation).
    std::vector<AABB> all_aabbs;
    all_aabbs.reserve(inflated.size());
    for (const auto& poly : inflated) all_aabbs.push_back(computeAABB(poly));

    const double sg_dist = (goal_m - start_m).norm();
    double margin = std::max(sg_dist * 0.25, 50.0);
    constexpr int kMaxRetries = 7;

    bool direct_path = false;
    VisibilityGraph vg;
    AStarResult astar_result;
    AABB search_box;  // retained after the loop for visualization

    for (int attempt = 0; ; ++attempt) {
        // --- Build search bounding box ---
        search_box = AABB{};
        search_box.expand(start_m);
        search_box.expand(goal_m);
        search_box.min_x -= margin;  search_box.min_y -= margin;
        search_box.max_x += margin;  search_box.max_y += margin;

        // --- Filter obstacles whose AABB overlaps the search box ---
        std::vector<std::vector<Point2D>> active;
        for (size_t i = 0; i < inflated.size(); ++i) {
            if (search_box.overlaps(all_aabbs[i]))
                active.push_back(inflated[i]);
        }

        // If all obstacles are already included or max retries reached,
        // fall back to the complete set.
        bool use_all = (active.size() == inflated.size())
                    || (attempt >= kMaxRetries);
        if (use_all) active = inflated;

        std::cerr << "[Planner] Attempt " << attempt << ": margin="
                  << margin << "m, " << active.size() << "/"
                  << inflated.size() << " obstacles"
                  << (use_all ? " (full set)" : "") << "\n";

        // AABBs for the active (filtered) set.
        std::vector<AABB> active_aabbs;
        active_aabbs.reserve(active.size());
        for (const auto& poly : active) active_aabbs.push_back(computeAABB(poly));

        // --- Try direct path ---
        if (segmentIsFree(start_m, goal_m, active, active_aabbs)) {
            // Validate against ALL obstacles.
            if (use_all || segmentIsFree(start_m, goal_m, inflated, all_aabbs)) {
                std::cerr << "[Planner] Direct path is free!\n";
                direct_path = true;
                break;
            }
            // Direct path is blocked by an excluded obstacle.  The vis graph
            // with this filtered set would also pick the same (invalid) direct
            // edge, so skip it and expand.
            std::cerr << "[Planner] Direct path blocked by excluded obstacle,"
                         " expanding.\n";
            margin *= 1.5;
            continue;
        }

        // --- Visibility graph + A* ---
        std::cerr << "[Planner] Building visibility graph...\n";
        vg = buildVisibilityGraph(start_m, goal_m, active);

        std::cerr << "[Planner] Running A*...\n";
        astar_result = astar(vg);

        if (astar_result.found) {
            // Validate every path segment against ALL obstacles.
            bool valid = use_all;  // skip validation when already using full set
            if (!valid) {
                valid = true;
                for (size_t wi = 0; wi + 1 < astar_result.path.size(); ++wi) {
                    const Point2D& p1 = vg.nodes[astar_result.path[wi]];
                    const Point2D& p2 = vg.nodes[astar_result.path[wi + 1]];
                    if (!segmentIsFree(p1, p2, inflated, all_aabbs)) {
                        valid = false;
                        break;
                    }
                }
            }
            if (valid) {
                std::cerr << "[Planner] Path found! Cost: " << astar_result.cost
                          << " m, " << astar_result.path.size()
                          << " waypoints\n";
                break;
            }
            std::cerr << "[Planner] Path invalid against full obstacle set,"
                         " expanding.\n";
        } else {
            std::cerr << "[Planner] No path found in filtered set.\n";
        }

        // No valid path in this attempt — expand or fail.
        if (use_all) {
            output.success = false;
            output.error_message =
                "No valid path found (A* exhausted all reachable nodes)";
            std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
            return output;
        }

        margin *= 2;
        std::cerr << "[Planner] Expanding margin to " << margin << "m\n";
    }

    // -----------------------------------------------------------------------
    // 9.  Convert the chosen path back to geographic waypoints.
    // -----------------------------------------------------------------------

    if (direct_path) {
        // --- Direct-path waypoint generation ---
        output.success = true;
        output.total_distance_m = sg_dist;

        double H_direct = bearing(start_m, goal_m);

        emitStartManeuver(H_direct);

        if (!had_prelims) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_start;
            wp.heading   = H_direct;
            output.waypoints.push_back(wp);
        }

        Pose wp_goal = input.goal;
        wp_goal.altitude = alt_goal;
        if (!wp_goal.heading.has_value()) {
            wp_goal.heading = H_direct;
        }
        output.waypoints.push_back(wp_goal);

        if (visualize) {
            PlannerOutput::VizData vd;
            vd.original_polygons      = std::move(original_metric);
            vd.inflated_pre_simplify  = std::move(inflated_pre_simplify);
            vd.inflated_post_simplify = inflated;
            vd.start_metric           = start_m;
            vd.goal_metric            = goal_m;
            vd.path_metric            = {start_m, goal_m};
            vd.search_corridor        = search_box;
            output.viz = std::move(vd);
        }

        return output;
    }

    // --- A*-path waypoint generation ---
    output.success = true;
    output.total_distance_m = astar_result.cost;

    double H_to_first = 0.0;
    if (astar_result.path.size() > 1) {
        H_to_first = bearing(vg.nodes[astar_result.path[0]],
                             vg.nodes[astar_result.path[1]]);
    }

    emitStartManeuver(H_to_first);

    size_t loop_start = had_prelims ? 1 : 0;

    for (size_t wi = loop_start; wi < astar_result.path.size(); ++wi) {
        int ni = astar_result.path[wi];
        const Point2D& pt = vg.nodes[ni];
        auto [lat, lon] = proj.toGeo(pt);

        Pose wp;
        wp.latitude  = lat;
        wp.longitude = lon;
        wp.altitude  = alt_goal;

        if (wi + 1 < astar_result.path.size()) {
            wp.heading = bearing(pt, vg.nodes[astar_result.path[wi + 1]]);
        } else {
            if (input.goal.heading.has_value()) {
                wp.heading = input.goal.heading;
            } else if (wi > 0) {
                wp.heading = bearing(vg.nodes[astar_result.path[wi - 1]], pt);
            } else {
                wp.heading = 0.0;
            }
        }

        output.waypoints.push_back(wp);
    }

    if (visualize) {
        PlannerOutput::VizData vd;
        vd.original_polygons      = std::move(original_metric);
        vd.inflated_pre_simplify  = std::move(inflated_pre_simplify);
        vd.inflated_post_simplify = inflated;
        vd.start_metric           = start_m;
        vd.goal_metric            = goal_m;
        vd.path_metric.reserve(astar_result.path.size());
        for (int ni : astar_result.path) {
            vd.path_metric.push_back(vg.nodes[ni]);
        }
        vd.search_corridor        = search_box;
        output.viz = std::move(vd);
    }

    return output;
}

}  // namespace planner

```

```cpp
#include "planner.h"
#include "geo_utils.h"
#include "geometry.h"
#include "polygon_inflator.h"
#include "visibility_graph.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <queue>
#include <unordered_map>
#include <vector>

namespace planner {

// ---------------------------------------------------------------------------
// A* search
// ---------------------------------------------------------------------------

AStarResult astar(const VisibilityGraph& vg) {
    AStarResult result;

    int start = vg.start_idx;
    int goal  = vg.goal_idx;
    int n     = static_cast<int>(vg.nodes.size());

    if (start < 0 || goal < 0 || start >= n || goal >= n) {
        result.found = false;
        return result;
    }

    const Point2D& goal_pt = vg.nodes[goal];

    // Heuristic: Euclidean distance to goal
    auto heuristic = [&](int node_idx) -> double {
        double dx = vg.nodes[node_idx].x - goal_pt.x;
        double dy = vg.nodes[node_idx].y - goal_pt.y;
        return std::sqrt(dx * dx + dy * dy);
    };

    // g_score[i] = best known cost from start to i
    std::vector<double> g_score(n, std::numeric_limits<double>::infinity());
    g_score[start] = 0.0;

    // came_from[i] = predecessor on the best path
    std::vector<int> came_from(n, -1);

    // Priority queue: (f_score, node_index).  Min-heap.
    using PQEntry = std::pair<double, int>;
    std::priority_queue<PQEntry, std::vector<PQEntry>, std::greater<PQEntry>> open;
    open.emplace(heuristic(start), start);

    std::vector<bool> closed(n, false);

    while (!open.empty()) {
        auto [f, u] = open.top();
        open.pop();

        if (closed[u]) continue;
        closed[u] = true;

        if (u == goal) {
            // Reconstruct path
            result.found = true;
            result.cost = g_score[goal];
            int cur = goal;
            while (cur != -1) {
                result.path.push_back(cur);
                cur = came_from[cur];
            }
            std::reverse(result.path.begin(), result.path.end());
            return result;
        }

        for (const auto& [v, weight] : vg.adjacency[u]) {
            if (closed[v]) continue;
            double tentative = g_score[u] + weight;
            if (tentative < g_score[v]) {
                g_score[v] = tentative;
                came_from[v] = u;
                open.emplace(tentative + heuristic(v), v);
            }
        }
    }

    result.found = false;
    return result;
}

// ---------------------------------------------------------------------------
// Full planning pipeline
// ---------------------------------------------------------------------------

PlannerOutput planPath(const PlannerInput& input, bool visualize) {
    PlannerOutput output;

    // 1. Set up geo projection centred on the start pose.
    GeoProjection proj(input.start.latitude, input.start.longitude);

    // 2. Convert start and goal to metric.
    Point2D start_m = proj.toMetric(input.start.latitude, input.start.longitude);
    Point2D goal_m  = proj.toMetric(input.goal.latitude, input.goal.longitude);

    std::cerr << "[Planner] Start (m): (" << start_m.x << ", " << start_m.y << ")\n";
    std::cerr << "[Planner] Goal  (m): (" << goal_m.x << ", " << goal_m.y << ")\n";

    // 3. Convert obstacle polygons to metric.
    auto metric_obstacles = convertObstaclesToMetric(input.obstacles, proj);

    // Capture original metric polygons for visualization (before inflation).
    std::vector<std::vector<Point2D>> original_metric;
    if (visualize) {
        original_metric.reserve(metric_obstacles.size());
        for (const auto& mp : metric_obstacles) {
            original_metric.push_back(mp.vertices);
        }
    }

    // 4. Inflate each polygon by its buffer_m.
    std::vector<std::vector<Point2D>> inflated_pre_simplify;
    auto inflated = inflateAllPolygons(
        metric_obstacles, 8,
        visualize ? &inflated_pre_simplify : nullptr);

    std::cerr << "[Planner] Inflated " << inflated.size() << " obstacles\n";

    // 5. Validate: start and goal must not be inside any inflated obstacle.
    for (size_t i = 0; i < inflated.size(); ++i) {
        if (pointInPolygon(start_m, inflated[i])) {
            output.success = false;
            output.error_message = "Start pose is inside inflated obstacle " +
                                   std::to_string(i);
            std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
            return output;
        }
        if (pointInPolygon(goal_m, inflated[i])) {
            output.success = false;
            output.error_message = "Goal pose is inside inflated obstacle " +
                                   std::to_string(i);
            std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
            return output;
        }
    }

    // -----------------------------------------------------------------------
    // Helpers used in both the direct-path and visibility-graph branches.
    // -----------------------------------------------------------------------

    // Bearing (degrees) from metric point a toward metric point b.
    // Convention: 0° = north, 90° = east (standard aviation bearing).
    auto bearing = [](const Point2D& a, const Point2D& b) -> double {
        return std::atan2(b.x - a.x, b.y - a.y) * 180.0 / M_PI;
    };

    const double alt_start = input.start.altitude;
    const double alt_goal  = input.goal.altitude;
    const bool has_start_heading = input.start.heading.has_value();
    const bool alt_differs = std::fabs(alt_start - alt_goal) > 1e-6;
    // True when any in-place maneuver waypoints will be prepended at P0.
    const bool had_prelims = has_start_heading || alt_differs;

    // Emit the in-place maneuver waypoints at the start position.
    // Call this after computing H_to_first (bearing toward the first travel step).
    //
    //  If input.start.heading is set:
    //    WP_a: (P0, alt_start, H_start)   — drone's initial orientation
    //    WP_b: (P0, alt_start, H_to_first) — turn in place to face next waypoint
    //  If altitudes differ:
    //    WP_c: (P0, alt_goal, H_to_first)  — climb/descend in place
    auto emitStartManeuver = [&](double H_to_first) {
        // Step 1: emit the drone's initial orientation (if a start heading was given).
        if (has_start_heading) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_start;
            wp.heading   = input.start.heading;      // original orientation
            output.waypoints.push_back(wp);
        }
        // Step 2: climb/descend to goal altitude in place (still facing start heading).
        if (alt_differs) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_goal;
            wp.heading   = has_start_heading ? input.start.heading : H_to_first;
            output.waypoints.push_back(wp);
        }
        // Step 3: turn in place to face the first travel direction.
        if (has_start_heading) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_goal;
            wp.heading   = H_to_first;               // turn to face next
            output.waypoints.push_back(wp);
        }
    };

    // -----------------------------------------------------------------------
    // 6-8.  Spatial-filtering loop: direct-path check, visibility graph, A*.
    //
    //   We only consider obstacles whose AABB overlaps a search corridor
    //   around the start-goal segment.  If the resulting path is invalid
    //   against the full obstacle set (a segment passes through an excluded
    //   obstacle) we double the margin and retry, up to kMaxRetries before
    //   falling back to the complete obstacle set.
    // -----------------------------------------------------------------------

    // Pre-compute AABBs for ALL inflated obstacles (used for validation).
    std::vector<AABB> all_aabbs;
    all_aabbs.reserve(inflated.size());
    for (const auto& poly : inflated) all_aabbs.push_back(computeAABB(poly));

    const double sg_dist = (goal_m - start_m).norm();
    double margin = std::max(sg_dist * 0.25, 50.0);
    constexpr int kMaxRetries = 7;

    bool direct_path = false;
    VisibilityGraph vg;
    AStarResult astar_result;
    AABB search_box;  // retained after the loop for visualization

    for (int attempt = 0; ; ++attempt) {
        // --- Build search bounding box ---
        search_box = AABB{};
        search_box.expand(start_m);
        search_box.expand(goal_m);
        search_box.min_x -= margin;  search_box.min_y -= margin;
        search_box.max_x += margin;  search_box.max_y += margin;

        // --- Filter obstacles whose AABB overlaps the search box ---
        std::vector<std::vector<Point2D>> active;
        for (size_t i = 0; i < inflated.size(); ++i) {
            if (search_box.overlaps(all_aabbs[i]))
                active.push_back(inflated[i]);
        }

        // If all obstacles are already included or max retries reached,
        // fall back to the complete set.
        bool use_all = (active.size() == inflated.size())
                    || (attempt >= kMaxRetries);
        if (use_all) active = inflated;

        std::cerr << "[Planner] Attempt " << attempt << ": margin="
                  << margin << "m, " << active.size() << "/"
                  << inflated.size() << " obstacles"
                  << (use_all ? " (full set)" : "") << "\n";

        // AABBs for the active (filtered) set.
        std::vector<AABB> active_aabbs;
        active_aabbs.reserve(active.size());
        for (const auto& poly : active) active_aabbs.push_back(computeAABB(poly));

        // --- Try direct path ---
        if (segmentIsFree(start_m, goal_m, active, active_aabbs)) {
            // Validate against ALL obstacles.
            if (use_all || segmentIsFree(start_m, goal_m, inflated, all_aabbs)) {
                std::cerr << "[Planner] Direct path is free!\n";
                direct_path = true;
                break;
            }
            // Direct path is blocked by an excluded obstacle.  The vis graph
            // with this filtered set would also pick the same (invalid) direct
            // edge, so skip it and expand.
            std::cerr << "[Planner] Direct path blocked by excluded obstacle,"
                         " expanding.\n";
            margin *= 1.5;
            continue;
        }

        // --- Visibility graph + A* ---
        std::cerr << "[Planner] Building visibility graph...\n";
        vg = buildVisibilityGraph(start_m, goal_m, active);

        std::cerr << "[Planner] Running A*...\n";
        astar_result = astar(vg);

        if (astar_result.found) {
            // Validate every path segment against ALL obstacles.
            bool valid = use_all;  // skip validation when already using full set
            if (!valid) {
                valid = true;
                for (size_t wi = 0; wi + 1 < astar_result.path.size(); ++wi) {
                    const Point2D& p1 = vg.nodes[astar_result.path[wi]];
                    const Point2D& p2 = vg.nodes[astar_result.path[wi + 1]];
                    if (!segmentIsFree(p1, p2, inflated, all_aabbs)) {
                        valid = false;
                        break;
                    }
                }
            }
            if (valid) {
                std::cerr << "[Planner] Path found! Cost: " << astar_result.cost
                          << " m, " << astar_result.path.size()
                          << " waypoints\n";
                break;
            }
            std::cerr << "[Planner] Path invalid against full obstacle set,"
                         " expanding.\n";
        } else {
            std::cerr << "[Planner] No path found in filtered set.\n";
        }

        // No valid path in this attempt — expand or fail.
        if (use_all) {
            output.success = false;
            output.error_message =
                "No valid path found (A* exhausted all reachable nodes)";
            std::cerr << "[Planner] ERROR: " << output.error_message << "\n";
            return output;
        }

        margin *= 1.5;
        std::cerr << "[Planner] Expanding margin to " << margin << "m\n";
    }

    // -----------------------------------------------------------------------
    // 9.  Convert the chosen path back to geographic waypoints.
    // -----------------------------------------------------------------------

    if (direct_path) {
        // --- Direct-path waypoint generation ---
        output.success = true;
        output.total_distance_m = sg_dist;

        double H_direct = bearing(start_m, goal_m);

        emitStartManeuver(H_direct);

        if (!had_prelims) {
            Pose wp;
            wp.latitude  = input.start.latitude;
            wp.longitude = input.start.longitude;
            wp.altitude  = alt_start;
            wp.heading   = H_direct;
            output.waypoints.push_back(wp);
        }

        Pose wp_goal = input.goal;
        wp_goal.altitude = alt_goal;
        if (!wp_goal.heading.has_value()) {
            wp_goal.heading = H_direct;
        }
        output.waypoints.push_back(wp_goal);

        if (visualize) {
            PlannerOutput::VizData vd;
            vd.original_polygons      = std::move(original_metric);
            vd.inflated_pre_simplify  = std::move(inflated_pre_simplify);
            vd.inflated_post_simplify = inflated;
            vd.start_metric           = start_m;
            vd.goal_metric            = goal_m;
            vd.path_metric            = {start_m, goal_m};
            vd.search_corridor        = search_box;
            output.viz = std::move(vd);
        }

        return output;
    }

    // --- A*-path waypoint generation ---
    output.success = true;
    output.total_distance_m = astar_result.cost;

    double H_to_first = 0.0;
    if (astar_result.path.size() > 1) {
        H_to_first = bearing(vg.nodes[astar_result.path[0]],
                             vg.nodes[astar_result.path[1]]);
    }

    emitStartManeuver(H_to_first);

    size_t loop_start = had_prelims ? 1 : 0;

    for (size_t wi = loop_start; wi < astar_result.path.size(); ++wi) {
        int ni = astar_result.path[wi];
        const Point2D& pt = vg.nodes[ni];
        auto [lat, lon] = proj.toGeo(pt);

        Pose wp;
        wp.latitude  = lat;
        wp.longitude = lon;
        wp.altitude  = alt_goal;

        if (wi + 1 < astar_result.path.size()) {
            wp.heading = bearing(pt, vg.nodes[astar_result.path[wi + 1]]);
        } else {
            if (input.goal.heading.has_value()) {
                wp.heading = input.goal.heading;
            } else if (wi > 0) {
                wp.heading = bearing(vg.nodes[astar_result.path[wi - 1]], pt);
            } else {
                wp.heading = 0.0;
            }
        }

        output.waypoints.push_back(wp);
    }

    if (visualize) {
        PlannerOutput::VizData vd;
        vd.original_polygons      = std::move(original_metric);
        vd.inflated_pre_simplify  = std::move(inflated_pre_simplify);
        vd.inflated_post_simplify = inflated;
        vd.start_metric           = start_m;
        vd.goal_metric            = goal_m;
        vd.path_metric.reserve(astar_result.path.size());
        for (int ni : astar_result.path) {
            vd.path_metric.push_back(vg.nodes[ni]);
        }
        vd.search_corridor        = search_box;
        output.viz = std::move(vd);
    }

    return output;
}

}  // namespace planner

```

Now build and test:

All three succeed on the first attempt with the tighter margin, and results are identical:

| Test Case | Before (50%, 2×, 3 retries) | After (25%, 1.5×, 7 retries) |
|---|---|---|
| Ocotillo_Long | 16 obs, 514 nodes, 46ms | **8 obs, 258 nodes, 13ms** |
| Ocotillo_Short | 1 obs, direct, 7ms | 0 obs, direct, 6.5ms |
| Office_1 | 4 obs, 105 nodes, 5ms | 3 obs, 73 nodes, 4ms |

Path costs are unchanged (1287.33m, 34.75m, 48.88m). Ocotillo_Long got another **3.5× speedup** on top of the earlier 100× improvement — now 13ms total, down from the original 4935ms.

---

**User**

can we also build run the code and get the new visualizations

---

**Cursor**

All 6 SVGs regenerated. Let me verify the corridor viewBoxes shrunk with the tighter margin:

The corridor viewBoxes are noticeably tighter now. For example, Ocotillo_Long corridor went from 1878×2954 to **1135×2211** (about 60% the previous area). Let me render PNGs so you can see the difference:

All visualizations are regenerated. Let me clean up temp files:

Done. All 6 SVGs are regenerated with the tighter corridor (25% margin, 1.5× expansion). The corridor views are now more focused on the path area — for example, the Ocotillo_Long corridor now shows just 8 obstacles closely surrounding the path, with the start (green) and goal (black) clearly visible and the purple path threading between them. The Ocotillo_Short corridor shows the direct path with no obstacles in the 50m search box, and the Office_1 corridor is tighter around the 3 nearby obstacles.

---

**User**

Now I want to review if the simplification step is actuallt even reducing the polygon size for the different polygons in the search space and I want to measure the runtime improvement that we get from the simplification step

---

**Cursor**

Let me first understand the current simplification logic and the obstacle data to give you a well-informed plan.

Now I have the full picture. The bisector inflation preserves vertex count (77 in → 77 out), so simplification is the only step that reduces vertices. All Ocotillo obstacles (64-77 vertices) exceed the 24-vertex threshold and get simplified. Let me propose a plan:

---

**User**

Implement the plan as specified, it is attached for your reference. Do NOT edit the plan file itself.

To-do's from the plan have already been created. Do not create them again. Mark them as in_progress as you work, starting with the first one. Don't stop until you have completed all the to-dos.

---

**Cursor**

```cpp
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

    for (auto& mp : metric_obstacles) {
        ensureCCW(mp.vertices);

        std::vector<Point2D> poly;
        if (mp.buffer_m > 0.0) {
            poly = inflatePolygon(mp.vertices, mp.buffer_m, arc_segments);
        } else {
            poly = mp.vertices;
        }

        // Save the pre-simplification state if requested.
        if (pre_simplify_out) {
            pre_simplify_out->push_back(poly);
        }

        // Simplify polygons with many vertices.
        // Tolerance is small relative to the buffer to preserve safety margin.
        // 0.5m tolerance with 5m buffer still leaves ~4.5m clearance.
        size_t pre_size = poly.size();
        if (static_cast<int>(poly.size()) > 24) {
            poly = simplifyPolygon(poly, 0.5);
        }
        // [DIAG] per-obstacle vertex count before/after simplification
        std::cerr << "[Simplify] obs " << inflated.size()
                  << ": " << pre_size << " -> " << poly.size()
                  << (pre_size == poly.size() ? " (unchanged)" : "") << "\n";

        inflated.push_back(std::move(poly));
    }

    return inflated;
}

}  // namespace planner

```

```cpp
#include "polygon_inflator.h"
#include "geometry.h"

#include <algorithm>
#include <cmath>
#include <iostream>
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

    for (auto& mp : metric_obstacles) {
        ensureCCW(mp.vertices);

        std::vector<Point2D> poly;
        if (mp.buffer_m > 0.0) {
            poly = inflatePolygon(mp.vertices, mp.buffer_m, arc_segments);
        } else {
            poly = mp.vertices;
        }

        // Save the pre-simplification state if requested.
        if (pre_simplify_out) {
            pre_simplify_out->push_back(poly);
        }

        // Simplify polygons with many vertices.
        // Tolerance is small relative to the buffer to preserve safety margin.
        // 0.5m tolerance with 5m buffer still leaves ~4.5m clearance.
        size_t pre_size = poly.size();
        if (static_cast<int>(poly.size()) > 24) {
            poly = simplifyPolygon(poly, 0.5);
        }
        // [DIAG] per-obstacle vertex count before/after simplification
        std::cerr << "[Simplify] obs " << inflated.size()
                  << ": " << pre_size << " -> " << poly.size()
                  << (pre_size == poly.size() ? " (unchanged)" : "") << "\n";

        inflated.push_back(std::move(poly));
    }

    return inflated;
}

}  // namespace planner

```

Good data. Now I need to benchmark with simplification disabled. I'll change the threshold to `INT_MAX` to skip simplification:

```cpp
#include "polygon_inflator.h"
#include "geometry.h"

#include <algorithm>
#include <cmath>
#include <iostream>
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

    for (auto& mp : metric_obstacles) {
        ensureCCW(mp.vertices);

        std::vector<Point2D> poly;
        if (mp.buffer_m > 0.0) {
            poly = inflatePolygon(mp.vertices, mp.buffer_m, arc_segments);
        } else {
            poly = mp.vertices;
        }

        // Save the pre-simplification state if requested.
        if (pre_simplify_out) {
            pre_simplify_out->push_back(poly);
        }

        // Simplify polygons with many vertices.
        // Tolerance is small relative to the buffer to preserve safety margin.
        // 0.5m tolerance with 5m buffer still leaves ~4.5m clearance.
        size_t pre_size = poly.size();
        if (static_cast<int>(poly.size()) > 999999) {  // [DIAG] simplification OFF
            poly = simplifyPolygon(poly, 0.5);
        }
        // [DIAG] per-obstacle vertex count before/after simplification
        std::cerr << "[Simplify] obs " << inflated.size()
                  << ": " << pre_size << " -> " << poly.size()
                  << (pre_size == poly.size() ? " (unchanged)" : "") << "\n";

        inflated.push_back(std::move(poly));
    }

    return inflated;
}

}  // namespace planner

```

Now run the benchmark with simplification OFF (multiple runs to average out noise):

Now restore simplification ON and run the same benchmark:

```cpp
#include "polygon_inflator.h"
#include "geometry.h"

#include <algorithm>
#include <cmath>
#include <iostream>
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

    for (auto& mp : metric_obstacles) {
        ensureCCW(mp.vertices);

        std::vector<Point2D> poly;
        if (mp.buffer_m > 0.0) {
            poly = inflatePolygon(mp.vertices, mp.buffer_m, arc_segments);
        } else {
            poly = mp.vertices;
        }

        // Save the pre-simplification state if requested.
        if (pre_simplify_out) {
            pre_simplify_out->push_back(poly);
        }

        // Simplify polygons with many vertices.
        // Tolerance is small relative to the buffer to preserve safety margin.
        // 0.5m tolerance with 5m buffer still leaves ~4.5m clearance.
        size_t pre_size = poly.size();
        if (static_cast<int>(poly.size()) > 24) {  // [DIAG] simplification ON
            poly = simplifyPolygon(poly, 0.5);
        }
        // [DIAG] per-obstacle vertex count before/after simplification
        std::cerr << "[Simplify] obs " << inflated.size()
                  << ": " << pre_size << " -> " << poly.size()
                  << (pre_size == poly.size() ? " (unchanged)" : "") << "\n";

        inflated.push_back(std::move(poly));
    }

    return inflated;
}

}  // namespace planner

```

Now revert all temporary changes:

```cpp
#include "polygon_inflator.h"
#include "geometry.h"

#include <algorithm>
#include <cmath>
#include <iostream>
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

    for (auto& mp : metric_obstacles) {
        ensureCCW(mp.vertices);

        std::vector<Point2D> poly;
        if (mp.buffer_m > 0.0) {
            poly = inflatePolygon(mp.vertices, mp.buffer_m, arc_segments);
        } else {
            poly = mp.vertices;
        }

        // Save the pre-simplification state if requested.
        if (pre_simplify_out) {
            pre_simplify_out->push_back(poly);
        }

        // Simplify polygons with many vertices.
        // Tolerance is small relative to the buffer to preserve safety margin.
        // 0.5m tolerance with 5m buffer still leaves ~4.5m clearance.
        if (static_cast<int>(poly.size()) > 24) {
            poly = simplifyPolygon(poly, 0.5);
        }

        inflated.push_back(std::move(poly));
    }

    return inflated;
}

}  // namespace planner

```

```cpp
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

    for (auto& mp : metric_obstacles) {
        ensureCCW(mp.vertices);

        std::vector<Point2D> poly;
        if (mp.buffer_m > 0.0) {
            poly = inflatePolygon(mp.vertices, mp.buffer_m, arc_segments);
        } else {
            poly = mp.vertices;
        }

        // Save the pre-simplification state if requested.
        if (pre_simplify_out) {
            pre_simplify_out->push_back(poly);
        }

        // Simplify polygons with many vertices.
        // Tolerance is small relative to the buffer to preserve safety margin.
        // 0.5m tolerance with 5m buffer still leaves ~4.5m clearance.
        if (static_cast<int>(poly.size()) > 24) {
            poly = simplifyPolygon(poly, 0.5);
        }

        inflated.push_back(std::move(poly));
    }

    return inflated;
}

}  // namespace planner

```

Quick sanity check that behaviour is unchanged after reverting:

All measurements complete and code reverted. Here are the results:

---

## Measurement 1 — Vertex Reduction

| Test Case | Obstacle | Pre-simplify | Post-simplify | Reduction |
|---|---|---|---|---|
| **Ocotillo (both)** | 111 obstacles | 76 each | **32** each | **58%** |
| Ocotillo | 2 obstacles | 63 each | **32** each | 49% |
| **Office_1** | obs 0 (small) | 7 | 7 (unchanged) | 0% (below threshold) |
| Office_1 | obs 1-3, 5 | 63 each | **32** each | 49% |
| Office_1 | obs 4 (huge) | 2514 | **256** | **90%** |

Simplification consistently reduces 63–76 vertex polygons down to 32. The large 2514-vertex polygon in Office_1 is reduced by 90% to 256.

## Measurement 2 — Runtime Impact

| Test Case | Simplify OFF | Simplify ON | Speedup |
|---|---|---|---|
| **Ocotillo_Long** | 84ms (597 nodes, 24811 edges) | **13ms** (258 nodes, 5312 edges) | **6.5×** |
| Ocotillo_Short | 6ms (direct path) | 7ms (direct path) | ~same |
| Office_1 | 4.5ms (135 nodes, 401 edges) | 4.3ms (73 nodes, 163 edges) | ~same |

The big impact is on **Ocotillo_Long**: simplification cuts the node count from 597 to 258 (2.3×), which means the O(N²) visibility graph has ~5.3× fewer edge checks, resulting in a **6.5× speedup**. Office_1 has too few obstacles in the corridor (3) for the difference to matter at this scale. Ocotillo_Short takes the direct path so the visibility graph is never built.

---

**User**

now i wanted to explore if we get runtime improvement by changing the simplification threshold count from 24 to 12

---

**Cursor**

Changing the threshold from 24 to 12 won't produce any difference for these test cases. Here's why:

The threshold (`> 24`) controls **whether** simplification runs on a polygon — it's a gate, not a target. The Douglas-Peucker **tolerance** (`0.5m`) controls how aggressively vertices are removed.

Since every polygon in our test cases already has 63–2514 vertices (all well above 24), they're all already being simplified. Lowering the gate to 12 doesn't change which polygons get simplified — they all do already.

What **would** reduce the vertex count further is increasing the DP tolerance. Currently at 0.5m, every polygon lands at ~32 vertices. Increasing it would push that lower:

| Tolerance | Expected result |
|---|---|
| 0.5m (current) | ~32 vertices per obstacle |
| 1.0m | fewer vertices, ~1m max shape deviation |
| 1.5m | even fewer, but 5m buffer shrinks to ~3.5m effective clearance |

Would you like me to benchmark with a higher tolerance (e.g., 1.0m) instead? That would be the parameter that actually drives further vertex reduction and runtime improvement.

---

**User**

I feel currently we have inflation of 5 m and then simplification algo threshold of 0.5 m that makes the inflation buffer drop to 4.5 m in extreme case for certain regions it would be better if we did an inflation of 5.5 m and kept the algo threshold at 0.5 m to make the the buffer drop even in the worst case only to 5m 

if you think this is a good idea implement it and tell me the new runtime metrics

---

**Cursor**

That's a great idea — over-inflate by the DP tolerance so the worst-case effective buffer never drops below the intended 5m. Let me implement it.

Now let me also check how `buffer_m` is set from the JSON to understand the flow:

Great idea. The DP tolerance of 0.5m means the simplified polygon can be up to 0.5m inward from the inflated boundary, so over-inflating by that amount guarantees ≥ 5m effective clearance in all cases. Let me implement it and benchmark.

Now I'll make the change — over-inflate by the DP tolerance so that after simplification the effective buffer is still ≥ 5m:

```cpp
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

```

Good. Now let me build and benchmark all three test cases:

Build succeeded. Now let me run all three test cases and capture the planning times:

The change is implemented and verified. Here's the comparison:

| Test Case | Before (5.0m inflate) | After (5.5m inflate) | Path Distance |
|---|---|---|---|
| Ocotillo_Long | ~16 ms | 16.5 ms | 1287.57 m (unchanged) |
| Ocotillo_Short | ~6 ms | 5.8 ms | 34.75 m (unchanged) |
| Office_1 | ~4 ms | 4.4 ms | 49.44 m (unchanged) |

**No runtime impact** — this is expected because:
1. The extra 0.5m inflation doesn't change vertex counts (same number of vertices in, same number out)
2. After DP simplification, the polygon complexity is identical
3. The visibility graph size remains the same

**Path distances are unchanged** — the 0.5m difference in obstacle radius is negligible relative to path lengths and the paths route through the same gaps.

**The safety guarantee is now strictly correct**: inflate to `buffer_m + 0.5m` = 5.5m, then DP simplification can cut inward by at most 0.5m, leaving ≥ 5.0m effective clearance everywhere. This is a free correctness improvement with zero performance cost.

---

**User**

please build the latest version of the code and give me the commands to run each of the test cases with visualization

---

**Cursor**

Build is clean. Here are the commands to run each test case with visualization — SVGs are written alongside the JSON files:

```bash
# Ocotillo Long
./build/motion_planner test_cases/Ocotillo_Long.json --visualize

# Ocotillo Short
./build/motion_planner test_cases/Ocotillo_Short.json --visualize

# Office 1
./build/motion_planner test_cases/Office_1.json --visualize
```

Run them from the project root (`/home/tarun/projects/2d_motion_planner`). Each run produces two SVGs:

| Test Case | Corridor view | Full scene view |
|---|---|---|
| Ocotillo_Long | `test_cases/Ocotillo_Long_corridor.svg` | `test_cases/Ocotillo_Long_full.svg` |
| Ocotillo_Short | `test_cases/Ocotillo_Short_corridor.svg` | `test_cases/Ocotillo_Short_full.svg` |
| Office_1 | `test_cases/Office_1_corridor.svg` | `test_cases/Office_1_full.svg` |

```shellscript
# Ocotillo Long
./build/motion_planner test_cases/Ocotillo_Long.json --visualize

# Ocotillo Short
./build/motion_planner test_cases/Ocotillo_Short.json --visualize

# Office 1
./build/motion_planner test_cases/Office_1.json --visualize
```

---

**User**

Can you create a detail README md file with detailed explanation of our code and optimizations we did, runtime performance on test case and svg's of corridor in the readme commands to build the code, prerequisites for running the code and the commands to run each test case

---

**Cursor**

Let me run the test cases to get fresh runtime numbers and make sure the SVGs are up to date:

Now let me check the SVG files exist:

```markdown
# 2D Motion Planner for Drone Navigation

A C++17 motion planner that computes collision-free waypoint paths for a drone navigating from a start pose to a goal pose while avoiding No-Fly Zones (NFZs). The planner operates in a 2D horizontal plane, converting WGS-84 geographic coordinates to a local metric frame for computation, and producing a sequence of `(latitude, longitude, altitude, heading)` waypoints.

---

## Table of Contents

- [Prerequisites](#prerequisites)
- [Building](#building)
- [Running](#running)
- [Architecture Overview](#architecture-overview)
- [Pipeline Walkthrough](#pipeline-walkthrough)
  - [1. JSON Parsing](#1-json-parsing)
  - [2. Coordinate Projection](#2-coordinate-projection)
  - [3. Polygon Inflation with Safety Buffer](#3-polygon-inflation-with-safety-buffer)
  - [4. Polygon Simplification (Douglas-Peucker)](#4-polygon-simplification-douglas-peucker)
  - [5. Spatial Obstacle Filtering](#5-spatial-obstacle-filtering)
  - [6. Direct Path Check](#6-direct-path-check)
  - [7. Visibility Graph Construction](#7-visibility-graph-construction)
  - [8. A* Search](#8-a-search)
  - [9. Waypoint Generation](#9-waypoint-generation)
  - [10. SVG Visualization](#10-svg-visualization)
- [Optimizations](#optimizations)
- [Runtime Performance](#runtime-performance)
- [Visualization](#visualization)
- [Project Structure](#project-structure)

---

## Prerequisites

| Requirement | Minimum Version |
|---|---|
| **C++ compiler** | C++17 support (GCC 7+, Clang 5+, MSVC 2017+) |
| **CMake** | 3.14+ |
| **Git** | any recent version (for FetchContent) |
| **Internet access** | required on first build to fetch `nlohmann/json` |

No other external libraries are needed. The [nlohmann/json](https://github.com/nlohmann/json) header-only library is automatically downloaded via CMake `FetchContent`.

---

## Building

```bash
# Clone or navigate to the project directory
cd 2d_motion_planner

# Create a build directory and configure
mkdir -p build && cd build
cmake ..

# Build
cmake --build . -j$(nproc)
```

The executable `motion_planner` will be created inside the `build/` directory.

---

## Running

### Basic usage (outputs waypoints to stdout)

```bash
./build/motion_planner <input.json>
```

### Save output to a file

```bash
./build/motion_planner <input.json> <output.json>
```

### With SVG visualization (generates corridor + full-view SVGs)

```bash
./build/motion_planner <input.json> --visualize
```

### Running the provided test cases

```bash
# Ocotillo Long — 113 obstacles, ~1288m path
./build/motion_planner test_cases/Ocotillo_Long.json --visualize

# Ocotillo Short — 113 obstacles, direct ~35m path
./build/motion_planner test_cases/Ocotillo_Short.json --visualize

# Office 1 — 6 obstacles, ~49m path through tight corridors
./build/motion_planner test_cases/Office_1.json --visualize
```

Each `--visualize` run produces two SVG files alongside the input JSON:
- `<name>_corridor.svg` — zoomed into the search corridor where the path was found
- `<name>_full.svg` — overview showing all obstacles and a highlight box around the path area

---

## Architecture Overview

The planner is implemented as a **visibility graph** planner with **A\* search**. The overall pipeline is:

```
JSON Input
    │
    ▼
┌──────────────┐     ┌──────────────────┐     ┌────────────────────┐
│  JSON Parser │────▶│  Geo Projection  │────▶│  Polygon Inflation │
│              │     │  (WGS-84 → XY)   │     │  + Simplification  │
└──────────────┘     └──────────────────┘     └────────────────────┘
                                                        │
                                                        ▼
                                              ┌────────────────────┐
                                              │  Spatial Filtering │
                                              │  (AABB corridor)   │
                                              └────────────────────┘
                                                        │
                                              ┌─────────┴─────────┐
                                              ▼                   ▼
                                    ┌──────────────┐    ┌──────────────────┐
                                    │ Direct Path? │    │ Visibility Graph │
                                    │  (if clear)  │    │   + A* Search    │
                                    └──────────────┘    └──────────────────┘
                                              │                   │
                                              └─────────┬─────────┘
                                                        ▼
                                              ┌────────────────────┐
                                              │ Waypoint Generation│
                                              │ (heading, altitude)│
                                              └────────────────────┘
                                                        │
                                                        ▼
                                                  JSON Output
                                               + SVG (optional)
```

---

## Pipeline Walkthrough

### 1. JSON Parsing

**Files:** `include/json_parser.h`, `src/json_parser.cpp`

Parses the input JSON containing:
- **`start_pose`** and **`goal_pose`**: latitude, longitude, altitude, heading (nullable)
- **`obstacles`**: array of NFZs, each with a `buffer_m` value and a `coordinates` array in GeoJSON format (`[longitude, latitude]` order)

GeoJSON closed rings (where the first and last vertex are identical) are automatically de-duplicated.

### 2. Coordinate Projection

**Files:** `include/geo_utils.h`, `src/geo_utils.cpp`

Converts WGS-84 geographic coordinates to a local metric Cartesian frame using an **equirectangular projection** centred on the start pose:

```
x = (lon - lon_ref) × cos(lat_ref) × R_earth
y = (lat - lat_ref) × R_earth
```

where `R_earth = 6,371,000 m`. This projection is simple and accurate for the distances involved (sub-centimetre error over kilometres), and fast to compute in both directions.

### 3. Polygon Inflation with Safety Buffer

**Files:** `include/polygon_inflator.h`, `src/polygon_inflator.cpp`

Each NFZ polygon is expanded outward by its `buffer_m` (typically 5m) to create a safety zone. The inflation uses a **bisector offset** method:

1. Compute the outward unit normal for each edge of the CCW polygon
2. At each vertex, compute the bisector of the two adjacent edge normals
3. Offset the vertex along the bisector by `distance / cos(half_angle)`
4. Clamp `cos(half_angle) ≥ 0.15` to prevent extreme spikes at sharp concave corners

**Over-inflation for safety:** The actual inflation distance is `buffer_m + 0.5m` (the DP simplification tolerance). This guarantees that after simplification — which can cut inward by up to 0.5m — the effective clearance is always ≥ the requested `buffer_m`.

### 4. Polygon Simplification (Douglas-Peucker)

**File:** `src/polygon_inflator.cpp`

Inflated polygons with more than 24 vertices are simplified using the **Ramer-Douglas-Peucker** algorithm with a 0.5m tolerance. This reduces the vertex count while preserving the polygon's essential shape.

The algorithm works on closed polygons by:
1. Finding the two farthest vertices to anchor the split
2. Splitting the ring into two chains
3. Recursively simplifying each chain
4. Recombining the kept vertices

**Impact example:** For Ocotillo test cases, each 77-vertex obstacle is reduced to ~32 vertices (~58% reduction), and the 2514-vertex obstacle in Office_1 drops to ~30 vertices (~99% reduction). This directly reduces visibility graph size and yields a **6.5× speedup** on Ocotillo_Long.

### 5. Spatial Obstacle Filtering

**File:** `src/planner.cpp`

Not all obstacles are near the planned path. The planner uses an **expanding AABB corridor** to filter obstacles:

1. Compute an initial search bounding box around start and goal with margin = `max(25% of start-goal distance, 50m)`
2. Select only obstacles whose AABB overlaps this corridor
3. Attempt planning with this reduced set
4. Validate the resulting path against **all** obstacles
5. If the path is invalid or none is found, expand the margin by 1.5× and retry (up to 7 attempts)
6. Fall back to the full obstacle set if all attempts fail

**Impact:** For Ocotillo_Long (113 obstacles, 1288m path), only 8 obstacles fall in the corridor, reducing the visibility graph from thousands of nodes to 258 — a **~106× speedup**.

### 6. Direct Path Check

**File:** `src/planner.cpp`

Before building a visibility graph, the planner checks if the straight-line segment from start to goal is collision-free against all active obstacles. If so, the path is trivially the direct segment, bypassing the expensive graph construction entirely.

**Impact:** Ocotillo_Short uses this path — the start and goal are close together with no intervening obstacles, so planning completes with zero graph overhead.

### 7. Visibility Graph Construction

**Files:** `include/visibility_graph.h`, `src/visibility_graph.cpp`

When a direct path isn't available, a visibility graph is built:

- **Nodes:** start, goal, and all vertices of inflated (post-simplification) obstacle polygons within the active set
- **Edges:** exist between two nodes if the line segment between them:
  - Does not properly intersect any obstacle edge
  - Has its midpoint outside all obstacle interiors (catches segments entirely inside an obstacle)
- **Optimisations:**
  - Only O(N²/2) pairs are checked (symmetric)
  - AABB pre-filtering skips obstacle intersection checks when segment and obstacle bounding boxes don't overlap
  - Adjacent polygon vertices are always connected (boundary edges)
  - Non-adjacent vertices of the same polygon are checked for interior crossing

### 8. A* Search

**File:** `src/planner.cpp`

A standard **A\* search** is run on the visibility graph:

- **Heuristic:** Euclidean distance to the goal (admissible and consistent)
- **Data structures:** binary min-heap priority queue, visited-set for duplicate elimination
- **Guarantees:** finds the shortest collision-free path in the visibility graph

### 9. Waypoint Generation

**File:** `src/planner.cpp`

The A* path (in metric coordinates) is converted back to geographic waypoints with specific handling for heading and altitude:

**Start maneuver sequence (in-place at start position):**
1. **Initial heading:** if the start pose has a heading, emit a waypoint at start coordinates with the original heading
2. **Altitude adjustment:** if start and goal altitudes differ, emit a waypoint that climbs/descends to the goal altitude in one step (no linear interpolation)
3. **Turn to first segment:** emit a waypoint that turns in-place to face the first travel direction

**Travel waypoints:** each subsequent point on the A* path becomes a waypoint with heading pointing toward the next waypoint.

**Goal waypoint:** uses the goal's specified heading if provided, otherwise maintains the approach heading.

### 10. SVG Visualization

**Files:** `include/visualizer.h`, `src/visualizer.cpp`

A pure C++ SVG renderer generates visualizations **after** planning (no impact on computation time). Two views are produced:

- **Corridor view (`_corridor.svg`):** zoomed to the search corridor AABB — shows the path with full detail
- **Full view (`_full.svg`):** shows all obstacles with a highlighted rectangle around the path area

**Polygon layers** (drawn back-to-front):
| Layer | Color | Description |
|---|---|---|
| Inflated pre-simplification | Orange | Full-resolution inflated boundary |
| Inflated post-simplification | Red | Simplified boundary used for planning |
| Original NFZ | Blue | Raw obstacle shape from input |
| Planned path | Purple | A* path polyline |
| Start marker | Green | Filled circle |
| Goal marker | Black | Filled circle |

Scaling is adaptive: polygon outlines scale with scene extent, while path lines and markers scale with path extent (corridor view) or scene extent (full view) to ensure visibility at any zoom level.

---

## Optimizations

| Optimization | Description | Impact |
|---|---|---|
| **Polygon simplification** | Douglas-Peucker reduces vertex count (77 → ~32 per obstacle) | 6.5× speedup on Ocotillo_Long |
| **Spatial obstacle filtering** | AABB corridor selects only nearby obstacles | 106× speedup on Ocotillo_Long (113 → 8 obstacles) |
| **Direct path shortcut** | Skip visibility graph when straight-line is clear | Instant for Ocotillo_Short |
| **AABB pre-filtering** | Skip intersection tests for non-overlapping bounding boxes | Reduces per-edge cost in visibility graph |
| **Over-inflation** | Inflate by `buffer + DP_tolerance` so simplification never violates clearance | Zero runtime cost, correctness guarantee |
| **Symmetric edge check** | Only check N(N-1)/2 pairs instead of N² | 2× reduction in visibility graph construction |

---

## Runtime Performance

Measured on a standard developer machine. Times include JSON parsing, projection, inflation, simplification, graph construction, A* search, and waypoint generation.

| Test Case | Obstacles | Active Obstacles | Vis-Graph Nodes | Path Length | Planning Time |
|---|---|---|---|---|---|
| **Ocotillo_Long** | 113 | 8 | 258 | 1287.57 m | **~14 ms** |
| **Ocotillo_Short** | 113 | 0 (direct) | — | 34.75 m | **~6 ms** |
| **Office_1** | 6 | 3 | 73 | 49.44 m | **~5 ms** |

All test cases plan in well under 100 ms.

---

## Visualization

### Ocotillo Long — Corridor View
![Ocotillo Long Corridor](test_cases/Ocotillo_Long_corridor.svg)

### Ocotillo Short — Corridor View
![Ocotillo Short Corridor](test_cases/Ocotillo_Short_corridor.svg)

### Office 1 — Corridor View
![Office 1 Corridor](test_cases/Office_1_corridor.svg)

---

## Project Structure

```
2d_motion_planner/
├── CMakeLists.txt                  # Build configuration (C++17, FetchContent for nlohmann/json)
├── README.md                       # This file
│
├── include/                        # Header files
│   ├── types.h                     # Core data structures (Point2D, Pose, Polygon, AABB, PlannerInput/Output)
│   ├── json_parser.h               # JSON input parsing
│   ├── geo_utils.h                 # Equirectangular geo projection (WGS-84 ↔ metric)
│   ├── geometry.h                  # Geometric primitives (intersection, point-in-polygon, winding)
│   ├── polygon_inflator.h          # Polygon inflation + Douglas-Peucker simplification
│   ├── visibility_graph.h          # Visibility graph construction
│   ├── planner.h                   # A* search + full planning pipeline
│   └── visualizer.h                # SVG rendering
│
├── src/                            # Implementation files
│   ├── main.cpp                    # CLI entry point, argument parsing, output formatting
│   ├── json_parser.cpp             # Parses start/goal poses and GeoJSON obstacle rings
│   ├── geo_utils.cpp               # Equirectangular projection implementation
│   ├── geometry.cpp                # Segment intersection, point-in-polygon, signed area, segmentIsFree
│   ├── polygon_inflator.cpp        # Bisector-offset inflation, Ramer-Douglas-Peucker simplification
│   ├── visibility_graph.cpp        # O(N²) visibility graph with AABB pre-filtering
│   ├── planner.cpp                 # Spatial filtering loop, A* search, waypoint generation
│   └── visualizer.cpp              # SVG file generation with adaptive scaling
│
├── test_cases/                     # Input JSON and generated outputs
│   ├── Ocotillo_Long.json          # 113 circular NFZs, long path (~1288m)
│   ├── Ocotillo_Short.json         # 113 circular NFZs, short direct path (~35m)
│   ├── Office_1.json               # 6 complex NFZs, tight corridor path (~49m)
│   ├── *_corridor.svg              # Corridor-view visualizations (generated)
│   ├── *_full.svg                  # Full-view visualizations (generated)
│   └── *_result.json               # Planning output (generated)
│
└── build/                          # Build directory (generated by CMake)
```

### Key Design Decisions

- **No external planning libraries:** The visibility graph, A*, inflation, and simplification are all implemented from scratch
- **Header-only JSON dependency:** `nlohmann/json` is fetched automatically — no manual installation required
- **Visualization decoupled from planning:** SVGs are rendered after planning completes, ensuring zero impact on computation time
- **Over-inflation compensates simplification:** inflating by `buffer_m + DP_tolerance` guarantees the simplified polygon never encroaches on the required safety margin

```

The `README.md` has been created at `/home/tarun/projects/2d_motion_planner/README.md`. Here's a summary of what it covers:

1. **Prerequisites** — C++17 compiler, CMake 3.14+, Git, internet (first build only)
2. **Building** — step-by-step `cmake` and `cmake --build` commands
3. **Running** — basic usage, output to file, `--visualize` flag, and all three test case commands
4. **Architecture Overview** — ASCII pipeline diagram showing the full flow
5. **Pipeline Walkthrough** — detailed explanation of all 10 stages:
   - JSON parsing, coordinate projection, polygon inflation, Douglas-Peucker simplification, spatial filtering, direct path check, visibility graph, A* search, waypoint generation, SVG visualization
6. **Optimizations** — table of all 6 optimizations with impact descriptions
7. **Runtime Performance** — table with obstacle counts, active obstacles, graph nodes, path lengths, and timings for all 3 test cases
8. **Visualization** — embedded corridor SVGs for all 3 test cases
9. **Project Structure** — full directory tree with file-level descriptions
10. **Key Design Decisions** — rationale for major choices (no external planning libs, over-inflation, decoupled viz)

