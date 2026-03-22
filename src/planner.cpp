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
