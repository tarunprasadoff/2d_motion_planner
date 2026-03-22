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
