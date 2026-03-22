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
