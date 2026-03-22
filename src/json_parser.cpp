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
