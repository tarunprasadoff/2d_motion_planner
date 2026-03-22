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
