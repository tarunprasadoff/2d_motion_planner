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
