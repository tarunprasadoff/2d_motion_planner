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
