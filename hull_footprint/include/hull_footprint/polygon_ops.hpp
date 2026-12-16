#pragma once
// Convex hull, exact outward offset and measures of ground-plane polygons (no ROS graph).
#include <vector>

#include "hull_footprint/polygon.hpp"

namespace hull_footprint
{
// Counter-clockwise convex hull without collinear or duplicate vertices (Andrew's monotone
// chain). Throws std::invalid_argument for fewer than 3 non-collinear points.
Polygon convex_hull(const std::vector<Point2> & points);

// Outward offset of a counter-clockwise convex polygon: every edge moves out by `delta`
// along its normal and neighbouring edges are re-intersected. Where that mitre would lie
// more than 2 * delta from the vertex (interior angle below 60 deg), the corner is cut by
// the line tangent to the delta circle around the vertex, perpendicular to its bisector,
// so every edge of the result lies at least `delta` from the polygon. (Sagar et al. push
// each vertex away from the centroid instead, which gives a thin polygon's long edges far
// less than `delta`.)
Polygon offset_outward(const Polygon & convex_ccw, double delta);

// The padding of Sagar, Long and Garcia Santiago (CoDIT 2026, Eq. 8): each vertex pushed by `delta` away from
// the vertex centroid. Throws std::invalid_argument for fewer than 3 vertices, a negative delta, or a vertex on the
// centroid.
Polygon centroid_push(const Polygon & polygon, double delta);

// How a hull is padded: the exact outward offset or the paper's centroid push.
enum class Padding { ExactOffset, CentroidPush };

// offset_outward, or the convex hull of centroid_push, of a counter-clockwise convex polygon.
Polygon pad(const Polygon & convex_ccw, double delta, Padding padding);

// Symmetric Hausdorff distance between the two polygon boundaries (sampled at <= 5 mm).
double hausdorff(const Polygon & a, const Polygon & b);

double area(const Polygon & polygon);
// Largest vertex distance from the origin (the base frame): Nav2's circumscribed radius.
double circumscribed_radius(const Polygon & polygon);
}  // namespace hull_footprint
