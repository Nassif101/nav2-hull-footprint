#include "hull_footprint/polygon.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace hull_footprint
{
Containment contains(const Polygon & convex_polygon, const std::vector<Point2> & points)
{
  if (convex_polygon.size() < 3) throw std::invalid_argument("Footprint polygon needs at least 3 vertices");
  double twice_area = 0.0;
  for (size_t i = 0; i < convex_polygon.size(); ++i) {
    const auto & a = convex_polygon[i];
    const auto & b = convex_polygon[(i + 1) % convex_polygon.size()];
    twice_area += a[0] * b[1] - b[0] * a[1];
  }
  const double winding = twice_area > 0.0 ? 1.0 : -1.0;  // +1 counter-clockwise
  double margin = std::numeric_limits<double>::infinity();
  for (const auto & p : points) {
    for (size_t i = 0; i < convex_polygon.size(); ++i) {
      const auto & a = convex_polygon[i];
      const auto & b = convex_polygon[(i + 1) % convex_polygon.size()];
      const double ex = b[0] - a[0], ey = b[1] - a[1];
      // Left of a counter-clockwise edge is inside.
      const double distance = winding * (ex * (p[1] - a[1]) - ey * (p[0] - a[0])) / std::hypot(ex, ey);
      margin = std::min(margin, distance);
    }
  }
  return {margin >= 0.0, margin};
}
}  // namespace hull_footprint
