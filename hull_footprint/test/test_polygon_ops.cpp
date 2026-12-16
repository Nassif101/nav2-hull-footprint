#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <random>
#include <stdexcept>

#include "hull_footprint/polygon_ops.hpp"

namespace hf = hull_footprint;

namespace
{
double cross(const hf::Point2 & o, const hf::Point2 & a, const hf::Point2 & b)
{
  return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
}

// Outward distance of p from the line of the counter-clockwise edge a -> b (positive outside).
double outward(const hf::Point2 & a, const hf::Point2 & b, const hf::Point2 & p)
{
  return -cross(a, b, p) / std::hypot(b[0] - a[0], b[1] - a[1]);
}

double segment_distance(const hf::Point2 & a, const hf::Point2 & b, const hf::Point2 & p)
{
  const double ex = b[0] - a[0], ey = b[1] - a[1];
  const double t = std::clamp(((p[0] - a[0]) * ex + (p[1] - a[1]) * ey) / (ex * ex + ey * ey), 0.0, 1.0);
  return std::hypot(p[0] - a[0] - t * ex, p[1] - a[1] - t * ey);
}

double boundary_distance(const hf::Polygon & polygon, const hf::Point2 & p)
{
  double best = INFINITY;
  for (size_t i = 0; i < polygon.size(); ++i) {
    best = std::min(best, segment_distance(polygon[i], polygon[(i + 1) % polygon.size()], p));
  }
  return best;
}

hf::Polygon rectangle(double half_x, double half_y)
{
  return {{half_x, -half_y}, {half_x, half_y}, {-half_x, half_y}, {-half_x, -half_y}};
}

constexpr double kDelta = 0.02;
}  // namespace

TEST(Hull, ContainsEveryPointConvexCcw)
{
  std::mt19937 random(7);
  std::uniform_real_distribution<double> coordinate(-1.0, 1.0);
  std::vector<hf::Point2> points;
  for (int i = 0; i < 200; ++i) points.push_back({coordinate(random), coordinate(random)});
  const auto hull = hf::convex_hull(points);
  ASSERT_GE(hull.size(), 3u);
  // The hull's own vertices lie on its boundary: allow rounding.
  EXPECT_GE(hf::contains(hull, points).margin_m, -1e-12);
  for (size_t i = 0; i < hull.size(); ++i) {
    EXPECT_GT(cross(hull[i], hull[(i + 1) % hull.size()], hull[(i + 2) % hull.size()]), 1e-12);
  }
}

TEST(Hull, DropsCollinearAndDuplicates)
{
  const std::vector<hf::Point2> points{{0, 0}, {1, 0}, {1, 1}, {0, 1}, {0.5, 0}, {1, 0.5},
                                        {0.5, 1}, {0, 0.5}, {0, 0}, {1, 1}};
  EXPECT_EQ(hf::convex_hull(points).size(), 4u);
}

TEST(Hull, ThrowsOnDegenerate)
{
  EXPECT_THROW(hf::convex_hull({{0, 0}, {1, 1}}), std::invalid_argument);
  EXPECT_THROW(hf::convex_hull({{0, 0}, {1, 1}, {2, 2}, {3, 3}, {4, 4}}), std::invalid_argument);
}

TEST(Offset, EveryEdgeAtDelta)
{
  const hf::Polygon hexagon{{1.0, 0.0}, {0.6, 0.7}, {-0.4, 0.8}, {-1.0, 0.1}, {-0.7, -0.6}, {0.3, -0.8}};
  for (const auto & polygon : {rectangle(0.62, 0.02), hexagon}) {
    const auto offset = hf::offset_outward(polygon, kDelta);
    // Each original edge's line moved out by delta supports the offset polygon.
    for (size_t i = 0; i < polygon.size(); ++i) {
      const auto & a = polygon[i];
      const auto & b = polygon[(i + 1) % polygon.size()];
      double farthest = -INFINITY;
      for (const auto & v : offset) farthest = std::max(farthest, outward(a, b, v));
      EXPECT_NEAR(farthest, kDelta, 1e-9);
    }
    EXPECT_GE(hf::contains(offset, polygon).margin_m, kDelta - 1e-9);
  }
}

TEST(Offset, BevelsSharpCorners)
{
  // A 20 degree apex at the origin.
  const double half = 10.0 * M_PI / 180.0;
  const hf::Polygon triangle{{0.0, 0.0}, {std::cos(half), -std::sin(half)}, {std::cos(half), std::sin(half)}};
  const auto offset = hf::offset_outward(triangle, kDelta);
  for (const auto & v : offset) {
    EXPECT_LE(boundary_distance(triangle, v), 2.0 * kDelta + 1e-9);
  }
  // The bevel keeps every edge at least delta from the polygon.
  EXPECT_GE(hf::contains(offset, triangle).margin_m, kDelta - 1e-9);
}

TEST(Offset, BeatsCentroidPushOnThinHull)
{
  const auto payload = rectangle(0.62, 0.02);
  EXPECT_LT(hf::contains(hf::centroid_push(payload, kDelta), payload).margin_m, 0.1 * kDelta);
  EXPECT_NEAR(hf::contains(hf::offset_outward(payload, kDelta), payload).margin_m, kDelta, 1e-9);
}

TEST(Hausdorff, ShiftedSquare)
{
  const auto square = rectangle(0.5, 0.5);
  hf::Polygon shifted;
  for (const auto & v : square) shifted.push_back({v[0] + 0.03, v[1]});
  EXPECT_NEAR(hf::hausdorff(square, shifted), 0.03, 1e-3);
  EXPECT_NEAR(hf::hausdorff(square, square), 0.0, 1e-12);
}

TEST(Measures, AreaAndCircumscribedRadius)
{
  EXPECT_NEAR(hf::area(rectangle(0.5, 0.25)), 0.5, 1e-12);
  EXPECT_NEAR(hf::circumscribed_radius(rectangle(0.3, 0.4)), 0.5, 1e-12);
}

namespace
{
const hf::Polygon kSquare{{1, -1}, {1, 1}, {-1, 1}, {-1, -1}};
}  // namespace

TEST(PolygonOps, CentroidPushMovesEachVertexByDelta)
{
  const auto pushed = hf::centroid_push(kSquare, 0.1);
  ASSERT_EQ(pushed.size(), kSquare.size());
  for (size_t i = 0; i < kSquare.size(); ++i) {
    EXPECT_NEAR(std::hypot(pushed[i][0], pushed[i][1]) - std::hypot(kSquare[i][0], kSquare[i][1]), 0.1, 1e-12);
  }
}

TEST(PolygonOps, PadSelectsTheMethod)
{
  EXPECT_EQ(hf::pad(kSquare, 0.1, hf::Padding::ExactOffset), hf::offset_outward(kSquare, 0.1));
  EXPECT_EQ(hf::pad(kSquare, 0.1, hf::Padding::CentroidPush), hf::convex_hull(hf::centroid_push(kSquare, 0.1)));
}

TEST(PolygonOps, CentroidPushThrowsOnDegenerate)
{
  EXPECT_THROW(hf::centroid_push({{0.0, 0.0}, {1.0, 0.0}}, 0.1), std::invalid_argument);
}

TEST(PolygonOps, CentroidPushIsAwayFromTheVertexCentroid)
{
  // Vertex centroid (1, 1), off the origin: each vertex moves by delta along (v - c) / |v - c|.
  const double d = 0.1, r2 = std::sqrt(2.0), r5 = std::sqrt(5.0);
  const auto pushed = hf::centroid_push({{0.0, 0.0}, {3.0, 0.0}, {0.0, 3.0}}, d);
  const hf::Polygon expected{{-d / r2, -d / r2}, {3.0 + 2.0 * d / r5, -d / r5}, {-d / r5, 3.0 + 2.0 * d / r5}};
  ASSERT_EQ(pushed.size(), expected.size());
  for (size_t i = 0; i < expected.size(); ++i) {
    EXPECT_NEAR(pushed[i][0], expected[i][0], 1e-12) << i;
    EXPECT_NEAR(pushed[i][1], expected[i][1], 1e-12) << i;
  }
}

TEST(PolygonOps, CentroidPushThrowsWhenAVertexIsTheCentroid)
{
  EXPECT_THROW(hf::centroid_push({{1.0, -1.0}, {1.0, 1.0}, {-1.0, 1.0}, {-1.0, -1.0}, {0.0, 0.0}}, 0.1),
               std::invalid_argument);
}

TEST(PolygonOps, CentroidPushThrowsOnNegativeDelta)
{
  EXPECT_THROW(hf::centroid_push(kSquare, -0.1), std::invalid_argument);
}

TEST(PolygonOps, CentroidPadIsConvex)
{
  // A base rectangle and a cylinder's circumscribed polygon ahead of it: pushing each hull vertex away from the
  // vertex centroid leaves a reflex vertex (about 5e-5 m deep) where the cylinder's short edges meet the long top
  // edge. The padded footprint must stay convex.
  const std::vector<hf::Point2> hull = {
    {-0.44, -0.365}, {0.44, -0.365}, {1.002084, 0.337885}, {1.020488, 0.365429}, {1.026951, 0.397921},
    {1.020488, 0.430412}, {1.002084, 0.457957}, {0.974539, 0.476362}, {0.942047, 0.482825}, {0.150211, 0.484009},
    {0.137449, 0.481471}, {-0.44, 0.365}};
  const auto padded = hf::pad(hf::convex_hull(hull), 0.02, hf::Padding::CentroidPush);
  for (size_t i = 0; i < padded.size(); ++i) {
    const auto & a = padded[i];
    const auto & b = padded[(i + 1) % padded.size()];
    const auto & c = padded[(i + 2) % padded.size()];
    EXPECT_GE((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]), -1e-12) << i;
  }
  EXPECT_GE(hf::contains(padded, hull).margin_m, 0.0);  // still encloses the hull
}
