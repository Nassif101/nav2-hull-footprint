#pragma once
// Configuration-dependent footprint models (Sagar, Long, Garcia Santiago, CoDIT 2026): the ground projection of
// the robot and its payload for a joint state, hulled and padded.
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "hull_footprint/projection.hpp"
#include "hull_footprint/polygon_ops.hpp"

namespace hull_footprint
{
class FootprintModel
{
public:
  virtual ~FootprintModel() = default;
  // Ground points (base_footprint) whose convex hull is the unpadded footprint.
  virtual std::vector<Point2> points(const JointMap & joints) const = 0;
  // pad(convex_hull(points(joints)), delta, padding).
  Polygon footprint(const JointMap & joints, double delta, Padding padding = Padding::ExactOffset) const;
};

// The paper's mesh variant, on the URDF's collision primitives: every primitive plus the payload box.
class CollisionHullModel : public FootprintModel
{
public:
  explicit CollisionHullModel(std::shared_ptr<const FootprintProjector> projector, int cylinder_sides = 16);
  std::vector<Point2> points(const JointMap & joints) const override;

private:
  std::shared_ptr<const FootprintProjector> projector_;
  int cylinder_sides_;
};

struct DiscLink
{
  std::string link;
  std::optional<double> radius_m;  // empty: computed from the URDF
};

struct DiscModelConfig
{
  std::vector<DiscLink> links;       // kinematic chain order, shoulder to tool
  int disc_samples = 16;             // N_d: sides of each circumscribed disc polygon
  int segment_samples = 3;           // N_s >= 1: segment discs at j = 0..N_s between origins
  std::set<std::string> base_links;  // links of the base point set B (projected at zero joints)
};

// The paper's disc method: base points B, a disc of radius r_i at each projected link
// origin, discs of radius r_i at N_s + 1 samples along each segment to the next origin, and
// the eight projected corners of the payload box when there is one. A computed r_i is the
// largest 3D distance from link i's collision points to the segment from its origin to the
// next link's origin (the last link: to its own origin), rounded up to 0.005 m; that capsule
// is rigid in link i, so its projection encloses the link's in every pose.
// The links must form a chain: each link below the previous one, through fixed joints and one last revolute or
// continuous joint, so its origin is fixed in the previous link. The constructor throws std::invalid_argument
// otherwise, and for an unknown link, a negative or non-finite radius, or segment_samples below 1. Collision
// geometry on a link in neither set is not covered by the discs: uncovered_links() names those links.
class DiscHullModel : public FootprintModel
{
public:
  DiscHullModel(std::shared_ptr<const FootprintProjector> projector, DiscModelConfig config);
  std::vector<Point2> points(const JointMap & joints) const override;
  const std::vector<double> & radii() const { return radii_; }
  const std::vector<std::string> & uncovered_links() const { return uncovered_; }

private:
  std::shared_ptr<const FootprintProjector> projector_;
  DiscModelConfig config_;
  std::vector<double> radii_;
  std::vector<Point2> base_points_;
  std::vector<std::string> uncovered_;
};
}  // namespace hull_footprint
