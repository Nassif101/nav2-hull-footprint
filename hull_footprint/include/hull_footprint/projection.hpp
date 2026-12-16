#pragma once
// Ground-plane projection of the robot and its payload for a joint state (no ROS graph).
//
// Every URDF collision primitive plus the rigid payload box: boxes contribute their 8 corners and cylinders a
// circumscribed polygon at both ends (64 sides by default).
#include <array>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <urdf_model/model.h>

#include "hull_footprint/polygon.hpp"
#include "hull_footprint/robot_model.hpp"

namespace hull_footprint
{
using JointMap = std::map<std::string, double>;

struct ProjectionOptions
{
  int cylinder_sides = 64;      // circumscribed polygon per cylinder end
  std::set<std::string> links;  // links to project; empty = all
  bool payload = true;          // include the payload box
};

class FootprintProjector
{
public:
  // `base_frame`: the link the footprint is expressed in (Nav2's robot_base_frame); any link of the URDF's tree.
  // Throws std::invalid_argument for a URDF that does not parse, or a base frame or payload link it lacks.
  FootprintProjector(const std::string & urdf_text, std::optional<Payload> payload,
                     std::string base_frame = "base_footprint", MeshResolver resolver = {});

  // base frame -> link; revolute, continuous and prismatic joints not listed are at zero.
  Eigen::Isometry3d link_pose(const std::string & link, const JointMap & joints) const;
  // base frame -> payload centre (axes of the payload link); empty without a payload.
  std::optional<Eigen::Isometry3d> payload_pose(const JointMap & joints) const;
  // Ground projection (x, y in the base frame) of points whose hull contains the robot.
  std::vector<Point2> projected_points(const JointMap & joints) const;
  std::vector<Point2> projected_points(const JointMap & joints, const ProjectionOptions & options) const;

  // Highest z (base frame) of every primitive (box corners, cylinder end-cap polygons at cylinder_sides) and the
  // payload box.
  double top_z(const JointMap & joints, int cylinder_sides = 64) const;

  const std::vector<Primitive> & primitives() const { return primitives_; }
  const std::optional<Payload> & payload() const { return payload_; }
  const urdf::ModelInterface & model() const { return *model_; }
  const std::string & base_frame() const { return base_frame_; }

private:
  // root link -> link
  Eigen::Isometry3d root_pose(const std::string & link, const JointMap & joints) const;

  std::shared_ptr<urdf::ModelInterface> model_;
  std::optional<Payload> payload_;
  std::string base_frame_;
  std::vector<Primitive> primitives_;
};

// URDF roll, pitch, yaw (R = Rz(yaw) Ry(pitch) Rx(roll)). At pitch = +/-90 deg yaw is set to zero and the remaining
// rotation is carried by roll, so the result always rebuilds R.
std::array<double, 3> rpy_of(const Eigen::Matrix3d & rotation);
}  // namespace hull_footprint
