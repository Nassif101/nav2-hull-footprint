#include "hull_footprint/projection.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

#include <urdf_parser/urdf_parser.h>

namespace hull_footprint
{
namespace
{
Eigen::Isometry3d to_isometry(const urdf::Pose & pose)
{
  Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
  result.translation() = Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z);
  result.linear() = Eigen::Quaterniond(pose.rotation.w, pose.rotation.x, pose.rotation.y,
                                       pose.rotation.z).toRotationMatrix();
  return result;
}

std::shared_ptr<urdf::ModelInterface> parse(const std::string & urdf_text)
{
  auto model = urdf::parseURDF(urdf_text);
  if (!model) throw std::invalid_argument("Could not parse the URDF");
  return model;
}
}  // namespace

FootprintProjector::FootprintProjector(const std::string & urdf_text, std::optional<Payload> payload,
                                       std::string base_frame, MeshResolver resolver)
: model_(parse(urdf_text)), payload_(std::move(payload)), base_frame_(std::move(base_frame))
{
  if (!model_->getLink(base_frame_)) {
    throw std::invalid_argument("Unknown base frame " + base_frame_ + ": not a link of the URDF");
  }
  if (payload_ && !model_->getLink(payload_->link)) {
    throw std::invalid_argument("Unknown payload link " + payload_->link + ": not a link of the URDF");
  }
  primitives_ = load_primitives(*model_, payload_, resolver);
}

Eigen::Isometry3d FootprintProjector::root_pose(const std::string & link, const JointMap & joints) const
{
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  auto current = model_->getLink(link);
  if (!current) throw std::invalid_argument("Unknown link " + link);
  while (const auto & joint = current->parent_joint) {
    Eigen::Isometry3d step = to_isometry(joint->parent_to_joint_origin_transform);
    const auto found = joints.find(joint->name);
    const double value = found == joints.end() ? 0.0 : found->second;
    const Eigen::Vector3d axis = Eigen::Vector3d(joint->axis.x, joint->axis.y, joint->axis.z).normalized();
    if (joint->type == urdf::Joint::REVOLUTE || joint->type == urdf::Joint::CONTINUOUS) {
      step.rotate(Eigen::AngleAxisd(value, axis));
    } else if (joint->type == urdf::Joint::PRISMATIC) {
      step.translate(value * axis);
    }
    pose = step * pose;
    current = model_->getLink(joint->parent_link_name);
  }
  return pose;
}

Eigen::Isometry3d FootprintProjector::link_pose(const std::string & link, const JointMap & joints) const
{
  if (model_->getRoot()->name == base_frame_) return root_pose(link, joints);
  return root_pose(base_frame_, joints).inverse() * root_pose(link, joints);
}

std::optional<Eigen::Isometry3d> FootprintProjector::payload_pose(const JointMap & joints) const
{
  if (!payload_) return std::nullopt;
  return link_pose(payload_->link, joints) * Eigen::Translation3d(payload_->center);
}

std::vector<Point2> FootprintProjector::projected_points(const JointMap & joints) const
{
  return projected_points(joints, ProjectionOptions{});
}

std::vector<Point2> FootprintProjector::projected_points(const JointMap & joints,
                                                         const ProjectionOptions & options) const
{
  if (options.cylinder_sides < 3) throw std::invalid_argument("cylinder_sides must be at least 3");
  std::map<std::string, Eigen::Isometry3d> links;
  std::vector<Point2> points;
  for (const auto & primitive : primitives_) {
    if (primitive.is_payload ? !options.payload : !options.links.empty() && !options.links.count(primitive.link)) {
      continue;
    }
    auto found = links.find(primitive.link);
    if (found == links.end()) found = links.emplace(primitive.link, link_pose(primitive.link, joints)).first;
    const Eigen::Isometry3d frame = found->second * primitive.pose;
    for (const auto & local : primitive_points(primitive, options.cylinder_sides)) {
      const Eigen::Vector3d point = frame * local;
      points.push_back({point.x(), point.y()});
    }
  }
  return points;
}

double FootprintProjector::top_z(const JointMap & joints, int cylinder_sides) const
{
  if (cylinder_sides < 3) throw std::invalid_argument("cylinder_sides must be at least 3");
  std::map<std::string, Eigen::Isometry3d> links;
  double top = -std::numeric_limits<double>::infinity();
  for (const auto & primitive : primitives_) {
    auto found = links.find(primitive.link);
    if (found == links.end()) found = links.emplace(primitive.link, link_pose(primitive.link, joints)).first;
    const Eigen::Isometry3d frame = found->second * primitive.pose;
    for (const auto & local : primitive_points(primitive, cylinder_sides)) top = std::max(top, (frame * local).z());
  }
  return top;
}

std::array<double, 3> rpy_of(const Eigen::Matrix3d & r)
{
  constexpr double kLock = 1.0 - 1e-9;
  if (r(2, 0) <= -kLock) return {std::atan2(r(0, 1), r(0, 2)), M_PI / 2.0, 0.0};
  if (r(2, 0) >= kLock) return {std::atan2(-r(0, 1), -r(0, 2)), -M_PI / 2.0, 0.0};
  return {std::atan2(r(2, 1), r(2, 2)), std::asin(-r(2, 0)), std::atan2(r(1, 0), r(0, 0))};
}
}  // namespace hull_footprint
