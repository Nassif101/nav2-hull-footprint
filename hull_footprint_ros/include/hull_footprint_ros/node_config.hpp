#pragma once
// The node's parameters (all declared on the node) and the objects built from them.
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "hull_footprint/footprint_model.hpp"
#include "hull_footprint/polygon_ops.hpp"
#include "hull_footprint/projection.hpp"

namespace hull_footprint_ros
{
// A collision-monitor polygon fed from the footprint: offset_outward(footprint, margin_m) on `topic`.
struct Zone
{
  std::string name;
  std::string topic;
  double margin_m;
};

struct NodeConfig
{
  std::string robot_description;
  std::string base_frame;
  std::string model;  // "collision" or "disc"
  hull_footprint::Padding padding;
  double padding_m, change_threshold_m, rate_hz, stale_after_s, inflation_radius_m, nav2_padding_m;
  std::vector<std::string> arm_joints;
  std::optional<hull_footprint::Payload> payload;
  int cylinder_sides;
  hull_footprint::DiscModelConfig disc;
  std::vector<std::string> costmap_topics;
  std::vector<Zone> zones;
  std::string joint_states_topic, cmd_vel_topic, footprint_topic;
  bool cmd_vel_stamped;
};

// Declares every parameter on `node` and reads them. Throws std::invalid_argument naming the parameter for a value
// that cannot work (an empty robot_description, an unknown model or padding method, lists of different lengths, a
// non-positive rate).
NodeConfig declare_config(rclcpp::Node & node);

// Throws std::invalid_argument naming every arm joint the URDF does not have or has as a fixed joint, and the disc
// links it does not have.
void validate(const NodeConfig & config, const hull_footprint::FootprintProjector & projector);

std::shared_ptr<const hull_footprint::FootprintModel> make_model(
  const NodeConfig & config, std::shared_ptr<const hull_footprint::FootprintProjector> projector);

// Resolves package://<package>/<path> through the ament index.
hull_footprint::MeshResolver package_resolver();
}  // namespace hull_footprint_ros
