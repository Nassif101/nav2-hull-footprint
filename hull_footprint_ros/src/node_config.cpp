#include "hull_footprint_ros/node_config.hpp"

#include <stdexcept>

#include <ament_index_cpp/get_package_share_directory.hpp>

namespace hull_footprint_ros
{
namespace
{
std::invalid_argument bad(const std::string & parameter, const std::string & why)
{
  return std::invalid_argument("Parameter " + parameter + ": " + why);
}

Eigen::Vector3d vector3(const std::string & name, const std::vector<double> & values)
{
  if (values.size() != 3) throw bad(name, "needs three values");
  return {values[0], values[1], values[2]};
}
}  // namespace

NodeConfig declare_config(rclcpp::Node & node)
{
  NodeConfig c;
  c.robot_description = node.declare_parameter<std::string>("robot_description", "");
  if (c.robot_description.empty()) throw bad("robot_description", "the robot's URDF is required");
  c.base_frame = node.declare_parameter<std::string>("base_frame", "base_footprint");
  c.model = node.declare_parameter<std::string>("model", "collision");
  if (c.model != "collision" && c.model != "disc") throw bad("model", "must be collision or disc, not " + c.model);
  const auto padding = node.declare_parameter<std::string>("padding_method", "exact");
  if (padding != "exact" && padding != "centroid") throw bad("padding_method", "must be exact or centroid");
  c.padding = padding == "centroid" ? hull_footprint::Padding::CentroidPush : hull_footprint::Padding::ExactOffset;
  c.padding_m = node.declare_parameter<double>("padding_m", 0.02);
  if (c.padding_m < 0.0) throw bad("padding_m", "must be non-negative");
  c.change_threshold_m = node.declare_parameter<double>("change_threshold_m", 0.01);
  if (c.change_threshold_m < 0.0) throw bad("change_threshold_m", "must be non-negative");
  c.rate_hz = node.declare_parameter<double>("rate_hz", 20.0);
  if (!(c.rate_hz > 0.0)) throw bad("rate_hz", "must be positive");
  c.stale_after_s = node.declare_parameter<double>("stale_after_s", 0.5);
  if (!(c.stale_after_s > 0.0)) throw bad("stale_after_s", "must be positive");
  c.arm_joints = node.declare_parameter<std::vector<std::string>>("arm_joints", std::vector<std::string>{});
  if (c.arm_joints.empty()) throw bad("arm_joints", "the joints the footprint depends on are required");

  const auto payload_link = node.declare_parameter<std::string>("payload.link", "");
  const auto payload_size = node.declare_parameter<std::vector<double>>("payload.size", {0.0, 0.0, 0.0});
  const auto payload_center = node.declare_parameter<std::vector<double>>("payload.center", {0.0, 0.0, 0.0});
  if (!payload_link.empty()) {
    c.payload = hull_footprint::Payload{payload_link, vector3("payload.size", payload_size),
                                        vector3("payload.center", payload_center)};
    if ((c.payload->size.array() <= 0.0).any()) throw bad("payload.size", "must be positive in x, y and z when payload.link is set");
  }

  c.cylinder_sides = static_cast<int>(node.declare_parameter<int64_t>("collision.cylinder_sides", 16));
  const auto disc_links = node.declare_parameter<std::vector<std::string>>("disc.links", std::vector<std::string>{});
  const auto disc_radii = node.declare_parameter<std::vector<double>>("disc.radii_m", std::vector<double>{});
  if (!disc_radii.empty() && disc_radii.size() != disc_links.size()) {
    throw bad("disc.radii_m", "needs one value per disc.links entry (or none)");
  }
  for (size_t i = 0; i < disc_links.size(); ++i) {
    std::optional<double> radius;
    if (!disc_radii.empty() && disc_radii[i] > 0.0) radius = disc_radii[i];
    c.disc.links.push_back({disc_links[i], radius});
  }
  c.disc.disc_samples = static_cast<int>(node.declare_parameter<int64_t>("disc.disc_samples", 16));
  c.disc.segment_samples = static_cast<int>(node.declare_parameter<int64_t>("disc.segment_samples", 3));
  for (const auto & link : node.declare_parameter<std::vector<std::string>>("disc.base_links", std::vector<std::string>{})) {
    c.disc.base_links.insert(link);
  }

  c.costmap_topics = node.declare_parameter<std::vector<std::string>>(
    "costmap_topics", std::vector<std::string>{"/local_costmap/footprint", "/global_costmap/footprint"});
  const auto names = node.declare_parameter<std::vector<std::string>>("zones.names", std::vector<std::string>{});
  const auto topics = node.declare_parameter<std::vector<std::string>>("zones.topics", std::vector<std::string>{});
  const auto margins = node.declare_parameter<std::vector<double>>("zones.margins_m", std::vector<double>{});
  if (names.size() != topics.size() || names.size() != margins.size()) {
    throw bad("zones.names, zones.topics, zones.margins_m", "need one entry per zone each");
  }
  for (size_t i = 0; i < names.size(); ++i) {
    if (margins[i] < 0.0) throw bad("zones.margins_m", "must be non-negative");
    c.zones.push_back({names[i], topics[i], margins[i]});
  }
  c.inflation_radius_m = node.declare_parameter<double>("inflation_radius_m", 0.0);
  c.nav2_padding_m = node.declare_parameter<double>("nav2_padding_m", 0.0);
  c.joint_states_topic = node.declare_parameter<std::string>("joint_states_topic", "/joint_states");
  c.cmd_vel_topic = node.declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
  c.cmd_vel_stamped = node.declare_parameter<bool>("cmd_vel_stamped", false);
  c.footprint_topic = node.declare_parameter<std::string>("footprint_topic", "~/footprint");
  return c;
}

void validate(const NodeConfig & config, const hull_footprint::FootprintProjector & projector)
{
  const auto & model = projector.model();
  std::string unknown, fixed;
  for (const auto & joint : config.arm_joints) {
    const auto found = model.getJoint(joint);
    if (!found) {
      unknown += (unknown.empty() ? "" : ", ") + joint;
    } else if (found->type == urdf::Joint::FIXED) {
      fixed += (fixed.empty() ? "" : ", ") + joint;
    }
  }
  if (!unknown.empty()) throw bad("arm_joints", "the URDF has no joint " + unknown);
  if (!fixed.empty()) throw bad("arm_joints", "fixed joints never appear on joint states: " + fixed);
  if (config.model != "disc") return;
  for (const auto & link : config.disc.links) {
    if (!model.getLink(link.link)) throw bad("disc.links", "the URDF has no link " + link.link);
  }
  for (const auto & link : config.disc.base_links) {
    if (!model.getLink(link)) throw bad("disc.base_links", "the URDF has no link " + link);
  }
}

std::shared_ptr<const hull_footprint::FootprintModel> make_model(
  const NodeConfig & config, std::shared_ptr<const hull_footprint::FootprintProjector> projector)
{
  if (config.model == "disc") return std::make_shared<const hull_footprint::DiscHullModel>(projector, config.disc);
  return std::make_shared<const hull_footprint::CollisionHullModel>(projector, config.cylinder_sides);
}

hull_footprint::MeshResolver package_resolver()
{
  return [](const std::string & uri) {
    const std::string scheme = "package://";
    if (uri.rfind(scheme, 0) != 0) throw std::invalid_argument("unsupported mesh URI " + uri);
    const auto rest = uri.substr(scheme.size());
    const auto slash = rest.find('/');
    if (slash == std::string::npos) throw std::invalid_argument("malformed mesh URI " + uri);
    return ament_index_cpp::get_package_share_directory(rest.substr(0, slash)) + rest.substr(slash);
  };
}
}  // namespace hull_footprint_ros
