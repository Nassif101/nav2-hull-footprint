#pragma once
// hull_footprint_node: publishes the robot's configuration-dependent footprint to Nav2's costmaps (footprint
// topics), the collision monitor's polygon zones and its own footprint topic, from the joint states and the
// commanded base velocity. Parameters: hull_footprint_ros::declare_config.
#include <memory>
#include <optional>
#include <vector>

#include <geometry_msgs/msg/polygon.hpp>
#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "hull_footprint/dynamic_footprint.hpp"
#include "hull_footprint_ros/node_config.hpp"

namespace hull_footprint_ros
{
class HullFootprintNode : public rclcpp::Node
{
public:
  explicit HullFootprintNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void on_timer();
  void publish(const hull_footprint::FootprintUpdate & update);
  // Nav2's costmaps subscribe without transient-local durability, so a costmap that starts (or restarts) after the
  // last publish never receives it: a topic whose subscriber count grows gets its latest message again.
  void republish_to_new_subscribers();

  NodeConfig config_;
  std::unique_ptr<hull_footprint::DynamicFootprint> footprint_;
  std::vector<rclcpp::Publisher<geometry_msgs::msg::Polygon>::SharedPtr> costmap_pubs_;
  std::vector<rclcpp::Publisher<geometry_msgs::msg::PolygonStamped>::SharedPtr> zone_pubs_;
  rclcpp::Publisher<geometry_msgs::msg::PolygonStamped>::SharedPtr footprint_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_stamped_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::optional<geometry_msgs::msg::Polygon> last_footprint_;
  std::vector<geometry_msgs::msg::PolygonStamped> last_zones_;
  std::optional<geometry_msgs::msg::PolygonStamped> last_state_;
  std::vector<size_t> costmap_subscribers_, zone_subscribers_;
  size_t footprint_subscribers_ = 0;
};
}  // namespace hull_footprint_ros
