#pragma once
// hull_footprint_node: publishes the robot's configuration-dependent footprint to Nav2's costmaps (footprint
// topics), the collision monitor's polygon zones and its own footprint topic, from the joint states and the
// commanded base velocity. Parameters: hull_footprint_ros::declare_config.
#include <deque>
#include <functional>
#include <memory>
#include <stdexcept>
#include <optional>
#include <string>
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
  // A publisher and the way to republish its latest message.
  struct Output
  {
    std::function<bool()> republish;            // publishes the latest message; false if there is none yet
    std::function<size_t()> subscribers;        // the current subscriber count
    bool matched_events = false;                // the middleware reports matches (else the count is polled)
    size_t last_count = 0;
    std::vector<double> due;                    // steady times of pending republishes
  };

  template <class Message>
  typename rclcpp::Publisher<Message>::SharedPtr add_output(const std::string & topic, std::optional<Message> & last);
  void on_timer();
  void publish(const hull_footprint::FootprintUpdate & update);
  // Nav2's costmaps subscribe without transient-local durability, so a costmap that starts (or restarts) after the
  // last publish never receives it: an output that gains a subscriber republishes its latest message at once and
  // again 0.5 s and 1.5 s later (the subscriber's side of the match may come after the publisher's).
  void schedule_republish(Output & output, double now);
  void serve_republishes(double now);
  void warn_on_cmd_vel_type(double now);

  NodeConfig config_;
  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};
  double start_s_ = 0.0;
  double last_type_check_s_ = -1e9;
  std::unique_ptr<hull_footprint::DynamicFootprint> footprint_;
  std::vector<rclcpp::Publisher<geometry_msgs::msg::Polygon>::SharedPtr> costmap_pubs_;
  std::vector<rclcpp::Publisher<geometry_msgs::msg::PolygonStamped>::SharedPtr> zone_pubs_;
  rclcpp::Publisher<geometry_msgs::msg::PolygonStamped>::SharedPtr footprint_pub_;
  std::optional<geometry_msgs::msg::Polygon> last_footprint_;
  std::vector<std::optional<geometry_msgs::msg::PolygonStamped>> last_zones_;
  std::optional<geometry_msgs::msg::PolygonStamped> last_state_;
  std::deque<Output> outputs_;  // stable addresses: the match callbacks hold pointers
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_stamped_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace hull_footprint_ros
