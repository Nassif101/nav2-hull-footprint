#include "hull_footprint_ros/hull_footprint_node.hpp"

#include <chrono>
#include <cmath>
#include <limits>
#include <string>

#include "hull_footprint/footprint_model.hpp"
#include "hull_footprint/polygon_ops.hpp"

namespace hull_footprint_ros
{
namespace
{
namespace hf = hull_footprint;

// Receive times on a steady clock, so a simulation reset (sim time going backwards) cannot make fresh data stale.
double steady_seconds()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

geometry_msgs::msg::Polygon polygon_msg(const hf::Polygon & polygon)
{
  geometry_msgs::msg::Polygon message;
  for (const auto & [x, y] : polygon) {
    geometry_msgs::msg::Point32 point;
    point.x = static_cast<float>(x);
    point.y = static_cast<float>(y);
    message.points.push_back(point);
  }
  return message;
}

const char * model_name(const hf::FootprintModel & model)
{
  return dynamic_cast<const hf::DiscHullModel *>(&model) ? "disc" : "collision";
}
}  // namespace

HullFootprintNode::HullFootprintNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("hull_footprint_node", options), config_(declare_config(*this))
{
  const auto projector = std::make_shared<const hf::FootprintProjector>(
    config_.robot_description, config_.payload, config_.base_frame, package_resolver());
  validate(config_, *projector);
  const auto model = make_model(config_, projector);
  if (const auto * disc = dynamic_cast<const hf::DiscHullModel *>(model.get()); disc && !disc->uncovered_links().empty()) {
    std::string links;
    for (const auto & link : disc->uncovered_links()) links += (links.empty() ? "" : ", ") + link;
    RCLCPP_WARN(get_logger(),
                "Collision geometry of %s is in neither disc.links nor disc.base_links: the disc footprint does not "
                "cover it", links.c_str());
  }
  std::vector<double> margins;
  for (const auto & zone : config_.zones) margins.push_back(zone.margin_m);
  const double inflation = config_.inflation_radius_m > 0.0 ? config_.inflation_radius_m
                                                            : std::numeric_limits<double>::infinity();
  footprint_ = std::make_unique<hf::DynamicFootprint>(model, config_.arm_joints, margins, config_.padding_m,
                                                       config_.change_threshold_m, config_.stale_after_s, inflation,
                                                       config_.nav2_padding_m, config_.padding);

  const auto latched = rclcpp::QoS(1).reliable().transient_local();
  for (const auto & topic : config_.costmap_topics) {
    costmap_pubs_.push_back(create_publisher<geometry_msgs::msg::Polygon>(topic, latched));
  }
  for (const auto & zone : config_.zones) {
    zone_pubs_.push_back(create_publisher<geometry_msgs::msg::PolygonStamped>(zone.topic, latched));
  }
  footprint_pub_ = create_publisher<geometry_msgs::msg::PolygonStamped>(config_.footprint_topic, latched);
  costmap_subscribers_.assign(costmap_pubs_.size(), 0);
  zone_subscribers_.assign(zone_pubs_.size(), 0);

  // Best effort matches reliable and best-effort publishers alike.
  const auto stream = rclcpp::QoS(20).best_effort();
  joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
    config_.joint_states_topic, stream, [this](const sensor_msgs::msg::JointState & m) {
      footprint_->joints(steady_seconds(), m.name, m.position);
    });
  // "Base moving" is the commanded velocity, not odometry: arm motion alone can rock the base past the thresholds.
  if (config_.cmd_vel_stamped) {
    cmd_vel_stamped_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      config_.cmd_vel_topic, stream, [this](const geometry_msgs::msg::TwistStamped & m) {
        footprint_->base_motion(steady_seconds(), std::hypot(m.twist.linear.x, m.twist.linear.y), m.twist.angular.z);
      });
  } else {
    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      config_.cmd_vel_topic, stream, [this](const geometry_msgs::msg::Twist & m) {
        footprint_->base_motion(steady_seconds(), std::hypot(m.linear.x, m.linear.y), m.angular.z);
      });
  }

  timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / config_.rate_hz), [this] {
    // A footprint that cannot be computed keeps the last one; the node must not die.
    try {
      on_timer();
    } catch (const std::exception & error) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "Footprint update failed (keeping the last one): %s",
                            error.what());
    }
  });
  RCLCPP_INFO(get_logger(), "Footprint (%s model, %s padding %.3f m) at %.0f Hz in %s", model_name(*model),
              config_.padding == hf::Padding::CentroidPush ? "centroid" : "exact", config_.padding_m,
              config_.rate_hz, config_.base_frame.c_str());
}

void HullFootprintNode::on_timer()
{
  const double now = steady_seconds();
  const auto health = footprint_->health(now);
  if (health == hf::DynamicFootprint::Health::MissingJoint) {
    std::string missing;
    for (const auto & joint : config_.arm_joints) {
      if (!footprint_->positions().count(joint)) missing += (missing.empty() ? "" : ", ") + joint;
    }
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "No position yet for %s on %s; keeping the last footprint",
                         missing.c_str(), config_.joint_states_topic.c_str());
  } else if (health == hf::DynamicFootprint::Health::Stale) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                         "Joint states older than %.2f s; keeping the last footprint", config_.stale_after_s);
  }
  if (health == hf::DynamicFootprint::Health::Fresh) {
    const auto update = footprint_->tick(now);
    if (footprint_->last_stats().beyond_inflation) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "The footprint reaches beyond the %.2f m inflation radius; footprint collision checks "
                           "may misjudge it", config_.inflation_radius_m);
    }
    if (update) publish(*update);
  }
  republish_to_new_subscribers();
}

void HullFootprintNode::publish(const hf::FootprintUpdate & update)
{
  const auto stamp = now();
  last_footprint_ = polygon_msg(update.footprint);
  for (const auto & pub : costmap_pubs_) pub->publish(*last_footprint_);
  last_zones_.clear();
  for (size_t i = 0; i < zone_pubs_.size(); ++i) {
    geometry_msgs::msg::PolygonStamped zone;
    zone.header.frame_id = config_.base_frame;
    zone.header.stamp = stamp;
    zone.polygon = polygon_msg(update.zones[i]);
    zone_pubs_[i]->publish(zone);
    last_zones_.push_back(zone);
  }
  geometry_msgs::msg::PolygonStamped state;
  state.header.frame_id = config_.base_frame;
  state.header.stamp = stamp;
  state.polygon = *last_footprint_;
  footprint_pub_->publish(state);
  last_state_ = state;
}

void HullFootprintNode::republish_to_new_subscribers()
{
  for (size_t i = 0; i < costmap_pubs_.size(); ++i) {
    const size_t count = costmap_pubs_[i]->get_subscription_count();
    if (count > costmap_subscribers_[i] && last_footprint_) costmap_pubs_[i]->publish(*last_footprint_);
    costmap_subscribers_[i] = count;
  }
  for (size_t i = 0; i < zone_pubs_.size(); ++i) {
    const size_t count = zone_pubs_[i]->get_subscription_count();
    if (count > zone_subscribers_[i] && i < last_zones_.size()) zone_pubs_[i]->publish(last_zones_[i]);
    zone_subscribers_[i] = count;
  }
  const size_t count = footprint_pub_->get_subscription_count();
  if (count > footprint_subscribers_ && last_state_) footprint_pub_->publish(*last_state_);
  footprint_subscribers_ = count;
}
}  // namespace hull_footprint_ros
