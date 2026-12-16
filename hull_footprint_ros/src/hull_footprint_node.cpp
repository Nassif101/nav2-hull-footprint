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

constexpr double kRepeatsS[] = {0.0, 0.5, 1.5};
constexpr double kTypeCheckPeriodS = 5.0;
constexpr int kWarnPeriodMs = 5000;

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

template <class Message>
typename rclcpp::Publisher<Message>::SharedPtr HullFootprintNode::add_output(const std::string & topic,
                                                                             std::optional<Message> & last)
{
  const auto latched = rclcpp::QoS(1).reliable().transient_local();
  outputs_.emplace_back();
  Output & output = outputs_.back();
  typename rclcpp::Publisher<Message>::SharedPtr publisher;
  try {
    rclcpp::PublisherOptions options;
    options.event_callbacks.matched_callback = [this, &output](rclcpp::MatchedInfo & info) {
      if (info.current_count_change > 0) schedule_republish(output, steady_seconds());
    };
    publisher = create_publisher<Message>(topic, latched, options);
    output.matched_events = true;
  } catch (const rclcpp::UnsupportedEventTypeException &) {
    publisher = create_publisher<Message>(topic, latched);  // the middleware has no match events: poll the count
  }
  output.republish = [publisher, &last] {
    if (!last) return false;
    publisher->publish(*last);
    return true;
  };
  output.subscribers = [publisher] { return publisher->get_subscription_count(); };
  return publisher;
}

HullFootprintNode::HullFootprintNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("hull_footprint_node", options), config_(declare_config(*this)), start_s_(steady_seconds())
{
  std::shared_ptr<const hf::FootprintProjector> projector;
  try {
    projector = std::make_shared<const hf::FootprintProjector>(config_.robot_description, config_.payload,
                                                               config_.base_frame, package_resolver());
  } catch (const std::invalid_argument & error) {
    throw std::invalid_argument(std::string("Parameter robot_description, base_frame or payload.link: ") +
                                error.what());
  }
  validate(config_, *projector);
  std::shared_ptr<const hf::FootprintModel> model;
  try {
    model = make_model(config_, projector);
  } catch (const std::invalid_argument & error) {
    throw std::invalid_argument("Parameter " + std::string(config_.model == "disc" ? "disc.*" : "collision.*") +
                                " (model " + config_.model + "): " + error.what());
  }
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

  for (const auto & topic : config_.costmap_topics) {
    costmap_pubs_.push_back(add_output<geometry_msgs::msg::Polygon>(topic, last_footprint_));
  }
  last_zones_.resize(config_.zones.size());
  for (size_t i = 0; i < config_.zones.size(); ++i) {
    zone_pubs_.push_back(add_output<geometry_msgs::msg::PolygonStamped>(config_.zones[i].topic, last_zones_[i]));
  }
  footprint_pub_ = add_output<geometry_msgs::msg::PolygonStamped>(config_.footprint_topic, last_state_);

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

  timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / config_.rate_hz), [this] { on_timer(); });
  RCLCPP_INFO(get_logger(), "Footprint (%s model, %s padding %.3f m) at %.0f Hz in %s", model_name(*model),
              config_.padding == hf::Padding::CentroidPush ? "centroid" : "exact", config_.padding_m,
              config_.rate_hz, config_.base_frame.c_str());
}

void HullFootprintNode::on_timer()
{
  const double now = steady_seconds();
  // Republishing comes first: a failing update must not starve a new subscriber of the last footprint.
  serve_republishes(now);
  warn_on_cmd_vel_type(now);
  // A footprint that cannot be computed keeps the last one; the node must not die.
  try {
    const auto health = footprint_->health(now);
    if (health == hf::DynamicFootprint::Health::NoData) {
      if (now - start_s_ > config_.stale_after_s) {
        RCLCPP_WARN_THROTTLE(get_logger(), steady_clock_, kWarnPeriodMs, "No joint states on %s yet",
                             config_.joint_states_topic.c_str());
      }
      return;
    }
    if (health == hf::DynamicFootprint::Health::MissingJoint) {
      std::string missing;
      for (const auto & joint : config_.arm_joints) {
        if (!footprint_->positions().count(joint)) missing += (missing.empty() ? "" : ", ") + joint;
      }
      RCLCPP_WARN_THROTTLE(get_logger(), steady_clock_, kWarnPeriodMs,
                           "No position yet for %s on %s; keeping the last footprint", missing.c_str(),
                           config_.joint_states_topic.c_str());
      return;
    }
    if (health == hf::DynamicFootprint::Health::Stale) {
      RCLCPP_WARN_THROTTLE(get_logger(), steady_clock_, kWarnPeriodMs,
                           "Joint states older than %.2f s; keeping the last footprint", config_.stale_after_s);
      return;
    }
    const auto update = footprint_->tick(now);
    if (footprint_->last_stats().beyond_inflation) {
      RCLCPP_WARN_THROTTLE(get_logger(), steady_clock_, kWarnPeriodMs,
                           "The footprint reaches beyond the %.2f m inflation radius; footprint collision checks "
                           "may misjudge it", config_.inflation_radius_m);
    }
    if (update) publish(*update);
  } catch (const std::exception & error) {
    RCLCPP_ERROR_THROTTLE(get_logger(), steady_clock_, kWarnPeriodMs,
                          "Footprint update failed (keeping the last one): %s", error.what());
  }
}

void HullFootprintNode::publish(const hf::FootprintUpdate & update)
{
  const auto stamp = now();
  last_footprint_ = polygon_msg(update.footprint);
  for (const auto & pub : costmap_pubs_) pub->publish(*last_footprint_);
  for (size_t i = 0; i < zone_pubs_.size(); ++i) {
    geometry_msgs::msg::PolygonStamped zone;
    zone.header.frame_id = config_.base_frame;
    zone.header.stamp = stamp;
    zone.polygon = polygon_msg(update.zones[i]);
    zone_pubs_[i]->publish(zone);
    last_zones_[i] = zone;
  }
  geometry_msgs::msg::PolygonStamped state;
  state.header.frame_id = config_.base_frame;
  state.header.stamp = stamp;
  state.polygon = *last_footprint_;
  footprint_pub_->publish(state);
  last_state_ = state;
  // Pending repeats stay: a subscriber whose side of the match is still settling may miss this publish too.
}

void HullFootprintNode::schedule_republish(Output & output, double now)
{
  for (const double delay : kRepeatsS) output.due.push_back(now + delay);
}

void HullFootprintNode::serve_republishes(double now)
{
  for (auto & output : outputs_) {
    if (!output.matched_events) {
      const size_t count = output.subscribers();
      if (count > output.last_count) schedule_republish(output, now);
      output.last_count = count;
    }
    bool due = false;
    for (auto it = output.due.begin(); it != output.due.end();) {
      if (*it <= now) {
        due = true;
        it = output.due.erase(it);
      } else {
        ++it;
      }
    }
    if (due && !output.republish()) output.due.clear();  // nothing published yet: the first publish reaches it
  }
}

void HullFootprintNode::warn_on_cmd_vel_type(double now)
{
  if (now - last_type_check_s_ < kTypeCheckPeriodS) return;
  last_type_check_s_ = now;
  const std::string expected =
    config_.cmd_vel_stamped ? "geometry_msgs/msg/TwistStamped" : "geometry_msgs/msg/Twist";
  for (const auto & info : get_publishers_info_by_topic(config_.cmd_vel_topic)) {
    if (info.topic_type() != expected) {
      RCLCPP_WARN(get_logger(), "%s is published as %s, but cmd_vel_stamped expects %s: base motion is not seen",
                  config_.cmd_vel_topic.c_str(), info.topic_type().c_str(), expected.c_str());
      return;
    }
  }
}
}  // namespace hull_footprint_ros
