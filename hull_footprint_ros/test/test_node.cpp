#include <gtest/gtest.h>

#include <chrono>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/polygon.hpp>
#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "environment.hpp"
#include "hull_footprint/polygon_ops.hpp"
#include "hull_footprint_ros/hull_footprint_node.hpp"

namespace hf = hull_footprint;
namespace hfr = hull_footprint_ros;
using geometry_msgs::msg::Polygon;
using geometry_msgs::msg::PolygonStamped;
using namespace std::chrono_literals;

namespace
{
const auto * const kEnvironment = ::testing::AddGlobalTestEnvironment(new hfr::test::RclcppEnvironment);

const std::vector<double> kHome = hfr::test::example_pose("home");

hf::Polygon to_polygon(const Polygon & message)
{
  hf::Polygon polygon;
  for (const auto & p : message.points) polygon.push_back({p.x, p.y});
  return polygon;
}

// The node under test (with config/example.yaml) and a probe that publishes joint states and listens.
class NodeTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "--params-file", std::string(HULL_FOOTPRINT_ROS_CONFIG_DIR) + "/example.yaml"});
    options.parameter_overrides({rclcpp::Parameter("robot_description", hfr::test::example_urdf())});
    node_ = std::make_shared<hfr::HullFootprintNode>(options);
    probe_ = std::make_shared<rclcpp::Node>("probe");
    joints_ = probe_->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
    const auto latched = rclcpp::QoS(1).reliable().transient_local();
    local_ = probe_->create_subscription<Polygon>("/local_costmap/footprint", latched,
                                                  [this](const Polygon & m) {
                                                    local_msg_ = m;
                                                    local_all_.push_back(m);
                                                  });
    global_ = probe_->create_subscription<Polygon>("/global_costmap/footprint", latched,
                                                   [this](const Polygon & m) { global_msg_ = m; });
    stop_ = probe_->create_subscription<PolygonStamped>("/collision_monitor/stop_zone_in", latched,
                                                        [this](const PolygonStamped & m) { stop_msg_ = m; });
    slowdown_ = probe_->create_subscription<PolygonStamped>("/collision_monitor/slowdown_zone_in", latched,
                                                            [this](const PolygonStamped & m) { slowdown_msg_ = m; });
    state_ = probe_->create_subscription<PolygonStamped>("/hull_footprint_node/footprint", latched,
                                                         [this](const PolygonStamped & m) { state_msg_ = m; });
    cmd_vel_ = probe_->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    executor_.add_node(node_);
    executor_.add_node(probe_);
  }

  // Publishes `pose` (and `speed` on /cmd_vel when set) every 50 ms and spins until `done` or `timeout`.
  bool spin_until(const std::vector<double> & pose, const std::function<bool()> & done,
                  std::optional<double> speed = std::nullopt, std::chrono::milliseconds timeout = 3000ms)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      sensor_msgs::msg::JointState state;
      state.header.stamp = probe_->now();
      state.name = hfr::test::kArmJoints;
      state.position = pose;
      joints_->publish(state);
      if (speed) {
        geometry_msgs::msg::Twist twist;
        twist.linear.x = *speed;
        cmd_vel_->publish(twist);
      }
      executor_.spin_some(50ms);
      if (done()) return true;
      std::this_thread::sleep_for(10ms);
    }
    return false;
  }

  rclcpp::executors::SingleThreadedExecutor executor_;
  std::shared_ptr<hfr::HullFootprintNode> node_;
  rclcpp::Node::SharedPtr probe_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joints_;
  rclcpp::Subscription<Polygon>::SharedPtr local_, global_;
  rclcpp::Subscription<PolygonStamped>::SharedPtr stop_, slowdown_, state_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_;
  std::optional<Polygon> local_msg_, global_msg_;
  std::vector<Polygon> local_all_;  // every local costmap footprint, republishes included
  std::optional<PolygonStamped> stop_msg_, slowdown_msg_, state_msg_;
};
}  // namespace

TEST_F(NodeTest, PublishesFootprintAndZones)
{
  ASSERT_TRUE(spin_until(kHome, [this] { return local_msg_ && global_msg_ && stop_msg_ && slowdown_msg_ && state_msg_; }));
  const auto footprint = to_polygon(*local_msg_);
  EXPECT_GE(footprint.size(), 3u);
  EXPECT_EQ(to_polygon(*global_msg_), footprint);
  EXPECT_EQ(to_polygon(state_msg_->polygon), footprint);
  EXPECT_EQ(state_msg_->header.frame_id, "base_footprint");
  EXPECT_EQ(stop_msg_->header.frame_id, "base_footprint");
  // Each zone is the footprint grown by its margin (float32 message coordinates).
  EXPECT_NEAR(hf::contains(to_polygon(stop_msg_->polygon), footprint).margin_m, 0.05, 1e-3);
  EXPECT_NEAR(hf::contains(to_polygon(slowdown_msg_->polygon), footprint).margin_m, 0.30, 1e-3);
  const double home_area = hf::area(footprint);

  // level_extension: the arm reaches forward with the payload level (1.995 m2 against 1.538 m2 unpadded).
  EXPECT_TRUE(spin_until(hfr::test::example_pose("level_extension"),
                         [&] { return local_msg_ && hf::area(to_polygon(*local_msg_)) > home_area + 0.1; }));
}

TEST_F(NodeTest, LateSubscriberGetsTheFootprint)
{
  ASSERT_TRUE(spin_until(kHome, [this] { return local_msg_.has_value(); }));
  // Nav2's costmaps subscribe without transient local durability: only a republish reaches them, and it is
  // repeated in case the subscriber's side of the match comes later.
  std::vector<Polygon> late;
  auto subscription = probe_->create_subscription<Polygon>(
    "/local_costmap/footprint", rclcpp::SystemDefaultsQoS(), [&late](const Polygon & m) { late.push_back(m); });
  ASSERT_TRUE(spin_until(kHome, [&late] { return late.size() >= 2; }));
  EXPECT_EQ(to_polygon(late.front()), to_polygon(*local_msg_));
}

TEST_F(NodeTest, OnlyGrowsWhileTheBaseMoves)
{
  ASSERT_TRUE(spin_until(hfr::test::example_pose("level_extension"), [this] { return local_msg_.has_value(); }));
  const auto extended = to_polygon(*local_msg_);
  // The base starts driving (/cmd_vel), then the arm goes back home. Home reaches wider than level_extension, so
  // the footprint grows to cover both: every footprint published while moving contains the extended one.
  local_all_.clear();
  const auto never = [] { return false; };
  spin_until(hfr::test::example_pose("level_extension"), never, 0.2, 300ms);
  spin_until(kHome, never, 0.2, 1500ms);
  ASSERT_FALSE(local_all_.empty());
  for (const auto & message : local_all_) {
    EXPECT_GE(hf::contains(to_polygon(message), extended).margin_m, -1e-5);
  }
  const double grown = hf::area(to_polygon(local_all_.back()));
  // Stopped: after the 0.5 s hold the footprint shrinks to home.
  EXPECT_TRUE(spin_until(kHome, [&] { return local_msg_ && hf::area(to_polygon(*local_msg_)) < grown - 0.1; }, 0.0));
}

TEST(HullFootprintNode, RejectsAnUnknownArmJoint)
{
  auto joints = hfr::test::kArmJoints;
  joints.push_back("no_such_joint");
  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "--params-file", std::string(HULL_FOOTPRINT_ROS_CONFIG_DIR) + "/example.yaml"});
  options.parameter_overrides(
    {rclcpp::Parameter("robot_description", hfr::test::example_urdf()), rclcpp::Parameter("arm_joints", joints)});
  EXPECT_THROW(hfr::HullFootprintNode node(options), std::invalid_argument);
}

namespace
{
std::string construction_error(const std::vector<rclcpp::Parameter> & overrides)
{
  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "--params-file", std::string(HULL_FOOTPRINT_ROS_CONFIG_DIR) + "/example.yaml"});
  std::vector<rclcpp::Parameter> parameters{rclcpp::Parameter("robot_description", hfr::test::example_urdf())};
  for (const auto & parameter : overrides) parameters.push_back(parameter);
  options.parameter_overrides(parameters);
  try {
    hfr::HullFootprintNode node(options);
  } catch (const std::invalid_argument & error) {
    return error.what();
  }
  return "";
}
}  // namespace

TEST(HullFootprintNode, ErrorsNameTheParameter)
{
  const auto disc = construction_error({rclcpp::Parameter("model", "disc"),
                                        rclcpp::Parameter("disc.links", std::vector<std::string>{})});
  EXPECT_NE(disc.find("disc"), std::string::npos) << disc;
  EXPECT_NE(disc.find("Parameter"), std::string::npos) << disc;
  const auto urdf = construction_error({rclcpp::Parameter("robot_description", "<robot name=")});
  EXPECT_NE(urdf.find("robot_description"), std::string::npos) << urdf;
}
