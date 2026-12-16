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
                                                  [this](const Polygon & m) { local_msg_ = m; });
    global_ = probe_->create_subscription<Polygon>("/global_costmap/footprint", latched,
                                                   [this](const Polygon & m) { global_msg_ = m; });
    stop_ = probe_->create_subscription<PolygonStamped>("/collision_monitor/stop_zone_in", latched,
                                                        [this](const PolygonStamped & m) { stop_msg_ = m; });
    executor_.add_node(node_);
    executor_.add_node(probe_);
  }

  // Publishes `pose` every 50 ms and spins until `done` or 3 s.
  bool spin_until(const std::vector<double> & pose, const std::function<bool()> & done)
  {
    const auto deadline = std::chrono::steady_clock::now() + 3s;
    while (std::chrono::steady_clock::now() < deadline) {
      sensor_msgs::msg::JointState state;
      state.header.stamp = probe_->now();
      state.name = hfr::test::kArmJoints;
      state.position = pose;
      joints_->publish(state);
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
  rclcpp::Subscription<PolygonStamped>::SharedPtr stop_;
  std::optional<Polygon> local_msg_, global_msg_;
  std::optional<PolygonStamped> stop_msg_;
};
}  // namespace

TEST_F(NodeTest, PublishesFootprintAndZones)
{
  ASSERT_TRUE(spin_until(kHome, [this] { return local_msg_ && global_msg_ && stop_msg_; }));
  const auto footprint = to_polygon(*local_msg_);
  EXPECT_GE(footprint.size(), 3u);
  EXPECT_EQ(to_polygon(*global_msg_), footprint);
  EXPECT_EQ(stop_msg_->header.frame_id, "base_footprint");
  EXPECT_GE(hf::contains(to_polygon(stop_msg_->polygon), footprint).margin_m, -1e-6);
  const double home_area = hf::area(footprint);

  // level_extension: the arm reaches forward with the payload level (1.995 m2 against 1.538 m2 unpadded).
  local_msg_.reset();
  ASSERT_TRUE(spin_until(hfr::test::example_pose("level_extension"), [this] { return local_msg_.has_value(); }));
  EXPECT_GT(hf::area(to_polygon(*local_msg_)), home_area + 0.1);
}

TEST_F(NodeTest, LateSubscriberGetsTheFootprint)
{
  ASSERT_TRUE(spin_until(kHome, [this] { return local_msg_.has_value(); }));
  // Nav2's costmaps subscribe without transient local durability: only a republish reaches them.
  std::optional<Polygon> late;
  auto subscription = probe_->create_subscription<Polygon>(
    "/local_costmap/footprint", rclcpp::SystemDefaultsQoS(), [&late](const Polygon & m) { late = m; });
  ASSERT_TRUE(spin_until(kHome, [&late] { return late.has_value(); }));
  EXPECT_EQ(to_polygon(*late), to_polygon(*local_msg_));
}
