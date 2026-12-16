#include <gtest/gtest.h>

#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "environment.hpp"
#include "hull_footprint_ros/node_config.hpp"

namespace hf = hull_footprint;
namespace hfr = hull_footprint_ros;
using hfr::test::example_urdf;
using hfr::test::kArmJoints;

namespace
{
const auto * const kEnvironment = ::testing::AddGlobalTestEnvironment(new hfr::test::RclcppEnvironment);

std::vector<rclcpp::Parameter> required()
{
  return {rclcpp::Parameter("robot_description", example_urdf()), rclcpp::Parameter("arm_joints", kArmJoints)};
}

hfr::NodeConfig config_with(std::vector<rclcpp::Parameter> overrides)
{
  auto parameters = required();
  for (auto & parameter : overrides) parameters.push_back(std::move(parameter));
  auto node = std::make_shared<rclcpp::Node>("hull_footprint_node", rclcpp::NodeOptions().parameter_overrides(parameters));
  return hfr::declare_config(*node);
}

std::string what_of(const std::vector<rclcpp::Parameter> & overrides)
{
  try {
    config_with(overrides);
  } catch (const std::invalid_argument & error) {
    return error.what();
  }
  return "";
}
}  // namespace

TEST(NodeConfig, Defaults)
{
  const auto config = config_with({});
  EXPECT_EQ(config.base_frame, "base_footprint");
  EXPECT_EQ(config.model, "collision");
  EXPECT_EQ(config.padding, hf::Padding::ExactOffset);
  EXPECT_DOUBLE_EQ(config.padding_m, 0.02);
  EXPECT_DOUBLE_EQ(config.change_threshold_m, 0.01);
  EXPECT_DOUBLE_EQ(config.rate_hz, 20.0);
  EXPECT_DOUBLE_EQ(config.stale_after_s, 0.5);
  EXPECT_EQ(config.arm_joints, kArmJoints);
  EXPECT_FALSE(config.payload.has_value());
  EXPECT_EQ(config.cylinder_sides, 16);
  EXPECT_TRUE(config.disc.links.empty());
  EXPECT_EQ(config.disc.disc_samples, 16);
  EXPECT_EQ(config.disc.segment_samples, 3);
  EXPECT_EQ(config.costmap_topics, (std::vector<std::string>{"/local_costmap/footprint", "/global_costmap/footprint"}));
  EXPECT_TRUE(config.zones.empty());
  EXPECT_DOUBLE_EQ(config.inflation_radius_m, 0.0);
  EXPECT_DOUBLE_EQ(config.nav2_padding_m, 0.0);
  EXPECT_EQ(config.joint_states_topic, "/joint_states");
  EXPECT_EQ(config.cmd_vel_topic, "/cmd_vel");
  EXPECT_FALSE(config.cmd_vel_stamped);  // Nav2 in Jazzy publishes unstamped Twist by default
  EXPECT_EQ(config.footprint_topic, "~/footprint");
}

TEST(NodeConfig, Payload)
{
  const auto config = config_with({rclcpp::Parameter("payload.link", "tool0"),
                                   rclcpp::Parameter("payload.size", std::vector<double>{1.2, 1.2, 0.04}),
                                   rclcpp::Parameter("payload.center", std::vector<double>{0.0, 0.0, 0.035})});
  ASSERT_TRUE(config.payload);
  EXPECT_EQ(config.payload->link, "tool0");
  EXPECT_TRUE(config.payload->size.isApprox(Eigen::Vector3d(1.2, 1.2, 0.04)));
  EXPECT_TRUE(config.payload->center.isApprox(Eigen::Vector3d(0.0, 0.0, 0.035)));
}

TEST(NodeConfig, RejectsZeroPayloadSize)
{
  const auto what = what_of({rclcpp::Parameter("payload.link", "tool0")});  // size left at [0, 0, 0]
  EXPECT_NE(what.find("payload.size"), std::string::npos) << what;
}

TEST(NodeConfig, RejectsEmptyRobotDescription)
{
  const auto what = what_of({rclcpp::Parameter("robot_description", "")});
  EXPECT_NE(what.find("robot_description"), std::string::npos) << what;
}

TEST(NodeConfig, RejectsUnknownModel)
{
  const auto what = what_of({rclcpp::Parameter("model", "mesh")});
  EXPECT_NE(what.find("model"), std::string::npos) << what;
  EXPECT_NE(what.find("collision"), std::string::npos) << what;
  EXPECT_NE(what.find("disc"), std::string::npos) << what;
}

TEST(NodeConfig, RejectsUnknownPaddingMethod)
{
  const auto what = what_of({rclcpp::Parameter("padding_method", "push")});
  EXPECT_NE(what.find("padding_method"), std::string::npos) << what;
}

TEST(NodeConfig, RejectsZoneListsOfDifferentLength)
{
  const auto what = what_of({rclcpp::Parameter("zones.names", std::vector<std::string>{"stop", "slowdown"}),
                             rclcpp::Parameter("zones.topics", std::vector<std::string>{"/stop"}),
                             rclcpp::Parameter("zones.margins_m", std::vector<double>{0.05, 0.3})});
  EXPECT_NE(what.find("zones"), std::string::npos) << what;
}

TEST(NodeConfig, RejectsDiscRadiiOfWrongLength)
{
  const auto what =
    what_of({rclcpp::Parameter("disc.links", std::vector<std::string>{"shoulder_pan_link", "upper_arm_link"}),
             rclcpp::Parameter("disc.radii_m", std::vector<double>{0.1})});
  EXPECT_NE(what.find("disc.radii_m"), std::string::npos) << what;
}

namespace
{
std::string validate_what(const std::vector<rclcpp::Parameter> & overrides)
{
  const auto config = config_with(overrides);
  const hf::FootprintProjector projector(config.robot_description, config.payload, config.base_frame);
  try {
    hfr::validate(config, projector);
  } catch (const std::invalid_argument & error) {
    return error.what();
  }
  return "";
}
}  // namespace

TEST(NodeConfig, RejectsUnknownArmJoints)
{
  auto joints = kArmJoints;
  joints.push_back("no_such_joint");
  joints.push_back("another_joint");
  const auto what = validate_what({rclcpp::Parameter("arm_joints", joints)});
  EXPECT_NE(what.find("no_such_joint"), std::string::npos) << what;
  EXPECT_NE(what.find("another_joint"), std::string::npos) << what;
}

TEST(NodeConfig, RejectsFixedArmJoint)
{
  auto joints = kArmJoints;
  joints.push_back("tool0_joint");
  const auto what = validate_what({rclcpp::Parameter("arm_joints", joints)});
  EXPECT_NE(what.find("tool0_joint"), std::string::npos) << what;
  EXPECT_NE(what.find("fixed"), std::string::npos) << what;
}

TEST(NodeConfig, RejectsUnknownDiscLinks)
{
  const auto links = validate_what({rclcpp::Parameter("model", "disc"),
                                    rclcpp::Parameter("disc.links", std::vector<std::string>{"no_such_link"}),
                                    rclcpp::Parameter("disc.base_links", std::vector<std::string>{"base_link"})});
  EXPECT_NE(links.find("no_such_link"), std::string::npos) << links;
  const auto base = validate_what({rclcpp::Parameter("model", "disc"),
                                   rclcpp::Parameter("disc.links", std::vector<std::string>{"shoulder_pan_link"}),
                                   rclcpp::Parameter("disc.base_links", std::vector<std::string>{"no_base_link"})});
  EXPECT_NE(base.find("no_base_link"), std::string::npos) << base;
}

TEST(NodeConfig, PackageResolver)
{
  const auto path = hfr::package_resolver()("package://hull_footprint/example/example_robot.urdf");
  EXPECT_NE(path.find("/example/example_robot.urdf"), std::string::npos) << path;
  EXPECT_TRUE(std::ifstream(path).good()) << path;
  EXPECT_THROW(hfr::package_resolver()("https://example.com/m.stl"), std::invalid_argument);
}

TEST(NodeConfig, DiscRadiiOverride)
{
  const auto config =
    config_with({rclcpp::Parameter("disc.links", std::vector<std::string>{"shoulder_pan_link", "upper_arm_link"}),
                 rclcpp::Parameter("disc.radii_m", std::vector<double>{0.1, -1.0})});
  ASSERT_EQ(config.disc.links.size(), 2u);
  EXPECT_EQ(config.disc.links[0].link, "shoulder_pan_link");
  ASSERT_TRUE(config.disc.links[0].radius_m);
  EXPECT_DOUBLE_EQ(*config.disc.links[0].radius_m, 0.1);
  EXPECT_FALSE(config.disc.links[1].radius_m.has_value());
}
