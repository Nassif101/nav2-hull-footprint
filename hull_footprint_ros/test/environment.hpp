#pragma once
// rclcpp set up once for a test binary, and the example robot of the hull_footprint package.
#include <gtest/gtest.h>

#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>

namespace hull_footprint_ros::test
{
class RclcppEnvironment : public ::testing::Environment
{
public:
  void SetUp() override { rclcpp::init(0, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }
};

inline std::string example_file(const std::string & name)
{
  std::ifstream stream(ament_index_cpp::get_package_share_directory("hull_footprint") + "/example/" + name);
  std::stringstream buffer;
  buffer << stream.rdbuf();
  return buffer.str();
}

inline std::string example_urdf() { return example_file("example_robot.urdf"); }

inline const std::vector<std::string> kArmJoints = {"shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
                                                    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"};

// A named pose of the example robot, in kArmJoints order.
inline std::vector<double> example_pose(const std::string & name)
{
  const auto pose = nlohmann::json::parse(example_file("example_robot.json")).at("poses").at(name);
  std::vector<double> values;
  for (const auto & joint : kArmJoints) values.push_back(pose.at(joint).get<double>());
  return values;
}
}  // namespace hull_footprint_ros::test
