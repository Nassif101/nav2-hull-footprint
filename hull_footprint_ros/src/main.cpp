#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "hull_footprint_ros/hull_footprint_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<hull_footprint_ros::HullFootprintNode>());
  rclcpp::shutdown();
  return 0;
}
