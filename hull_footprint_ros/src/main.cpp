#include <exception>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "hull_footprint_ros/hull_footprint_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int status = 0;
  try {
    rclcpp::spin(std::make_shared<hull_footprint_ros::HullFootprintNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("hull_footprint_node"), "%s", error.what());
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
