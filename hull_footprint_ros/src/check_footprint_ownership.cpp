// check_footprint_ownership --owner NODE --topics TOPIC [TOPIC ...] [--discovery-seconds S]
//
// A read-only check of the ROS graph: every footprint topic must be published by NODE and nothing else. Waits until
// the topics are owned, or until the publisher lists have been stable for 2 s and every topic has some publisher
// (at most S seconds, default 8), prints each problem, and exits 0 when every topic is owned, 1 on a problem, 2 on
// a usage error or an interrupted check.
#include <chrono>
#include <cmath>
#include <iostream>
#include <map>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "hull_footprint_ros/ownership.hpp"

namespace
{
std::map<std::string, std::vector<std::string>> publishers(rclcpp::Node & node, const std::vector<std::string> & topics)
{
  std::map<std::string, std::vector<std::string>> result;
  for (const auto & topic : topics) {
    auto & names = result[topic];
    for (const auto & info : node.get_publishers_info_by_topic(topic)) {
      names.push_back(hull_footprint_ros::full_node_name(info.node_namespace(), info.node_name()));
    }
  }
  return result;
}

int usage()
{
  std::cerr << "usage: check_footprint_ownership --owner NODE --topics TOPIC [TOPIC ...] [--discovery-seconds S]\n";
  return 2;
}
}  // namespace

int main(int argc, char ** argv)
{
  const auto args = rclcpp::init_and_remove_ros_arguments(argc, argv);
  std::string owner;
  std::vector<std::string> topics;
  double discovery_s = 8.0;
  for (size_t i = 1; i < args.size(); ++i) {
    if (args[i] == "--owner" && i + 1 < args.size()) {
      owner = args[++i];
    } else if (args[i] == "--discovery-seconds" && i + 1 < args.size()) {
      const std::string value = args[++i];
      size_t used = 0;
      try {
        discovery_s = std::stod(value, &used);
      } catch (const std::exception &) {
        used = 0;
      }
      if (used != value.size() || !std::isfinite(discovery_s) || discovery_s <= 0.0) {
        rclcpp::shutdown();
        return usage();
      }
    } else if (args[i] == "--topics") {
      while (i + 1 < args.size() && args[i + 1].rfind("--", 0) != 0) topics.push_back(args[++i]);
    } else {
      rclcpp::shutdown();
      return usage();
    }
  }
  if (owner.empty() || topics.empty()) {
    rclcpp::shutdown();
    return usage();
  }
  // A minimal node: no parameter services, parameter events or rosout.
  auto node = std::make_shared<rclcpp::Node>(
    "check_footprint_ownership",
    rclcpp::NodeOptions().start_parameter_services(false).start_parameter_event_publisher(false).enable_rosout(false));
  std::vector<std::string> problems;
  try {
    const auto start = std::chrono::steady_clock::now();
    auto last = publishers(*node, topics);
    auto stable_since = start;
    bool settled = false;
    while (rclcpp::ok() && std::chrono::steady_clock::now() - start < std::chrono::duration<double>(discovery_s)) {
      if (hull_footprint_ros::ownership_problems(last, owner).empty()) {
        settled = true;
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
      const auto now = publishers(*node, topics);
      if (now != last) {
        last = now;
        stable_since = std::chrono::steady_clock::now();
      } else if (std::chrono::steady_clock::now() - stable_since >= std::chrono::seconds(2)) {
        // A topic without any publisher may still be starting: keep waiting for it until the deadline.
        bool missing = false;
        for (const auto & [topic, names] : last) missing = missing || names.empty();
        if (!missing) {
          settled = true;
          break;
        }
      }
    }
    if (!rclcpp::ok()) return 2;
    problems = hull_footprint_ros::ownership_problems(last, owner);
    if (!settled && !problems.empty()) {
      std::cerr << "The publisher lists were still changing after " << discovery_s << " s; deciding on the latest\n";
    }
  } catch (const std::exception & error) {
    std::cerr << error.what() << "\n";
    if (rclcpp::ok()) rclcpp::shutdown();
    return 2;
  }
  for (const auto & problem : problems) std::cout << problem << "\n";
  if (problems.empty()) std::cout << "OK: " << topics.size() << " topics owned by " << owner << "\n";
  rclcpp::shutdown();
  return problems.empty() ? 0 : 1;
}
