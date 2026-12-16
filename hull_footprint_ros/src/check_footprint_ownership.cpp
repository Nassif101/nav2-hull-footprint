// check_footprint_ownership --owner NODE --topics TOPIC [TOPIC ...] [--discovery-seconds S]
//
// A read-only check of the ROS graph: every footprint topic must be published by NODE and nothing else. Waits until
// the publisher lists have been stable for 2 s (at most S seconds, default 8), prints each problem, and exits 1 on
// any problem, 0 otherwise.
#include <chrono>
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
      const auto & ns = info.node_namespace();
      names.push_back((ns == "/" ? "" : ns) + "/" + info.node_name());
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
      try {
        discovery_s = std::stod(args[++i]);
      } catch (const std::exception &) {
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
  auto node = std::make_shared<rclcpp::Node>("check_footprint_ownership");
  const auto start = std::chrono::steady_clock::now();
  auto last = publishers(*node, topics);
  auto stable_since = start;
  while (std::chrono::steady_clock::now() - start < std::chrono::duration<double>(discovery_s)) {
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    const auto now = publishers(*node, topics);
    if (now != last) {
      last = now;
      stable_since = std::chrono::steady_clock::now();
    } else if (std::chrono::steady_clock::now() - stable_since >= std::chrono::seconds(2)) {
      break;
    }
  }
  const auto problems = hull_footprint_ros::ownership_problems(last, owner);
  for (const auto & problem : problems) std::cout << problem << "\n";
  if (problems.empty()) std::cout << "OK: " << topics.size() << " topics owned by " << owner << "\n";
  rclcpp::shutdown();
  return problems.empty() ? 0 : 1;
}
