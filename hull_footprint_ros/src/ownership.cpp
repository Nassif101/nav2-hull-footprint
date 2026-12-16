#include "hull_footprint_ros/ownership.hpp"

#include <algorithm>
#include <stdexcept>

namespace hull_footprint_ros
{
std::vector<std::string> ownership_problems(const std::map<std::string, std::vector<std::string>> & publishers_by_topic,
                                            const std::string & owner)
{
  if (owner.empty()) throw std::invalid_argument("ownership_problems needs the owner's node name");
  const std::string full = owner.front() == '/' ? owner : "/" + owner;
  std::vector<std::string> problems;
  for (const auto & [topic, publishers] : publishers_by_topic) {
    if (publishers.empty()) {
      problems.push_back(topic + ": no publisher (expected " + full + ")");
      continue;
    }
    const auto own = std::count(publishers.begin(), publishers.end(), full);
    std::string others;
    for (const auto & publisher : publishers) {
      if (publisher != full) others += (others.empty() ? "" : ", ") + publisher;
    }
    if (own == 0) {
      problems.push_back(topic + ": not published by " + full + "; published by " + others);
      continue;
    }
    if (own > 1) problems.push_back(topic + ": " + full + " has " + std::to_string(own) + " publishers");
    if (!others.empty()) problems.push_back(topic + ": also published by " + others);
  }
  return problems;
}

std::string full_node_name(const std::string & node_namespace, const std::string & node_name)
{
  std::string ns = node_namespace;
  while (!ns.empty() && ns.back() == '/') ns.pop_back();
  return ns + "/" + node_name;
}
}  // namespace hull_footprint_ros
