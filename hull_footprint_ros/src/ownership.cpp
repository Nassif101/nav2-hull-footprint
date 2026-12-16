#include "hull_footprint_ros/ownership.hpp"

#include <algorithm>

namespace hull_footprint_ros
{
std::vector<std::string> ownership_problems(const std::map<std::string, std::vector<std::string>> & publishers_by_topic,
                                            const std::string & owner)
{
  const std::string full = owner.empty() || owner.front() == '/' ? owner : "/" + owner;
  std::vector<std::string> problems;
  for (const auto & [topic, publishers] : publishers_by_topic) {
    if (publishers.empty()) {
      problems.push_back(topic + ": no publisher (expected " + full + ")");
      continue;
    }
    const auto instances = std::count(publishers.begin(), publishers.end(), full);
    if (instances > 1) problems.push_back(topic + ": " + std::to_string(instances) + " instances of " + full);
    std::vector<std::string> others;
    for (const auto & publisher : publishers) {
      if (publisher != full) others.push_back(publisher);
    }
    if (!others.empty()) {
      std::string list;
      for (const auto & other : others) list += (list.empty() ? "" : ", ") + other;
      problems.push_back(topic + ": also published by " + list);
    }
  }
  return problems;
}
}  // namespace hull_footprint_ros
