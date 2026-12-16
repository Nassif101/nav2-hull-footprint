#pragma once
// Whether the footprint topics have exactly one publisher: the footprint node. Another publisher (a second footprint
// node, a launch file's static footprint) would overwrite the footprint unpredictably.
#include <map>
#include <string>
#include <vector>

namespace hull_footprint_ros
{
// `publishers_by_topic`: each topic's publishing nodes, full names ("/namespace/name"). `owner`: the footprint
// node's full name (a missing leading slash is added). One message per problem: a topic with no publisher, a
// publisher other than the owner, or several instances of the owner. Empty when every topic is owned.
std::vector<std::string> ownership_problems(const std::map<std::string, std::vector<std::string>> & publishers_by_topic,
                                            const std::string & owner);
}  // namespace hull_footprint_ros
