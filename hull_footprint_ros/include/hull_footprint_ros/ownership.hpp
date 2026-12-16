#pragma once
// Whether the footprint topics have exactly one publisher: the footprint node. Another publisher (a second footprint
// node, a launch file's static footprint) would overwrite the footprint unpredictably.
#include <map>
#include <string>
#include <vector>

namespace hull_footprint_ros
{
// `publishers_by_topic`: each topic's publishing nodes, full names ("/namespace/name"), one entry per publisher.
// `owner`: the footprint node's full name (a missing leading slash is added; empty throws std::invalid_argument).
// One message per problem: a topic with no publisher, a topic the owner does not publish, publishers other than the
// owner, or several publishers of the owner. Empty when every topic is owned.
std::vector<std::string> ownership_problems(const std::map<std::string, std::vector<std::string>> & publishers_by_topic,
                                            const std::string & owner);

// "/namespace/name" from a publisher's node namespace and node name ("/" is the root namespace).
std::string full_node_name(const std::string & node_namespace, const std::string & node_name);
}  // namespace hull_footprint_ros
