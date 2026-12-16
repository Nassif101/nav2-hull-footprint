#include <gtest/gtest.h>

#include <map>
#include <string>
#include <vector>

#include "hull_footprint_ros/ownership.hpp"

using hull_footprint_ros::ownership_problems;
using Publishers = std::map<std::string, std::vector<std::string>>;

namespace
{
bool mentions(const std::vector<std::string> & problems, const std::string & text)
{
  for (const auto & problem : problems) {
    if (problem.find(text) != std::string::npos) return true;
  }
  return false;
}
}  // namespace

TEST(Ownership, OwnerOnlyIsFine)
{
  EXPECT_TRUE(ownership_problems({{"/local_costmap/footprint", {"/hull_footprint_node"}},
                                  {"/global_costmap/footprint", {"/hull_footprint_node"}}},
                                 "/hull_footprint_node")
                .empty());
  // The owner may be given without the leading slash.
  EXPECT_TRUE(ownership_problems({{"/a", {"/hull_footprint_node"}}}, "hull_footprint_node").empty());
}

TEST(Ownership, NoPublisher)
{
  const auto problems = ownership_problems({{"/local_costmap/footprint", {}}}, "/hull_footprint_node");
  ASSERT_EQ(problems.size(), 1u);
  EXPECT_TRUE(mentions(problems, "/local_costmap/footprint"));
}

TEST(Ownership, ForeignPublisher)
{
  const auto problems = ownership_problems(
    {{"/local_costmap/footprint", {"/hull_footprint_node", "/robot/other_node"}}}, "/hull_footprint_node");
  ASSERT_EQ(problems.size(), 1u);
  EXPECT_TRUE(mentions(problems, "/local_costmap/footprint"));
  EXPECT_TRUE(mentions(problems, "/robot/other_node"));
}

TEST(Ownership, TwoOwners)
{
  const auto problems = ownership_problems(
    {{"/local_costmap/footprint", {"/hull_footprint_node", "/hull_footprint_node"}}}, "/hull_footprint_node");
  ASSERT_EQ(problems.size(), 1u);
  EXPECT_TRUE(mentions(problems, "2"));
}
