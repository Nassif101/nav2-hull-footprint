#include <gtest/gtest.h>

#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include "hull_footprint_ros/ownership.hpp"

using hull_footprint_ros::full_node_name;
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

TEST(Ownership, TwoOwnerPublishers)
{
  const auto problems = ownership_problems(
    {{"/local_costmap/footprint", {"/hull_footprint_node", "/hull_footprint_node"}}}, "/hull_footprint_node");
  ASSERT_EQ(problems.size(), 1u);
  EXPECT_TRUE(mentions(problems, "/local_costmap/footprint"));
  EXPECT_TRUE(mentions(problems, "/hull_footprint_node"));
  EXPECT_TRUE(mentions(problems, "2 publishers"));
}

TEST(Ownership, OnlyAForeignPublisher)
{
  // The owner itself is missing (for example under another namespace): say so, not "also".
  const auto problems =
    ownership_problems({{"/local_costmap/footprint", {"/robot1/hull_footprint_node"}}}, "/hull_footprint_node");
  ASSERT_EQ(problems.size(), 1u);
  EXPECT_TRUE(mentions(problems, "not published by /hull_footprint_node"));
  EXPECT_TRUE(mentions(problems, "/robot1/hull_footprint_node"));
  EXPECT_FALSE(mentions(problems, "also"));
}

TEST(Ownership, EveryTopicIsChecked)
{
  const auto problems = ownership_problems({{"/a", {}}, {"/b", {"/owner", "/x"}}}, "/owner");
  EXPECT_EQ(problems.size(), 2u);
  EXPECT_TRUE(mentions(problems, "/a"));
  EXPECT_TRUE(mentions(problems, "/b"));
}

TEST(Ownership, EmptyOwnerThrows)
{
  EXPECT_THROW(ownership_problems({{"/a", {"/x"}}}, ""), std::invalid_argument);
}

TEST(Ownership, FullNodeName)
{
  EXPECT_EQ(full_node_name("/", "hull_footprint_node"), "/hull_footprint_node");
  EXPECT_EQ(full_node_name("/robot1", "hull_footprint_node"), "/robot1/hull_footprint_node");
  EXPECT_EQ(full_node_name("/robot1/", "hull_footprint_node"), "/robot1/hull_footprint_node");
}
