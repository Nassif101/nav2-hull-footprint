#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "hull_footprint/footprint_model.hpp"
#include "support.hpp"

namespace hf = hull_footprint;
using hf::test::example_arm_joints;
using hf::test::example_disc_config;
using hf::test::example_payload;
using hf::test::example_pose;
using hf::test::example_pose_names;
using hf::test::example_urdf;

namespace
{
std::shared_ptr<const hf::FootprintProjector> projector()
{
  static const auto instance = std::make_shared<const hf::FootprintProjector>(example_urdf(), example_payload());
  return instance;
}

std::shared_ptr<const hf::FootprintProjector> bare_projector()
{
  static const auto instance = std::make_shared<const hf::FootprintProjector>(example_urdf(), std::nullopt);
  return instance;
}

std::vector<double> values(const std::string & name)
{
  const auto pose = example_pose(name);
  std::vector<double> q;
  for (const auto & joint : example_arm_joints()) q.push_back(pose.at(joint));
  return q;
}

hf::JointMap joints_of(const std::vector<double> & q)
{
  hf::JointMap joints;
  const auto order = example_arm_joints();
  for (size_t i = 0; i < order.size(); ++i) joints[order[i]] = q[i];
  return joints;
}

// Four named poses plus 21 joint-space samples on home -> vertical_carry, home -> level_extension, home -> carry
// and carry -> vertical_carry.
std::vector<std::pair<std::string, hf::JointMap>> sweep()
{
  std::vector<std::pair<std::string, hf::JointMap>> poses;
  for (const auto & name : {"home", "vertical_carry", "level_extension", "carry"}) {
    poses.emplace_back(name, joints_of(values(name)));
  }
  for (const auto & [origin, target] : std::vector<std::pair<std::string, std::string>>{
         {"home", "vertical_carry"}, {"home", "level_extension"}, {"home", "carry"}, {"carry", "vertical_carry"}}) {
    const auto from = values(origin), to = values(target);
    for (int i = 1; i <= 21; ++i) {
      std::vector<double> q;
      for (size_t j = 0; j < from.size(); ++j) q.push_back(from[j] + (to[j] - from[j]) * i / 22.0);
      poses.emplace_back(origin + "->" + target + " " + std::to_string(i), joints_of(q));
    }
  }
  return poses;
}

std::array<double, 4> bounds(const hf::Polygon & polygon)
{
  std::array<double, 4> b{INFINITY, -INFINITY, INFINITY, -INFINITY};
  for (const auto & [x, y] : polygon) {
    b = {std::min(b[0], x), std::max(b[1], x), std::min(b[2], y), std::max(b[3], y)};
  }
  return b;
}

std::shared_ptr<const hf::FootprintModel> collision()
{
  return std::make_shared<const hf::CollisionHullModel>(projector(), 16);
}
std::shared_ptr<const hf::FootprintModel> disc()
{
  return std::make_shared<const hf::DiscHullModel>(projector(), example_disc_config());
}
}  // namespace

TEST(FootprintModels, MatchesProjectorBounds)
{
  // Reference rectangles (x min, x max, y min, y max) for these poses, drawn independently of this code as the
  // robot's projected bounds plus a 0.02 m perimeter allowance.
  const std::vector<std::pair<std::string, std::array<double, 4>>> references = {
    {"home", {-0.7, 0.54, -0.62, 0.62}},
    {"vertical_carry", {-0.7, 0.54, -0.385, 0.385}},
    {"carry", {-0.7, 0.54, -0.62, 0.62}}};
  for (const auto & [name, expected] : references) {
    const auto actual = bounds(collision()->footprint(example_pose(name), 0.0));
    EXPECT_NEAR(actual[0], expected[0] + 0.02, 0.006) << name;
    EXPECT_NEAR(actual[1], expected[1] - 0.02, 0.006) << name;
    EXPECT_NEAR(actual[2], expected[2] + 0.02, 0.006) << name;
    EXPECT_NEAR(actual[3], expected[3] - 0.02, 0.006) << name;
  }
}

TEST(FootprintModels, ContainsCollisionOverSweep)
{
  const auto collision_model = collision();
  const auto disc_model = disc();
  for (const auto & [name, joints] : sweep()) {
    EXPECT_GE(hf::contains(disc_model->footprint(joints, 0.0), collision_model->points(joints)).margin_m, -1e-9)
      << name;
  }
}

TEST(FootprintModels, RadiiFromUrdf)
{
  const auto config = example_disc_config();
  const hf::DiscHullModel model(projector(), config);
  ASSERT_EQ(model.radii().size(), config.links.size());
  for (size_t i = 0; i < config.links.size(); ++i) {
    const double r = model.radii()[i];
    EXPECT_GE(r, 0.0) << config.links[i].link;
    EXPECT_LE(r, 0.25) << config.links[i].link;
    EXPECT_NEAR(std::round(r / 0.005) * 0.005, r, 1e-12) << config.links[i].link;
    // Every link with collision geometry gets a positive radius; tool0 has none.
    if (config.links[i].link != "tool0") EXPECT_GT(r, 0.0) << config.links[i].link;
  }
}

TEST(FootprintModels, FiniteOutputOverSweep)
{
  for (const auto & model : {collision(), disc()}) {
    for (const auto & [name, joints] : sweep()) {
      const auto footprint = model->footprint(joints, 0.02);
      EXPECT_GE(footprint.size(), 3u) << name;
      EXPECT_LE(footprint.size(), 40u) << name;
      EXPECT_GT(hf::area(footprint), 0.0) << name;
    }
  }
}

TEST(FootprintModels, CentroidPaddingOption)
{
  const auto model = collision();
  const auto q = example_pose("level_extension");
  EXPECT_EQ(model->footprint(q, 0.02, hf::Padding::CentroidPush),
            hf::convex_hull(hf::centroid_push(hf::convex_hull(model->points(q)), 0.02)));
  EXPECT_EQ(model->footprint(q, 0.02), hf::offset_outward(hf::convex_hull(model->points(q)), 0.02));
}

TEST(FootprintModels, WithoutPayload)
{
  const hf::DiscHullModel with(projector(), example_disc_config());
  const hf::DiscHullModel without(bare_projector(), example_disc_config());
  for (const auto & name : example_pose_names()) {
    const auto all = with.points(example_pose(name));
    const auto bare = without.points(example_pose(name));
    ASSERT_EQ(bare.size() + 8, all.size()) << name;
    EXPECT_TRUE(std::equal(bare.begin(), bare.end(), all.begin())) << name;  // the payload corners come last
  }
}

TEST(FootprintModels, RadiiIgnoreThePayload)
{
  const hf::DiscHullModel with(projector(), example_disc_config());
  const hf::DiscHullModel without(bare_projector(), example_disc_config());
  EXPECT_EQ(with.radii(), without.radii());
  // The payload on a link that has collision geometry of its own: that geometry still counts.
  auto on_wrist = example_payload();
  on_wrist.link = "wrist_3_link";
  const hf::DiscHullModel wrist(std::make_shared<const hf::FootprintProjector>(example_urdf(), on_wrist),
                                example_disc_config());
  EXPECT_EQ(wrist.radii(), without.radii());
}

TEST(FootprintModels, DiscRadiiOfTheExample)
{
  const hf::DiscHullModel model(projector(), example_disc_config());
  const std::vector<double> expected{0.11, 0.085, 0.07, 0.065, 0.055, 0.06, 0.0};  // shoulder_pan_link .. tool0
  ASSERT_EQ(model.radii().size(), expected.size());
  for (size_t i = 0; i < expected.size(); ++i) EXPECT_NEAR(model.radii()[i], expected[i], 1e-12) << i;
}

TEST(FootprintModels, DiscRejectsSegmentSamplesBelowOne)
{
  auto config = example_disc_config();
  config.segment_samples = 0;
  EXPECT_THROW(hf::DiscHullModel(projector(), config), std::invalid_argument);
}

TEST(FootprintModels, DiscRejectsBadRadiiAndUnknownLinks)
{
  auto negative = example_disc_config();
  negative.links[1].radius_m = -0.1;
  EXPECT_THROW(hf::DiscHullModel(projector(), negative), std::invalid_argument);
  auto nan = example_disc_config();
  nan.links[1].radius_m = std::nan("");
  EXPECT_THROW(hf::DiscHullModel(projector(), nan), std::invalid_argument);
  auto base = example_disc_config();
  base.base_links.insert("no_such_link");
  EXPECT_THROW(hf::DiscHullModel(projector(), base), std::invalid_argument);
  auto link = example_disc_config();
  link.links.push_back({"no_such_link", std::nullopt});
  EXPECT_THROW(hf::DiscHullModel(projector(), link), std::invalid_argument);
}

TEST(FootprintModels, DiscRejectsABrokenChain)
{
  // Out of order: wrist_1_link is not below wrist_2_link.
  auto swapped = example_disc_config();
  std::swap(swapped.links[3], swapped.links[4]);
  EXPECT_THROW(hf::DiscHullModel(projector(), swapped), std::invalid_argument);
  // A skipped link: the segment from shoulder_pan_link to forearm_link crosses two moving joints.
  auto skipped = example_disc_config();
  skipped.links.erase(skipped.links.begin() + 1);
  skipped.base_links.insert("upper_arm_link");
  EXPECT_THROW(hf::DiscHullModel(projector(), skipped), std::invalid_argument);
}

TEST(FootprintModels, DiscRejectsAPrismaticSegment)
{
  const std::string urdf =
    "<robot name=\"lift\"><link name=\"base_footprint\"/>"
    "<link name=\"base_link\"><collision><geometry><box size=\"0.6 0.4 0.2\"/></geometry></collision></link>"
    "<link name=\"column\"><collision><geometry><box size=\"0.1 0.1 1\"/></geometry></collision></link>"
    "<link name=\"carriage\"><collision><geometry><box size=\"0.2 0.2 0.2\"/></geometry></collision></link>"
    "<joint name=\"mount\" type=\"fixed\"><parent link=\"base_footprint\"/><child link=\"base_link\"/></joint>"
    "<joint name=\"turn\" type=\"continuous\"><parent link=\"base_link\"/><child link=\"column\"/>"
    "<axis xyz=\"0 0 1\"/></joint>"
    "<joint name=\"slide\" type=\"prismatic\"><parent link=\"column\"/><child link=\"carriage\"/>"
    "<axis xyz=\"1 0 0\"/><limit lower=\"0\" upper=\"1\" effort=\"1\" velocity=\"1\"/></joint></robot>";
  const auto lift = std::make_shared<const hf::FootprintProjector>(urdf, std::nullopt);
  hf::DiscModelConfig config;
  config.links = {{"column", std::nullopt}, {"carriage", std::nullopt}};
  config.base_links = {"base_link"};
  EXPECT_THROW(hf::DiscHullModel(lift, config), std::invalid_argument);
}

TEST(FootprintModels, DiscReportsUncoveredLinks)
{
  EXPECT_TRUE(hf::DiscHullModel(projector(), example_disc_config()).uncovered_links().empty());
  auto config = example_disc_config();
  config.base_links.erase("arm_mount_link");
  EXPECT_EQ(hf::DiscHullModel(projector(), config).uncovered_links(), std::vector<std::string>{"arm_mount_link"});
}
