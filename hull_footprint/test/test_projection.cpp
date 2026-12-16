#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "hull_footprint/projection.hpp"
#include "support.hpp"

namespace hf = hull_footprint;
using hf::test::example_payload;
using hf::test::example_pose;
using hf::test::example_pose_names;
using hf::test::example_urdf;

namespace
{
const hf::FootprintProjector & projector()
{
  static const hf::FootprintProjector instance(example_urdf(), example_payload());
  return instance;
}

hf::JointMap pose(const std::string & name) { return example_pose(name); }

size_t point_count(const std::vector<hf::Primitive> & primitives, int sides, bool payload)
{
  size_t count = 0;
  for (const auto & primitive : primitives) {
    if (!payload && primitive.is_payload) continue;
    count += primitive.shape == hf::Shape::Box ? 8 : 2 * sides;
  }
  return count;
}

std::string what_of(const std::function<void()> & action)
{
  try {
    action();
  } catch (const std::invalid_argument & error) {
    return error.what();
  }
  return "";
}
}  // namespace

TEST(Projection, DefaultOptionsMatchTheOneArgumentOverload)
{
  const auto joints = pose("home");
  const auto legacy = projector().projected_points(joints);
  const auto options = projector().projected_points(joints, hf::ProjectionOptions{});
  ASSERT_EQ(legacy.size(), options.size());
  for (size_t i = 0; i < legacy.size(); ++i) {
    EXPECT_EQ(legacy[i], options[i]);
  }
}

TEST(Projection, CylinderSidesSetThePointCount)
{
  const auto & primitives = projector().primitives();
  EXPECT_EQ(projector().projected_points(pose("home"), {16, {}, true}).size(), point_count(primitives, 16, true));
  EXPECT_EQ(projector().projected_points(pose("home"), {64, {}, true}).size(), point_count(primitives, 64, true));
}

TEST(Projection, LinkFilterWithoutPayloadKeepsOnlyThoseLinks)
{
  // The base box and wheels lie within x +/-0.44 m, y +/-0.365 m; the payload in home reaches y +/-0.60 m.
  const hf::ProjectionOptions base{64,
                                   {"base_link", "front_left_wheel_link", "front_right_wheel_link",
                                    "rear_left_wheel_link", "rear_right_wheel_link", "arm_mount_link"},
                                   false};
  const auto points = projector().projected_points(pose("home"), base);
  ASSERT_FALSE(points.empty());
  double x = 0.0, y = 0.0;
  for (const auto & p : points) {
    x = std::max(x, std::abs(p[0]));
    y = std::max(y, std::abs(p[1]));
  }
  EXPECT_NEAR(x, 0.440, 0.002);
  EXPECT_NEAR(y, 0.365, 0.002);
}

TEST(Projection, PayloadSwitchAddsThePayloadCorners)
{
  const auto with = projector().projected_points(pose("home"), {64, {}, true});
  const auto without = projector().projected_points(pose("home"), {64, {}, false});
  EXPECT_EQ(with.size(), without.size() + 8);
}

TEST(Projection, TopZOfHomeIsThePayloadTop)
{
  EXPECT_NEAR(projector().top_z(pose("home")), 1.565, 0.01);
}

TEST(Projection, TopZOfVerticalCarry)
{
  EXPECT_NEAR(projector().top_z(pose("vertical_carry")), 1.92, 0.01);
}

TEST(Projection, PayloadOrientation)
{
  EXPECT_GT(std::abs(projector().payload_pose(pose("home"))->linear()(2, 2)), 0.999);
  // carry keeps the payload level: wrist_2 = -(shoulder_lift + elbow).
  EXPECT_GT(std::abs(projector().payload_pose(pose("carry"))->linear()(2, 2)), 1.0 - 1e-6);
  EXPECT_LT(std::abs(projector().payload_pose(pose("vertical_carry"))->linear()(2, 2)), 1e-6);
}

TEST(Containment, UnitSquare)
{
  const hf::Polygon square = {{1, 1}, {1, -1}, {-1, -1}, {-1, 1}};
  const auto centre = hf::contains(square, {{0.0, 0.0}});
  EXPECT_TRUE(centre.inside);
  EXPECT_NEAR(centre.margin_m, 1.0, 1e-12);
  const auto outside = hf::contains(square, {{0.0, 0.0}, {1.5, 0.0}});
  EXPECT_FALSE(outside.inside);
  EXPECT_NEAR(outside.margin_m, -0.5, 1e-12);
}

TEST(Rpy, RoundTripsIncludingGimbalLock)
{
  const auto rebuild = [](const std::array<double, 3> & rpy) {
    return Eigen::Matrix3d((Eigen::AngleAxisd(rpy[2], Eigen::Vector3d::UnitZ()) *
                            Eigen::AngleAxisd(rpy[1], Eigen::Vector3d::UnitY()) *
                            Eigen::AngleAxisd(rpy[0], Eigen::Vector3d::UnitX())).toRotationMatrix());
  };
  for (const auto & input : std::vector<std::array<double, 3>>{
         {0.3, -0.4, 1.2}, {0.2, M_PI / 2, -0.7}, {-1.1, -M_PI / 2, 0.4}}) {
    const Eigen::Matrix3d rotation = rebuild(input);
    EXPECT_TRUE(rebuild(hf::rpy_of(rotation)).isApprox(rotation, 1e-9));
  }
  const Eigen::Matrix3d payload = projector().payload_pose(pose("vertical_carry"))->linear();
  EXPECT_TRUE(rebuild(hf::rpy_of(payload)).isApprox(payload, 1e-9));
}

TEST(Projection, UnknownBaseFrameThrows)
{
  const auto what = what_of([] { hf::FootprintProjector(example_urdf(), example_payload(), "no_such_link"); });
  EXPECT_NE(what.find("no_such_link"), std::string::npos) << what;
}

TEST(Projection, BaseFrameIsAnyLink)
{
  const hf::FootprintProjector shifted(example_urdf(), example_payload(), "arm_mount_link");
  EXPECT_EQ(shifted.base_frame(), "arm_mount_link");
  for (const auto & name : example_pose_names()) {
    const auto q = pose(name);
    const Eigen::Isometry3d expected =
      projector().link_pose("arm_mount_link", q).inverse() * projector().link_pose("tool0", q);
    EXPECT_TRUE(shifted.link_pose("tool0", q).isApprox(expected, 1e-12)) << name;
  }
}

TEST(Projection, UnknownPayloadLinkThrows)
{
  auto payload = example_payload();
  payload.link = "no_such_link";
  const auto what = what_of([&] { hf::FootprintProjector(example_urdf(), payload); });
  EXPECT_NE(what.find("no_such_link"), std::string::npos) << what;
}

TEST(Projection, WithoutPayload)
{
  const hf::FootprintProjector bare(example_urdf(), std::nullopt);
  for (const auto & primitive : bare.primitives()) EXPECT_FALSE(primitive.is_payload);
  EXPECT_FALSE(bare.payload().has_value());
  for (const auto & name : example_pose_names()) {
    const auto q = pose(name);
    EXPECT_FALSE(bare.payload_pose(q).has_value());
    EXPECT_EQ(bare.projected_points(q).size() + 8, projector().projected_points(q).size()) << name;
  }
}

TEST(Projection, PrismaticJointTranslates)
{
  const std::string urdf =
    "<robot name=\"lift\"><link name=\"base_footprint\"/>"
    "<link name=\"carriage\"><collision><geometry><box size=\"0.2 0.2 0.2\"/></geometry></collision></link>"
    "<joint name=\"slide\" type=\"prismatic\"><parent link=\"base_footprint\"/><child link=\"carriage\"/>"
    "<origin xyz=\"0.5 0 0\" rpy=\"0 0 1.5707963267948966\"/><axis xyz=\"1 0 0\"/>"
    "<limit lower=\"0\" upper=\"1\" effort=\"1\" velocity=\"1\"/></joint></robot>";
  const hf::FootprintProjector lift(urdf, std::nullopt);
  // The axis is in the joint frame, turned 90 degrees: the carriage moves along the parent's y.
  EXPECT_TRUE(lift.link_pose("carriage", {}).translation().isApprox(Eigen::Vector3d(0.5, 0.0, 0.0), 1e-12));
  EXPECT_TRUE(lift.link_pose("carriage", {{"slide", 0.3}}).translation().isApprox(Eigen::Vector3d(0.5, 0.3, 0.0), 1e-9));
}

TEST(Projection, BaseFrameBelowTheRoot)
{
  // Rooted at base_link, with base_footprint below it (turned and offset): base_link and the wheel are not below
  // the base frame.
  const std::string urdf =
    "<robot name=\"rooted\">"
    "<link name=\"base_link\"><collision><geometry><box size=\"0.6 0.4 0.2\"/></geometry></collision></link>"
    "<link name=\"base_footprint\"/>"
    "<link name=\"wheel\"><collision><origin xyz=\"0 0 0\" rpy=\"1.5707963267948966 0 0\"/>"
    "<geometry><cylinder radius=\"0.1\" length=\"0.05\"/></geometry></collision></link>"
    "<joint name=\"footprint\" type=\"fixed\"><parent link=\"base_link\"/><child link=\"base_footprint\"/>"
    "<origin xyz=\"0.05 -0.02 -0.15\" rpy=\"0 0 0.3\"/></joint>"
    "<joint name=\"wheel_joint\" type=\"continuous\"><parent link=\"base_link\"/><child link=\"wheel\"/>"
    "<origin xyz=\"0.2 0.25 -0.05\" rpy=\"0 0 0\"/><axis xyz=\"0 1 0\"/></joint></robot>";
  const hf::FootprintProjector rooted(urdf, std::nullopt, "base_link");
  const hf::FootprintProjector footprint(urdf, std::nullopt, "base_footprint");
  const hf::JointMap q{{"wheel_joint", 0.7}};
  const Eigen::Isometry3d base_to_footprint = rooted.link_pose("base_footprint", q);
  EXPECT_TRUE(footprint.link_pose("wheel", q).isApprox(base_to_footprint.inverse() * rooted.link_pose("wheel", q), 1e-12));
  EXPECT_TRUE(footprint.link_pose("base_link", q).isApprox(base_to_footprint.inverse(), 1e-12));
  // The projected points are the base_link points in the base_footprint frame (x, y of the 3D points).
  const auto points = footprint.projected_points(q, {16, {}, true});
  const auto reference = rooted.projected_points(q, {16, {}, true});
  ASSERT_EQ(points.size(), reference.size());
  ASSERT_FALSE(points.empty());
  // A pure yaw between the frames keeps z out of x, y: a point maps by the planar transform.
  const double c = std::cos(0.3), s = std::sin(0.3);
  for (size_t i = 0; i < points.size(); ++i) {
    const double dx = reference[i][0] - 0.05, dy = reference[i][1] + 0.02;
    EXPECT_NEAR(points[i][0], c * dx + s * dy, 1e-9) << i;
    EXPECT_NEAR(points[i][1], -s * dx + c * dy, 1e-9) << i;
  }
}
