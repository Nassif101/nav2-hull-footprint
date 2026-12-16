#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <stdexcept>
#include <string>
#include <vector>

#include "hull_footprint/robot_model.hpp"

namespace hf = hull_footprint;

namespace
{
// A tetrahedron with vertices (0,0,0), (1,0,0), (0,2,0), (0,0,3).
const std::vector<std::array<Eigen::Vector3f, 3>> kTetrahedron = {
  {{{0, 0, 0}, {1, 0, 0}, {0, 2, 0}}},
  {{{0, 0, 0}, {0, 2, 0}, {0, 0, 3}}},
  {{{0, 0, 0}, {0, 0, 3}, {1, 0, 0}}},
  {{{1, 0, 0}, {0, 0, 3}, {0, 2, 0}}}};

std::string temp_path(const std::string & name)
{
  return (std::filesystem::temp_directory_path() / ("hull_footprint_" + name)).string();
}

std::string write_binary_stl(const std::string & name)
{
  const auto path = temp_path(name);
  std::ofstream out(path, std::ios::binary);
  const char header[80] = {};
  out.write(header, 80);
  const uint32_t count = kTetrahedron.size();
  out.write(reinterpret_cast<const char *>(&count), 4);
  for (const auto & triangle : kTetrahedron) {
    const float normal[3] = {0, 0, 0};
    out.write(reinterpret_cast<const char *>(normal), 12);
    for (const auto & v : triangle) out.write(reinterpret_cast<const char *>(v.data()), 12);
    const uint16_t attribute = 0;
    out.write(reinterpret_cast<const char *>(&attribute), 2);
  }
  return path;
}

std::string write_ascii_stl(const std::string & name)
{
  const auto path = temp_path(name);
  std::ofstream out(path);
  out << "solid tetrahedron\n";
  for (const auto & triangle : kTetrahedron) {
    out << "  facet normal 0 0 0\n    outer loop\n";
    for (const auto & v : triangle) out << "      vertex " << v.x() << " " << v.y() << " " << v.z() << "\n";
    out << "    endloop\n  endfacet\n";
  }
  out << "endsolid tetrahedron\n";
  return path;
}

std::string one_link_urdf(const std::string & geometry)
{
  return "<robot name=\"r\"><link name=\"body\"><collision><origin xyz=\"0 0 0\" rpy=\"0 0 0\"/><geometry>" +
         geometry + "</geometry></collision></link></robot>";
}

std::string mesh_urdf(const std::string & uri)
{
  return one_link_urdf("<mesh filename=\"" + uri + "\" scale=\"0.5 0.5 0.5\"/>");
}

void expect_tetrahedron_box(const std::vector<hf::Primitive> & primitives)
{
  ASSERT_EQ(primitives.size(), 1u);
  EXPECT_EQ(primitives[0].link, "body");
  EXPECT_EQ(primitives[0].shape, hf::Shape::Box);
  EXPECT_TRUE(primitives[0].pose.translation().isApprox(Eigen::Vector3d(0.25, 0.5, 0.75), 1e-6));
  EXPECT_TRUE(primitives[0].dims.isApprox(Eigen::Vector3d(0.25, 0.5, 0.75), 1e-6));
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

TEST(RobotModel, SphereBecomesItsCube)
{
  const auto primitives = hf::load_primitives(one_link_urdf("<sphere radius=\"0.1\"/>"), std::nullopt);
  ASSERT_EQ(primitives.size(), 1u);
  EXPECT_EQ(primitives[0].shape, hf::Shape::Box);
  EXPECT_TRUE(primitives[0].dims.isApprox(Eigen::Vector3d(0.1, 0.1, 0.1), 1e-12));
}

TEST(RobotModel, StlMeshBecomesItsBoundingBox)
{
  expect_tetrahedron_box(hf::load_primitives(mesh_urdf("file://" + write_binary_stl("binary.stl")), std::nullopt));
  expect_tetrahedron_box(hf::load_primitives(mesh_urdf("file://" + write_ascii_stl("ascii.stl")), std::nullopt));
}

TEST(RobotModel, PackageUriUsesTheResolver)
{
  const auto path = write_binary_stl("package.stl");
  std::vector<std::string> asked;
  const hf::MeshResolver resolver = [&](const std::string & uri) {
    asked.push_back(uri);
    return path;
  };
  expect_tetrahedron_box(hf::load_primitives(mesh_urdf("package://pkg/m.stl"), std::nullopt, resolver));
  EXPECT_EQ(asked, std::vector<std::string>{"package://pkg/m.stl"});
  const auto what = what_of([] { hf::load_primitives(mesh_urdf("package://pkg/m.stl"), std::nullopt); });
  EXPECT_NE(what.find("package://pkg/m.stl"), std::string::npos) << what;
}

TEST(RobotModel, NonStlMeshThrowsNamingTheLink)
{
  const auto what = what_of([] { hf::load_primitives(mesh_urdf("file:///x.dae"), std::nullopt); });
  EXPECT_NE(what.find("body"), std::string::npos) << what;
  EXPECT_NE(what.find("STL"), std::string::npos) << what;
}

TEST(RobotModel, ReadsStlVertices)
{
  const auto vertices = hf::read_stl_vertices(write_binary_stl("vertices.stl"));
  EXPECT_EQ(vertices.size(), 12u);  // three per triangle, not deduplicated
}
