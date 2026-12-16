#include <gtest/gtest.h>

#include <unistd.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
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

// A file name of this test process in the temp directory.
std::string temp_path(const std::string & name)
{
  return (std::filesystem::temp_directory_path() /
          ("hull_footprint_" + std::to_string(::getpid()) + "_" + name)).string();
}

// Normals are non-zero so a reader that does not skip them reads wrong vertices.
std::string write_binary_stl(const std::string & name, const std::string & header_text = "",
                             size_t trailing_bytes = 0)
{
  const auto path = temp_path(name);
  std::ofstream out(path, std::ios::binary);
  char header[80] = {};
  std::memcpy(header, header_text.data(), std::min<size_t>(header_text.size(), 80));
  out.write(header, 80);
  const uint32_t count = kTetrahedron.size();
  out.write(reinterpret_cast<const char *>(&count), 4);
  for (const auto & triangle : kTetrahedron) {
    const float normal[3] = {9, 9, 9};
    out.write(reinterpret_cast<const char *>(normal), 12);
    for (const auto & v : triangle) out.write(reinterpret_cast<const char *>(v.data()), 12);
    const uint16_t attribute = 0;
    out.write(reinterpret_cast<const char *>(&attribute), 2);
  }
  for (size_t i = 0; i < trailing_bytes; ++i) out.put('\0');
  EXPECT_TRUE(out.good()) << path;
  return path;
}

std::string write_ascii_stl(const std::string & name)
{
  const auto path = temp_path(name);
  std::ofstream out(path);
  out << "solid tetrahedron\n";
  for (const auto & triangle : kTetrahedron) {
    out << "  facet normal 9 9 9\n    outer loop\n";
    for (const auto & v : triangle) out << "      vertex " << v.x() << " " << v.y() << " " << v.z() << "\n";
    out << "    endloop\n  endfacet\n";
  }
  out << "endsolid tetrahedron\n";
  EXPECT_TRUE(out.good()) << path;
  return path;
}

std::string one_link_urdf(const std::string & geometry, const std::string & origin = "xyz=\"0 0 0\" rpy=\"0 0 0\"")
{
  return "<robot name=\"r\"><link name=\"body\"><collision><origin " + origin + "/><geometry>" + geometry +
         "</geometry></collision></link></robot>";
}

// The collision frame is turned by 90 degrees about z and offset; the scale is not uniform.
std::string mesh_urdf(const std::string & uri)
{
  return one_link_urdf("<mesh filename=\"" + uri + "\" scale=\"0.5 1 2\"/>",
                       "xyz=\"0.1 0.2 0.3\" rpy=\"0 0 1.5707963267948966\"");
}

// Scaled vertices span [0, 0.5] x [0, 2] x [0, 6]: centre (0.25, 1, 3), half extents (0.25, 1, 3) in the collision
// frame; in the link frame the centre is (0.1, 0.2, 0.3) + Rz(90 deg) (0.25, 1, 3) = (-0.9, 0.45, 3.3).
void expect_tetrahedron_box(const std::vector<hf::Primitive> & primitives)
{
  ASSERT_EQ(primitives.size(), 1u);
  EXPECT_EQ(primitives[0].link, "body");
  EXPECT_EQ(primitives[0].shape, hf::Shape::Box);
  EXPECT_TRUE(primitives[0].pose.translation().isApprox(Eigen::Vector3d(-0.9, 0.45, 3.3), 1e-6))
    << primitives[0].pose.translation().transpose();
  EXPECT_TRUE(primitives[0].pose.linear().isApprox(
    Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitZ()).toRotationMatrix(), 1e-9));
  EXPECT_TRUE(primitives[0].dims.isApprox(Eigen::Vector3d(0.25, 1.0, 3.0), 1e-6)) << primitives[0].dims.transpose();
}

void expect_tetrahedron_vertices(const std::vector<Eigen::Vector3d> & vertices)
{
  ASSERT_EQ(vertices.size(), 12u);  // three per triangle, not deduplicated
  for (size_t t = 0; t < kTetrahedron.size(); ++t) {
    for (size_t v = 0; v < 3; ++v) {
      EXPECT_TRUE(vertices[3 * t + v].isApprox(kTetrahedron[t][v].cast<double>(), 1e-12) ||
                  (vertices[3 * t + v].isZero() && kTetrahedron[t][v].isZero()))
        << "triangle " << t << " vertex " << v;
    }
  }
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

TEST(RobotModel, MeshReadErrorsNameTheLinkAndUri)
{
  const auto missing = what_of([] { hf::load_primitives(mesh_urdf("file:///no/such/mesh.stl"), std::nullopt); });
  EXPECT_NE(missing.find("body"), std::string::npos) << missing;
  EXPECT_NE(missing.find("file:///no/such/mesh.stl"), std::string::npos) << missing;
  const hf::MeshResolver failing = [](const std::string &) -> std::string { throw std::runtime_error("no package"); };
  const auto resolver = what_of([&] { hf::load_primitives(mesh_urdf("package://pkg/m.stl"), std::nullopt, failing); });
  EXPECT_NE(resolver.find("body"), std::string::npos) << resolver;
  EXPECT_NE(resolver.find("no package"), std::string::npos) << resolver;
}

TEST(RobotModel, ReadsStlVertices)
{
  expect_tetrahedron_vertices(hf::read_stl_vertices(write_binary_stl("vertices.stl")));
  expect_tetrahedron_vertices(hf::read_stl_vertices(write_ascii_stl("vertices_ascii.stl")));
}

TEST(RobotModel, BinaryStlWhoseHeaderStartsWithSolid)
{
  expect_tetrahedron_vertices(hf::read_stl_vertices(write_binary_stl("solid_header.stl", "solid exported")));
}

TEST(RobotModel, BinaryStlWithTrailingBytes)
{
  expect_tetrahedron_vertices(hf::read_stl_vertices(write_binary_stl("trailing.stl", "", 7)));
}
