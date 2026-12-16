#pragma once
// Collision primitives of the robot (every URDF collision geometry) and the rigidly attached payload box; no ROS
// graph.
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <urdf_model/model.h>

namespace hull_footprint
{
enum class Shape { Box, Cylinder };

// Box: dims = half extents (x, y, z). Cylinder: dims = (radius, half length, unused) along the primitive's local z.
struct Primitive
{
  std::string link;
  Eigen::Isometry3d pose;  // link -> primitive
  Shape shape;
  Eigen::Vector3d dims;
  bool is_payload = false;
};

// Rigid payload box: full size and centre in `link` coordinates.
struct Payload
{
  std::string link;
  Eigen::Vector3d size;
  Eigen::Vector3d center;
};

// A mesh URI of the URDF (package://, or another scheme the caller knows) to a local file path. file:// URIs and
// plain paths are read directly.
using MeshResolver = std::function<std::string(const std::string & uri)>;

// Collision primitives of every link in the URDF, plus the payload box if given (last, with is_payload set).
// Boxes and cylinders are kept; a sphere becomes its bounding cube and an STL mesh the axis-aligned bounding box of
// its scaled vertices in the collision frame, so every primitive encloses its geometry. Throws
// std::invalid_argument for a URDF that does not parse, a mesh that is not STL, or a mesh URI that cannot be
// resolved.
std::vector<Primitive> load_primitives(const std::string & urdf_text, const std::optional<Payload> & payload,
                                       const MeshResolver & resolver = {});
std::vector<Primitive> load_primitives(const urdf::ModelInterface & model, const std::optional<Payload> & payload,
                                       const MeshResolver & resolver = {});

// The vertices of a binary or ASCII STL file, three per triangle. Throws std::invalid_argument for a file that
// cannot be read or is not STL.
std::vector<Eigen::Vector3d> read_stl_vertices(const std::string & path);

// Points whose convex hull contains the primitive, in the primitive frame: box corners, or a circumscribed
// `cylinder_sides`-gon at both cylinder ends.
std::vector<Eigen::Vector3d> primitive_points(const Primitive & primitive, int cylinder_sides);
}  // namespace hull_footprint
