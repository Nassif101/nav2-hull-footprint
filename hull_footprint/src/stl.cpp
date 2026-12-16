#include <cstdint>
#include <cstring>
#include <fstream>
#include <iterator>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "hull_footprint/robot_model.hpp"

namespace hull_footprint
{
std::vector<Eigen::Vector3d> read_stl_vertices(const std::string & path)
{
  std::ifstream stream(path, std::ios::binary);
  if (!stream) throw std::invalid_argument("Cannot read the STL file " + path);
  const std::string data((std::istreambuf_iterator<char>(stream)), std::istreambuf_iterator<char>());
  std::vector<Eigen::Vector3d> vertices;
  // Binary: an 80-byte header, a triangle count, then 50 bytes per triangle. An ASCII file can also start with
  // "solid", so the size decides.
  if (data.size() >= 84) {
    uint32_t count = 0;
    std::memcpy(&count, data.data() + 80, 4);
    if (data.size() == 84 + 50 * static_cast<size_t>(count)) {
      for (uint32_t t = 0; t < count; ++t) {
        for (int v = 0; v < 3; ++v) {
          float xyz[3];
          std::memcpy(xyz, data.data() + 84 + 50 * static_cast<size_t>(t) + 12 + 12 * v, 12);
          vertices.emplace_back(xyz[0], xyz[1], xyz[2]);
        }
      }
      return vertices;
    }
  }
  if (data.rfind("solid", 0) != 0) throw std::invalid_argument("Not an STL file: " + path);
  std::istringstream ascii(data);
  std::string word;
  while (ascii >> word) {
    if (word != "vertex") continue;
    double x, y, z;
    if (!(ascii >> x >> y >> z)) throw std::invalid_argument("Malformed vertex in the STL file " + path);
    vertices.emplace_back(x, y, z);
  }
  return vertices;
}
}  // namespace hull_footprint
