// Loads a robot's collision primitives through the installed library: consumer <robot.urdf>
#include <fstream>
#include <iostream>
#include <sstream>

#include "hull_footprint/robot_model.hpp"

int main(int argc, char ** argv)
{
  if (argc != 2) {
    std::cerr << "usage: consumer <robot.urdf>\n";
    return 2;
  }
  std::ifstream file(argv[1]);
  std::stringstream text;
  text << file.rdbuf();
  const auto primitives = hull_footprint::load_primitives(text.str(), std::nullopt);
  std::cout << primitives.size() << " primitives\n";
  return primitives.empty() ? 1 : 0;
}
