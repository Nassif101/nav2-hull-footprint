#pragma once
// The example robot of example/ (URDF, payload, arm joints, named poses) for the tests.
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "hull_footprint/footprint_model.hpp"
#include "hull_footprint/projection.hpp"

namespace hull_footprint::test
{
inline std::string read_file(const std::string & path)
{
  std::ifstream stream(path);
  std::stringstream buffer;
  buffer << stream.rdbuf();
  return buffer.str();
}

inline std::string example_json_path() { return std::string(HULL_FOOTPRINT_EXAMPLE_DIR) + "/example_robot.json"; }

inline const nlohmann::ordered_json & example_json()
{
  static const auto json = nlohmann::ordered_json::parse(read_file(example_json_path()));
  return json;
}

inline std::string example_urdf()
{
  return read_file(std::string(HULL_FOOTPRINT_EXAMPLE_DIR) + "/" + example_json().at("urdf").get<std::string>());
}

inline Payload example_payload()
{
  const auto & p = example_json().at("payload");
  const auto v = [](const nlohmann::ordered_json & a) {
    return Eigen::Vector3d(a.at(0).get<double>(), a.at(1).get<double>(), a.at(2).get<double>());
  };
  return {p.at("link").get<std::string>(), v(p.at("size")), v(p.at("center"))};
}

inline std::vector<std::string> example_arm_joints()
{
  return example_json().at("arm_joints").get<std::vector<std::string>>();
}

inline JointMap example_pose(const std::string & name)
{
  return example_json().at("poses").at(name).get<JointMap>();
}

inline std::vector<std::string> example_pose_names()
{
  std::vector<std::string> names;
  for (const auto & [name, joints] : example_json().at("poses").items()) names.push_back(name);
  return names;
}

inline DiscModelConfig example_disc_config()
{
  const auto & disc = example_json().at("disc");
  DiscModelConfig config;
  for (const auto & link : disc.at("links")) config.links.push_back({link.get<std::string>(), std::nullopt});
  config.disc_samples = disc.at("disc_samples").get<int>();
  config.segment_samples = disc.at("segment_samples").get<int>();
  for (const auto & link : disc.at("base_links")) config.base_links.insert(link.get<std::string>());
  return config;
}
}  // namespace hull_footprint::test
