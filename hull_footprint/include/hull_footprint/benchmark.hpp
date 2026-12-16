#pragma once
// Update cost of the collision and disc models over a robot's named poses (the analogue of Sagar et al.'s
// Table II).
#include <string>

#include <nlohmann/json.hpp>

namespace hull_footprint
{
// `config_path`: a JSON file in the format of example/example_robot.json ("urdf" relative to the file). Times
// `evaluations` footprint updates per model and pose and returns
// {"collision"|"disc": {pose: {mean_us, min_us, max_us, p99_us, points, vertices, area_m2}},
//  "disc_to_collision_area": {pose: ratio}, "evaluations": N, "padding_m": padding, "padding_method": method}.
// Optional keys: "padding_method" (exact or centroid), "collision", "disc.radii_m" (<= 0: computed).
// Throws std::invalid_argument for an unreadable or malformed configuration.
nlohmann::ordered_json run_benchmark(const std::string & config_path, int evaluations);
}  // namespace hull_footprint
