#include "hull_footprint/benchmark.hpp"

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <numeric>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <vector>

#include "hull_footprint/footprint_model.hpp"

namespace hull_footprint
{
namespace
{
using Clock = std::chrono::steady_clock;
using Json = nlohmann::ordered_json;

std::string read_file(const std::string & path)
{
  std::ifstream stream(path);
  if (!stream) throw std::invalid_argument("Cannot read " + path);
  std::stringstream buffer;
  buffer << stream.rdbuf();
  return buffer.str();
}

Eigen::Vector3d vector3(const Json & values)
{
  return {values.at(0).get<double>(), values.at(1).get<double>(), values.at(2).get<double>()};
}

std::optional<Payload> payload_of(const Json & config)
{
  if (!config.contains("payload") || config.at("payload").is_null()) return std::nullopt;
  const auto & p = config.at("payload");
  return Payload{p.at("link").get<std::string>(), vector3(p.at("size")), vector3(p.at("center"))};
}

DiscModelConfig disc_of(const Json & disc)
{
  DiscModelConfig config;
  const auto & links = disc.at("links");
  const auto radii = disc.value("radii_m", std::vector<double>{});
  if (!radii.empty() && radii.size() != links.size()) {
    throw std::invalid_argument("disc.radii_m needs one value per disc link (or none)");
  }
  for (size_t i = 0; i < links.size(); ++i) {
    std::optional<double> radius;
    if (!radii.empty() && radii[i] > 0.0) radius = radii[i];  // <= 0: computed from the URDF
    config.links.push_back({links[i].get<std::string>(), radius});
  }
  config.disc_samples = disc.value("disc_samples", 16);
  config.segment_samples = disc.value("segment_samples", 3);
  for (const auto & link : disc.at("base_links")) config.base_links.insert(link.get<std::string>());
  return config;
}
}  // namespace

nlohmann::ordered_json run_benchmark(const std::string & config_path, int evaluations)
{
  if (evaluations < 1) throw std::invalid_argument("evaluations must be at least 1");
  Json config;
  try {
    config = Json::parse(read_file(config_path));
    const auto urdf_path = std::filesystem::path(config_path).parent_path() / config.at("urdf").get<std::string>();
    const auto projector = std::make_shared<const FootprintProjector>(
      read_file(urdf_path.string()), payload_of(config), config.value("base_frame", std::string("base_footprint")));
    const double padding = config.value("padding_m", 0.02);
    const auto method = config.value("padding_method", std::string("exact"));
    if (method != "exact" && method != "centroid") throw std::invalid_argument("padding_method must be exact or centroid");
    const Padding padding_kind = method == "centroid" ? Padding::CentroidPush : Padding::ExactOffset;
    const auto collision = config.value("collision", Json::object());
    const std::map<std::string, std::shared_ptr<const FootprintModel>> models = {
      {"collision", std::make_shared<const CollisionHullModel>(
                      projector, collision.value("cylinder_sides", 16))},
      {"disc", std::make_shared<const DiscHullModel>(projector, disc_of(config.at("disc")))}};

    Json out;
    std::map<std::string, std::map<std::string, double>> areas;
    for (const std::string model_name : {"collision", "disc"}) {
      const auto & model = models.at(model_name);
      for (const auto & [pose_name, values] : config.at("poses").items()) {
        const auto joints = values.get<JointMap>();
        std::vector<double> times_us;
        Polygon footprint;
        for (int k = 0; k < evaluations; ++k) {
          const auto start = Clock::now();
          footprint = model->footprint(joints, padding, padding_kind);
          times_us.push_back(std::chrono::duration<double, std::micro>(Clock::now() - start).count());
        }
        std::sort(times_us.begin(), times_us.end());
        const double mean = std::accumulate(times_us.begin(), times_us.end(), 0.0) / times_us.size();
        const size_t p99 = std::min(times_us.size() - 1, static_cast<size_t>(0.99 * times_us.size()));
        areas[model_name][pose_name] = area(footprint);
        out[model_name][pose_name] = {{"mean_us", mean}, {"min_us", times_us.front()}, {"max_us", times_us.back()},
                                      {"p99_us", times_us[p99]}, {"points", model->points(joints).size()},
                                      {"vertices", footprint.size()}, {"area_m2", areas[model_name][pose_name]}};
      }
    }
    for (const auto & [pose_name, collision_area] : areas["collision"]) {
      out["disc_to_collision_area"][pose_name] = areas["disc"][pose_name] / collision_area;
    }
    out["evaluations"] = evaluations;
    out["padding_m"] = padding;
    out["padding_method"] = method;
    return out;
  } catch (const nlohmann::json::exception & error) {
    throw std::invalid_argument("Malformed benchmark configuration " + config_path + ": " + error.what());
  }
}
}  // namespace hull_footprint
