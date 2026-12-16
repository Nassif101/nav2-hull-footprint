#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>

#include <unistd.h>

#include "hull_footprint/footprint_model.hpp"

#include "hull_footprint/benchmark.hpp"
#include "support.hpp"

namespace hf = hull_footprint;

TEST(Benchmark, CoversEveryModelAndPose)
{
  const auto result = hf::run_benchmark(hf::test::example_json_path(), 5);
  const auto poses = hf::test::example_pose_names();
  for (const auto * model : {"collision", "disc"}) {
    ASSERT_TRUE(result.contains(model)) << model;
    EXPECT_EQ(result.at(model).size(), poses.size()) << model;
    for (const auto & pose : poses) {
      const auto & entry = result.at(model).at(pose);
      EXPECT_GE(entry.at("vertices").get<int>(), 3) << model << " " << pose;
      EXPECT_GT(entry.at("mean_us").get<double>(), 0.0) << model << " " << pose;
      EXPECT_GT(entry.at("area_m2").get<double>(), 0.0) << model << " " << pose;
      const double min = entry.at("min_us").get<double>(), max = entry.at("max_us").get<double>();
      EXPECT_LE(min, entry.at("mean_us").get<double>()) << model << " " << pose;
      EXPECT_LE(entry.at("mean_us").get<double>(), max) << model << " " << pose;
      EXPECT_LE(min, entry.at("p99_us").get<double>()) << model << " " << pose;
      EXPECT_LE(entry.at("p99_us").get<double>(), max) << model << " " << pose;
      EXPECT_GE(entry.at("points").get<int>(), entry.at("vertices").get<int>()) << model << " " << pose;
    }
  }
  ASSERT_EQ(result.at("disc_to_collision_area").size(), poses.size());
  for (const auto & pose : poses) {
    // The disc hull encloses the collision hull.
    EXPECT_GE(result.at("disc_to_collision_area").at(pose).get<double>(), 1.0 - 1e-9) << pose;
  }
}

namespace
{
std::string write_config(const std::string & name, const nlohmann::ordered_json & config)
{
  const auto path = (std::filesystem::temp_directory_path() /
                     ("hull_footprint_" + std::to_string(::getpid()) + "_" + name)).string();
  std::ofstream(path) << config.dump(2);
  return path;
}

nlohmann::ordered_json example_config()
{
  auto config = hf::test::example_json();
  config["urdf"] = std::string(HULL_FOOTPRINT_EXAMPLE_DIR) + "/example_robot.urdf";
  return config;
}
}  // namespace

TEST(Benchmark, ReadsEveryConfigValue)
{
  auto config = example_config();
  config["padding_m"] = 0.05;
  config["padding_method"] = "centroid";
  config["collision"]["cylinder_sides"] = 8;
  config["disc"]["segment_samples"] = 2;
  config["disc"]["radii_m"] = {0.2, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  const auto result = hf::run_benchmark(write_config("custom.json", config), 1);
  EXPECT_DOUBLE_EQ(result.at("padding_m").get<double>(), 0.05);

  const auto projector = std::make_shared<const hf::FootprintProjector>(hf::test::example_urdf(), hf::test::example_payload());
  const hf::CollisionHullModel collision(projector, 8);
  auto disc_config = hf::test::example_disc_config();
  disc_config.segment_samples = 2;
  disc_config.links[0].radius_m = 0.2;
  const hf::DiscHullModel disc(projector, disc_config);
  const auto q = hf::test::example_pose("home");
  EXPECT_EQ(result.at("collision").at("home").at("points").get<size_t>(), collision.points(q).size());
  EXPECT_EQ(result.at("disc").at("home").at("points").get<size_t>(), disc.points(q).size());
  EXPECT_NEAR(result.at("disc").at("home").at("area_m2").get<double>(),
              hf::area(disc.footprint(q, 0.05, hf::Padding::CentroidPush)), 1e-12);
}

TEST(Benchmark, WithoutPayloadOrCollisionSection)
{
  auto config = example_config();
  config["payload"] = nullptr;
  config.erase("collision");
  const auto result = hf::run_benchmark(write_config("bare.json", config), 1);
  const auto projector = std::make_shared<const hf::FootprintProjector>(hf::test::example_urdf(), std::nullopt);
  const auto q = hf::test::example_pose("home");
  EXPECT_EQ(result.at("collision").at("home").at("points").get<size_t>(),
            hf::CollisionHullModel(projector, 16).points(q).size());
}

TEST(Benchmark, MalformedConfigThrowsInvalidArgument)
{
  auto config = example_config();
  config.erase("poses");
  EXPECT_THROW(hf::run_benchmark(write_config("malformed.json", config), 1), std::invalid_argument);
  EXPECT_THROW(hf::run_benchmark("/no/such/config.json", 1), std::invalid_argument);
}
