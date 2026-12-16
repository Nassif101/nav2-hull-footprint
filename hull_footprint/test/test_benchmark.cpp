#include <gtest/gtest.h>

#include <string>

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
    }
  }
  ASSERT_EQ(result.at("disc_to_collision_area").size(), poses.size());
  for (const auto & pose : poses) {
    // The disc hull encloses the collision hull.
    EXPECT_GE(result.at("disc_to_collision_area").at(pose).get<double>(), 1.0 - 1e-9) << pose;
  }
}
