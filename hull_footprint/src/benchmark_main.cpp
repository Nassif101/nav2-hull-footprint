// hull_footprint_benchmark --config FILE [--evaluations N] [--output FILE]
// Times the collision and disc models over the configuration's named poses; JSON to stdout without --output.
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

#include "hull_footprint/benchmark.hpp"

int main(int argc, char ** argv)
{
  const auto usage = [] {
    std::cerr << "usage: hull_footprint_benchmark --config FILE [--evaluations N] [--output FILE]\n";
    return 2;
  };
  int evaluations = 5000;
  std::string config, output;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--config" && i + 1 < argc) {
      config = argv[++i];
    } else if (arg == "--evaluations" && i + 1 < argc) {
      const std::string value = argv[++i];
      size_t used = 0;
      try {
        evaluations = std::stoi(value, &used);
      } catch (const std::exception &) {
        return usage();
      }
      if (used != value.size() || evaluations < 1) return usage();
    } else if (arg == "--output" && i + 1 < argc) {
      output = argv[++i];
    } else {
      return usage();
    }
  }
  if (config.empty()) return usage();
  try {
    const auto result = hull_footprint::run_benchmark(config, evaluations);
    if (output.empty()) {
      std::cout << result.dump(2) << "\n";
    } else {
      std::ofstream file(output);
      file << result.dump(2) << "\n";
      if (!file) {
        std::cerr << "Cannot write " << output << "\n";
        return 1;
      }
    }
  } catch (const std::exception & error) {
    std::cerr << error.what() << "\n";
    return 1;
  }
  return 0;
}
