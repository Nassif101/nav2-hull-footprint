// hull_footprint_benchmark --config FILE [--evaluations N] [--output FILE]
// Times the collision and disc models over the configuration's named poses; JSON to stdout without --output.
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

#include "hull_footprint/benchmark.hpp"

int main(int argc, char ** argv)
{
  int evaluations = 5000;
  std::string config, output;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--config" && i + 1 < argc) {
      config = argv[++i];
    } else if (arg == "--evaluations" && i + 1 < argc) {
      evaluations = std::stoi(argv[++i]);
    } else if (arg == "--output" && i + 1 < argc) {
      output = argv[++i];
    } else {
      config.clear();
      break;
    }
  }
  if (config.empty()) {
    std::cerr << "usage: hull_footprint_benchmark --config FILE [--evaluations N] [--output FILE]\n";
    return 2;
  }
  try {
    const auto result = hull_footprint::run_benchmark(config, evaluations);
    if (output.empty()) {
      std::cout << result.dump(2) << "\n";
    } else {
      std::ofstream(output) << result.dump(2) << "\n";
    }
  } catch (const std::exception & error) {
    std::cerr << error.what() << "\n";
    return 1;
  }
  return 0;
}
