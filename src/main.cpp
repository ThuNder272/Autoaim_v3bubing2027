#include <opencv2/opencv.hpp>

#include <algorithm>
#include <cctype>
#include <exception>
#include <iostream>
#include <string>

#include "app/runtime.hpp"

namespace
{
std::string normalize_enemy_color_override(std::string raw_color)
{
  std::transform(
    raw_color.begin(), raw_color.end(), raw_color.begin(),
    [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  if (raw_color.empty()) {
    return raw_color;
  }
  if (raw_color == "red" || raw_color == "blue") {
    return raw_color;
  }
  throw std::invalid_argument("enemy color override must be 'red' or 'blue'");
}
}  // namespace

int main(int argc, char * argv[])
{
  const std::string keys =
    "{help h usage ? | | print help}"
    "{enemy-color | | override enemy color: red or blue}"
    "{@config-path | configs/default.yaml | path to yaml config}";

  cv::CommandLineParser cli(argc, argv, keys);
  const auto config_path = cli.get<std::string>("@config-path");
  const auto enemy_color_override =
    normalize_enemy_color_override(cli.get<std::string>("enemy-color"));
  if (cli.has("help") || config_path.empty()) {
    cli.printMessage();
    return 0;
  }

  try {
    if (!enemy_color_override.empty()) {
      std::cout << "[sf2_main] enemy color override=" << enemy_color_override << std::endl;
    }
    sf2::app::Runtime runtime(config_path, enemy_color_override);
    return runtime.run();
  } catch (const std::exception & e) {
    std::cerr << "[sf2_main] fatal error: " << e.what() << std::endl;
    return 1;
  }
}
