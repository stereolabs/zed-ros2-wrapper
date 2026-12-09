// Copyright 2026 Stereolabs
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//      http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <ament_index_cpp/get_resource.hpp>
#include <class_loader/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/node_factory.hpp>

#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <sstream>
#include <string>

namespace
{
// Path of the library that registers `plugin` in the `rclcpp_components`
// index of the `zed_components` package, empty if not found
std::string componentLibrary(const std::string & plugin)
{
  std::string content;
  std::string base_path;
  if (!ament_index_cpp::get_resource(
      "rclcpp_components", "zed_components", content, &base_path))
  {
    return "";
  }
  std::istringstream lines(content);
  std::string line;
  while (std::getline(lines, line)) {
    const auto sep = line.find(';');
    if (sep == std::string::npos || line.substr(0, sep) != plugin) {
      continue;
    }
    std::filesystem::path lib = line.substr(sep + 1);
    if (lib.is_relative()) {
      lib = std::filesystem::path(base_path) / lib;
    }
    return lib.string();
  }
  return "";
}
}  // namespace

int main(int argc, char ** argv)
{
  // Disable stdout buffering for better logging visibility
  setvbuf(stdout, NULL, _IONBF, BUFSIZ);

  // Initialize ROS 2
  rclcpp::init(argc, argv);

  // Disable intra-process communication
  rclcpp::NodeOptions options;
  options.use_intra_process_comms(false);

  // Check for monocular mode argument
  bool monocular_mode = false;
  for (int i = 1; i < argc; ++i) {
    std::string mode_arg = argv[i];
    if (mode_arg == "--monocular") {
      monocular_mode = true;
      break;
    }
  }

  // Create the appropriate ZED camera node (monocular or stereo) through the
  // factory that `zed_components` registers, as a component container does.
  // The node must be allocated by the library that defines it: its class
  // members depend on the optional transports found when `zed_components` was
  // built (CUDA buffers, point cloud transport, NITROS), so an object created
  // here from the headers has another layout, and the constructor writes past
  // its end.
  const std::string plugin =
    monocular_mode ? "stereolabs::ZedCameraOne" : "stereolabs::ZedCamera";
  RCLCPP_INFO_STREAM(
    rclcpp::get_logger("zed_debug_proc"),
    "Debugging " << (monocular_mode ? "ZED Camera One (monocular)" : "ZED Camera (stereo)")
                 << " node...");

  const std::string library = componentLibrary(plugin);
  if (library.empty()) {
    RCLCPP_FATAL_STREAM(
      rclcpp::get_logger("zed_debug_proc"),
      "Component '" << plugin << "' not found in the 'zed_components' package. "
                    "Source the workspace where it is installed.");
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }

  // Declared before the node: the library must stay loaded until the node is destroyed
  std::unique_ptr<class_loader::ClassLoader> loader;
  rclcpp_components::NodeInstanceWrapper zed_component;
  try {
    loader = std::make_unique<class_loader::ClassLoader>(library);
    const auto factory = loader->createInstance<rclcpp_components::NodeFactory>(
      "rclcpp_components::NodeFactoryTemplate<" + plugin + ">");
    zed_component = factory->create_node_instance(options);
  } catch (const std::exception & e) {
    RCLCPP_FATAL_STREAM(
      rclcpp::get_logger("zed_debug_proc"),
      "Cannot create the '" << plugin << "' node from '" << library << "': " << e.what());
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }

  // Create single-threaded executor and spin the node
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(zed_component.get_node_base_interface());
  executor.spin();

  // Shutdown ROS 2
  rclcpp::shutdown();

  return EXIT_SUCCESS;
}
