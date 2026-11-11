// Copyright 2021, Autonomous Space Robotics Lab (ASRL)
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

/**
 * \file main.cpp
 * \author Yuchen Wu, Autonomous Space Robotics Lab (ASRL)
 */
#include "rclcpp/rclcpp.hpp"

#include "vtr_navigation/navigator_manager.hpp"

using namespace vtr::navigation;

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  // disable eigen multi-threading
  Eigen::setNbThreads(1);

  /// The manager loads the navigator with a pose graph on configure (straight away
  /// if data_dir is given at launch) and unloads it on cleanup; the navigator
  /// spins on its own executor inside the manager.
  auto manager = std::make_shared<NavigatorManager>();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(manager->get_node_base_interface());
  executor.spin();

  manager->unload();
  rclcpp::shutdown();
  return 0;
}
