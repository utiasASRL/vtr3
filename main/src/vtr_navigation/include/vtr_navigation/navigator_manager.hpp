// Copyright 2025, Autonomous Space Robotics Lab (ASRL)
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
 * \file navigator_manager.hpp
 * \brief Lifecycle wrapper that loads and unloads the navigator with a chosen pose graph.
 */
#pragma once

#include <memory>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

#include "vtr_navigation/navigator.hpp"

namespace vtr {
namespace navigation {

/**
 * \brief Runs the navigator as a lifecycle node so the pose graph can be chosen,
 * and changed, without restarting the process.
 *
 *  - configure:  create the `navigator` node and the Navigator for `data_dir`
 *                (a new graph there if `start_new_graph`), logging into that folder
 *  - activate:   accept sensor data
 *  - deactivate: drop sensor data
 *  - cleanup:    destroy the Navigator, which saves the graph, and its node
 *
 * The `navigator` node is created fresh on every configure, so its parameters are
 * declared anew and its topics and services keep their usual names. It spins on its
 * own executor; cleanup stops that executor first, so no callback is still running
 * when the Navigator is destroyed.
 *
 * If `data_dir` is set when the process starts, the manager configures and
 * activates itself, as the navigator always did. The `status` parameter describes
 * the last transition, for the GUI.
 *
 * If the previous process died (see crash_report.hpp), the `last_error*` parameters
 * say why and on which graph, and the manager waits to be told what to load instead
 * of loading `data_dir` again, which could crash it the same way. They are cleared by
 * the next successful load, or by setting `last_error` to "".
 */
class NavigatorManager : public rclcpp_lifecycle::LifecycleNode {
 public:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  explicit NavigatorManager(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  ~NavigatorManager() override;

  /** \brief Destroy the navigator if one is loaded; call before rclcpp::shutdown. */
  void unload();

 protected:
  CallbackReturn on_configure(const rclcpp_lifecycle::State&) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State&) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State&) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State&) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State&) override;
  CallbackReturn on_error(const rclcpp_lifecycle::State&) override;

 private:
  void setStatus(const std::string& status);
  void configureLogs(const std::string& data_dir);
  void clearLastError();

  rclcpp::Node::SharedPtr nav_node_;
  std::unique_ptr<Navigator> navigator_;
  std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> nav_executor_;
  std::thread nav_thread_;
  rclcpp::TimerBase::SharedPtr autostart_timer_;
};

}  // namespace navigation
}  // namespace vtr
