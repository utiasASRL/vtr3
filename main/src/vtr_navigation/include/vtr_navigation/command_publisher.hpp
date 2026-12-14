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
 * \file command_publisher.hpp
 * \author Yuchen Wu, Autonomous Space Robotics Lab (ASRL)
 */
#pragma once

#include <atomic>

#include "rclcpp/rclcpp.hpp"

#include "geometry_msgs/msg/twist.hpp"

#include "vtr_path_planning/base_path_planner.hpp"

namespace vtr {
namespace navigation {

class CommandPublisher : public path_planning::BasePathPlanner::Callback {
 public:
  PTR_TYPEDEFS(CommandPublisher);

  CommandPublisher(const rclcpp::Node::SharedPtr& node);

  tactic::Timestamp getCurrentTime() const override;
  void commandReceived(const Command& command) override;

  /**
   * \brief While held, every command published is zero, so the robot stops where it is
   * and stays stopped; the path planner keeps running, so releasing it carries on along
   * the same route. Holding publishes a zero command at once, without waiting for the
   * planner's next one.
   */
  void setHold(bool hold);

 private:
  const rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<Command>::SharedPtr command_pub_;
  std::atomic<bool> hold_{false};
};

}  // namespace navigation
}  // namespace vtr