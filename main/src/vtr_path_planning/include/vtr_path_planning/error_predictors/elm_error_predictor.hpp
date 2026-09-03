// Copyright 2026, Autonomous Space Robotics Lab (ASRL)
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
 * \file base_error_predictor.hpp
 * \author Luka Antonyshyn Autonomous Space Robotics Lab (ASRL)
 */

#ifndef VTR_PATH_PLANNING_ERROR_PREDICTORS_ELM_ERROR_PREDICTOR_HPP
#define VTR_PATH_PLANNING_ERROR_PREDICTORS_ELM_ERROR_PREDICTOR_HPP

#include <array>
#include <memory>
#include <vector>

#include <vtr_logging/logging.hpp>
#include <vtr_tactic/types.hpp>
#include <vtr_path_planning/base_path_planner.hpp>
#include <vtr_common/utils/macros.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <vtr_path_planning/error_predictors/base_error_predictor.hpp>

namespace vtr {
namespace path_planning {
using RobotState = tactic::OutputCache;
using Command = geometry_msgs::msg::Twist;


class ELMErrorPredictor {
public:
  PTR_TYPEDEFS(ELMErrorPredictor);
  
  ELMErrorPredictor(const std::string& model_path,
                    bool use_gpu = false);

  ~ELMErrorPredictor();

  float predictError(const RobotState::Ptr& robot_state, const Command::Ptr& command, const Command::Ptr& prev_command);


  private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace path_planning
}  // namespace vtr

#endif  // VTR_PATH_PLANNING_ERROR_PREDICTORS_ELM_ERROR_PREDICTOR_HPP