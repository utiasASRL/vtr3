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
 * \file unicycle_mpc_path_tracker.hpp
 * \author Alec Krawciw, Luka Antonyshyn Autonomous Space Robotics Lab (ASRL)
 */
#pragma once

#include <vtr_logging/logging.hpp>
#include <vtr_tactic/types.hpp>
#include <vtr_path_planning/mpc/bicycle_mpc_path_tracker.hpp>
#include <vtr_path_planning/error_predictors/elm_error_predictor.hpp>
#include <vtr_path_planning/mpc/casadi_path_planners.hpp>
#include <vtr_path_planning/mpc/speed_scheduler.hpp>


#include <vtr_path_planning/cbit/visualization_utils.hpp>

namespace vtr {
namespace path_planning {

class ELMBicycleMPCPathTracker : public BicycleMPCPathTracker {
 public:
  PTR_TYPEDEFS(ELMBicycleMPCPathTracker);

  static constexpr auto static_name = "elm_bicycle_mpc";

  // Note all rosparams that are in the config yaml file need to be declared here first, though they can be then changes using the declareparam function for ros in the cpp file
  struct Config : public BicycleMPCPathTracker::Config {
    PTR_TYPEDEFS(Config);

    double p = 0.0;
    std::string elm_model_path = "";

    static void loadConfig(Config::Ptr config,  
		           const rclcpp::Node::SharedPtr& node,
                           const std::string& prefix = "path_planning");

    static Ptr fromROS(const rclcpp::Node::SharedPtr& node,
                       const std::string& prefix = "path_planning");
  };

  ELMBicycleMPCPathTracker(const Config::ConstPtr& config,
                 const RobotState::Ptr& robot_state,
                 const tactic::GraphBase::Ptr& graph,
                 const Callback::Ptr& callback);

  ~ELMBicycleMPCPathTracker() override;

 protected:
  Command computeCommand(RobotState& robot_state) override;


  // Feedforward correction for the reference trajectory
  // Purely affects the steering angle psi, as we assume an exogenous linear velocity
  double feedforwardCorrection(
      const double err);

 private: 
  const Config::ConstPtr base_config_;
  RobotState::Ptr robot_state_;
  Config::ConstPtr config_;
  
  const tactic::GraphBase::Ptr graph_;
  VTR_REGISTER_PATH_PLANNER_DEC_TYPE(ELMBicycleMPCPathTracker);
  ELMErrorPredictor::Ptr error_predictor_ = nullptr;

  Command last_command_;

};

}  // namespace path_planning
}  // namespace vtr
