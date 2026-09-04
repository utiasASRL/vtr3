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
 * \file elm_bicycle_mpc_path_tracker.cpp
 * \author Luka Antonyshyn, Autonomous Space Robotics Lab (ASRL)
 */

#include "vtr_path_planning/mpc/elm_bicycle_mpc_path_tracker.hpp"

#include <tf2/convert.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <vtr_path_planning/cbit/utils.hpp>

namespace vtr {
namespace path_planning {

// Configure the class as a ROS2 node, get configurations from the ros parameter server

auto ELMBicycleMPCPathTracker::Config::loadConfig(ELMBicycleMPCPathTracker::Config::Ptr config, 
		           const rclcpp::Node::SharedPtr& node,
                           const std::string& prefix)->void{
  config->p = node->declare_parameter<double>(prefix + ".mpc.elm_ff.p", config->p);
  config->elm_model_path = node->declare_parameter<std::string>(prefix + ".mpc.elm_ff.model_path", config->elm_model_path);
}

auto ELMBicycleMPCPathTracker::Config::fromROS(const rclcpp::Node::SharedPtr& node, const std::string& prefix) -> Ptr {
  auto config = std::make_shared<Config>();

  auto base_config = std::static_pointer_cast<BicycleMPCPathTracker::Config>(config);
  *base_config =  *BicycleMPCPathTracker::Config::fromROS(node, prefix);
  loadConfig(config, node, prefix);

  CLOG(DEBUG, "cbit.control") << "ELM Bicycle MPC Path Tracker Config: " << std::endl
                              << "p: " << config->p 
                              << "elm_model_path: " << config->elm_model_path << std::endl;
  return config;
}

// Declare class as inherited from the BaseMPCPathTracker
ELMBicycleMPCPathTracker::ELMBicycleMPCPathTracker(const Config::ConstPtr& config,
                               const RobotState::Ptr& robot_state,
                               const tactic::GraphBase::Ptr& graph,
                               const Callback::Ptr& callback)
    : BicycleMPCPathTracker(config, robot_state, graph, callback),
    config_(config) {
      CLOG(DEBUG, "cbit.control") << "Constructed ELM FF Bicycle tracker";

    if (!config->elm_model_path.empty()) {
      CLOG(DEBUG, "cbit.control") << "Building model";
      error_predictor_ = std::make_shared<ELMErrorPredictor>(
          config_->elm_model_path,
	        config_->use_gpu);
      CLOG(DEBUG, "cbit.control") << "Model constructed";
    }
    else{
      CLOG(WARNING, "cbit.control") << "ELM model path is empty. ELM error predictor will not be used.";
    }
}

ELMBicycleMPCPathTracker::~ELMBicycleMPCPathTracker() {}

Command ELMBicycleMPCPathTracker::computeCommand(RobotState& robot_state) {
  Command command = BicycleMPCPathTracker::computeCommand(robot_state);

  // If the error predictor is not initialized, return the command as is
  if (!error_predictor_) {
    return command;
  }

  auto error = error_predictor_->predictError(robot_state.shared_from_this(), std::make_shared<Command>(command), std::make_shared<Command>(last_command_));

  CLOG(DEBUG, "cbit.control") << "ELM predicted error: " << error;

  // Compute the feedforward correction using the ELM error predictor
  double correction = feedforwardCorrection(error);
  CLOG(DEBUG, "cbit.control") << "ELM feedforward correction: " << correction;

  // Apply the correction to the steering angle
  command.angular.z += correction;

  last_command_ = command;

  return command;

}  // namespace vtr::path_planning

double ELMBicycleMPCPathTracker::feedforwardCorrection(const double err) {
  // Apply the feedforward correction based on the error and the gain P
  return config_->p * err;
}

}  // namespace vtr::
}