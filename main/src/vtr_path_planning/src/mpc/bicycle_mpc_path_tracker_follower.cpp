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
 * \file bicycle_mpc_path_tracker_follower.cpp
 * \author Luka Antonyshyn, Alec Krawciw, Autonomous Space Robotics Lab (ASRL)
 */

#include "vtr_path_planning/mpc/bicycle_mpc_path_tracker_follower.hpp"

namespace vtr::path_planning {

void BicycleMPCPathTrackerFollower::Config::loadConfig(BicycleMPCPathTrackerFollower::Config::Ptr config,
                                                       const rclcpp::Node::SharedPtr& node,
                                                       const std::string& prefix) {
  config->leader.loadFromROS(node, prefix);
  config->f_q_dist = node->declare_parameter<double>(prefix + ".mpc.forward.q_dist", config->f_q_dist);
  config->r_q_dist = node->declare_parameter<double>(prefix + ".mpc.reverse.q_dist", config->r_q_dist);
}

auto BicycleMPCPathTrackerFollower::Config::fromROS(const rclcpp::Node::SharedPtr& node, const std::string& prefix) -> Ptr {
  auto config = std::make_shared<Config>();
  auto base_config = std::static_pointer_cast<BicycleMPCPathTracker::Config>(config);
  *base_config = *BicycleMPCPathTracker::Config::fromROS(node, prefix);
  loadConfig(config, node, prefix);

  CLOG(DEBUG, "cbit.control") << "Bicycle Tracker MPC forward costs: "
      << ", q_dist: " << config->f_q_dist;

  CLOG(DEBUG, "cbit.control") << "Bicycle Tracker MPC reverse costs: "
      << ", q_dist: " << config->r_q_dist;

  return config;
}

BicycleMPCPathTrackerFollower::BicycleMPCPathTrackerFollower(const Config::ConstPtr& config,
                               const RobotState::Ptr& robot_state,
                               const tactic::GraphBase::Ptr& graph,
                               const Callback::Ptr& callback)
    : BicycleMPCPathTracker(config, robot_state, graph, callback),
      config_(config),
      solver_{config_->mpc_verbosity},
      leader_(config_->leader, robot_state, graph, config_->max_lin_vel, config_->forward_vel) {
  CLOG(INFO, "mpc.follower") << "Robot's wheelbase: " << config->wheelbase << "m";
}

BicycleMPCPathTrackerFollower::~BicycleMPCPathTrackerFollower() {}

void BicycleMPCPathTrackerFollower::loadMPCConfig(
    CasadiBicycleMPCFollower::Config::Ptr mpc_config, Eigen::Matrix<double, 6, 1> w_p_r_in_r, Eigen::Vector2d applied_vel, const bool isReversing) {
  BicycleMPCPathTracker::loadMPCConfig(mpc_config, w_p_r_in_r, applied_vel, isReversing);
  leader_.loadFollowerConfig(*mpc_config, isReversing ? config_->r_q_dist : config_->f_q_dist);
  mpc_config->recovery = false;
}

CasadiMPC::Config::Ptr BicycleMPCPathTrackerFollower::getMPCConfig(Eigen::Matrix<double, 6, 1> w_p_r_in_r, Eigen::Vector2d applied_vel, const bool isReversing) {
  auto mpcConfig = std::make_shared<CasadiBicycleMPCFollower::Config>();
  loadMPCConfig(mpcConfig, w_p_r_in_r, applied_vel, isReversing);
  return mpcConfig;
}

void BicycleMPCPathTrackerFollower::setRunning(const bool running) {
  if (!running) leader_.reset();
  BicycleMPCPathTracker::setRunning(running);
}

bool BicycleMPCPathTrackerFollower::isMPCStateValid(CasadiMPC::Config::Ptr, const tactic::Timestamp& curr_time) {
  return leader_.ready(curr_time);
}

void BicycleMPCPathTrackerFollower::loadMPCPath(CasadiMPC::Config::Ptr mpcConfig, const lgmath::se3::Transformation& T_w_p,
                         const lgmath::se3::Transformation& T_p_r_extp,
                         const double state_p,
                         RobotState& robot_state,
                         const tactic::Timestamp& curr_time) {
  auto follower_config = std::dynamic_pointer_cast<CasadiBicycleMPCFollower::Config>(mpcConfig);
  const auto reference_poses = leader_.loadReferences(*mpcConfig, *follower_config, T_w_p, T_p_r_extp, state_p,
                                                      robot_state.chain.ptr(), curr_time, *vis_);
  applyEndOfPathWeights(*mpcConfig, reference_poses, T_w_p);
}

std::map<std::string, casadi::DM> BicycleMPCPathTrackerFollower::callSolver(CasadiMPC::Config::Ptr config) {
  std::map<std::string, casadi::DM> result;

  try {
    CLOG(INFO, "cbit.control") << "Attempting to solve the MPC problem";
    result = solver_.solve(*config);
  } catch (std::exception& e) {
      CLOG(WARNING, "cbit.control")
          << "casadi failed! " << e.what();

      throw e;
  }
  return result;
}

}  // namespace vtr::path_planning
