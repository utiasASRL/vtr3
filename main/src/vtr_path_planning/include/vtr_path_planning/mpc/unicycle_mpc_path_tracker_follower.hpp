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
 * \file unicycle_mpc_path_tracker_follower.hpp
 * \author Alec Krawciw, Luka Antonyshyn Autonomous Space Robotics Lab (ASRL)
 */
#pragma once

#include <vtr_path_planning/mpc/unicycle_mpc_path_tracker.hpp>
#include <vtr_path_planning/mpc/casadi_path_planners.hpp>
#include <vtr_path_planning/mpc/leader_tracker.hpp>

namespace vtr {
namespace path_planning {

/**
 * \brief Unicycle MPC that follows a leader robot. The leader-specific
 * logic lives in LeaderTracker; this class only adds the unicycle model's terms.
 */
class UnicycleMPCPathTrackerFollower : public UnicycleMPCPathTracker {
 public:
  PTR_TYPEDEFS(UnicycleMPCPathTrackerFollower);

  static constexpr auto static_name = "unicycle_mpc_follower";

  struct Config : public UnicycleMPCPathTracker::Config {
    PTR_TYPEDEFS(Config);

    LeaderTracker::Config leader = [] {
      LeaderTracker::Config c;
      c.waypoint_selection = "leader_vel";
      return c;
    }();

    // Distance cost
    double q_dist = 1.0;

    static void loadConfig(Config::Ptr config,
                           const rclcpp::Node::SharedPtr& node,
                           const std::string& prefix = "path_planning");

    static Ptr fromROS(const rclcpp::Node::SharedPtr& node,
                       const std::string& prefix = "path_planning");
  };

  UnicycleMPCPathTrackerFollower(const Config::ConstPtr& config,
                 const RobotState::Ptr& robot_state,
                 const tactic::GraphBase::Ptr& graph,
                 const Callback::Ptr& callback);
  ~UnicycleMPCPathTrackerFollower() override;

  void setRunning(const bool running) override;

 protected:
  void loadMPCConfig(
      CasadiUnicycleMPCFollower::Config::Ptr mpc_config, Eigen::Matrix<double, 6, 1> w_p_r_in_r, Eigen::Vector2d applied_vel);

  CasadiMPC::Config::Ptr getMPCConfig(
      Eigen::Matrix<double, 6, 1> w_p_r_in_r, Eigen::Vector2d applied_vel, const bool /*isReversing*/) override;

  bool isMPCStateValid(CasadiMPC::Config::Ptr mpcConfig, const tactic::Timestamp& curr_time) override;

  void loadMPCPath(CasadiMPC::Config::Ptr mpcConfig, const lgmath::se3::Transformation& T_w_p,
                   const lgmath::se3::Transformation& T_p_r_extp,
                   const double state_p,
                   RobotState& robot_state,
                   const tactic::Timestamp& curr_time) override;

  std::map<std::string, casadi::DM> callSolver(CasadiMPC::Config::Ptr config) override;

 private:
  VTR_REGISTER_PATH_PLANNER_DEC_TYPE(UnicycleMPCPathTrackerFollower);

  Config::ConstPtr config_;
  CasadiUnicycleMPCFollower solver_;
  LeaderTracker leader_;
};

}  // namespace path_planning
}  // namespace vtr
