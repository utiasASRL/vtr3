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
 * \file leader_tracker.hpp
 * \author Alec Krawciw, Autonomous Space Robotics Lab (ASRL)
 */

#pragma once

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>

#include <vtr_navigation_msgs/srv/following_route.hpp>
#include <vtr_path_planning/base_path_planner.hpp>
#include <vtr_path_planning/cbit/visualization_utils.hpp>
#include <vtr_path_planning/mpc/casadi_path_planners.hpp>
#include <vtr_path_planning/mpc/follower_common.hpp>

namespace vtr::path_planning {

/**
 * \brief Everything a follower MPC needs to know about its leader, independent
 * of the follower's motion model.
 *
 * Listens to the leader's MPC rollout, asks the leader for the root of its route
 * to align the two robots' frames, and turns the leader's predicted poses into
 * the follower's own reference poses using the configured waypoint selection.
 */
class LeaderTracker {
 public:
  PTR_TYPEDEFS(LeaderTracker);

  using PathMsg = nav_msgs::msg::Path;
  using FollowingRouteSrv = vtr_navigation_msgs::srv::FollowingRoute;
  using FloatMsg = std_msgs::msg::Float32;
  using Transformation = lgmath::se3::Transformation;
  using RobotState = BasePathPlanner::RobotState;

  struct Config {
    std::string leader_namespace = "leader";
    // Options: leader_vel euclidean arclength independent (like leader_vel, but at the
    // follower's own scheduled speed instead of the leader's)
    std::string waypoint_selection = "leader_vel";
    double following_offset = 0.5;  // m, target separation (a cost)
    double min_distance = 0.0;      // m, hard bounds on the separation
    double max_distance = std::numeric_limits<double>::infinity();

    /** \brief Declares the leader parameters, keeping the current values as defaults */
    void loadFromROS(const rclcpp::Node::SharedPtr& node, const std::string& prefix);
  };

  /**
   * \param max_leader_speed leader speeds estimated above this are treated as
   * erroneous and replaced by nominal_leader_speed
   */
  LeaderTracker(const Config& config, const RobotState::Ptr& robot_state,
                const tactic::GraphBase::Ptr& graph, double max_leader_speed,
                double nominal_leader_speed);

  // callbacks hold `this`
  LeaderTracker(const LeaderTracker&) = delete;
  LeaderTracker& operator=(const LeaderTracker&) = delete;

  const Config& config() const { return config_; }

  /** \brief Forget the leader's route, e.g. when the repeat stops */
  void reset();

  /**
   * \brief True once the leader's route is known and its rollout is recent.
   * Requests the leader's route if it is not known yet.
   */
  bool ready(const tactic::Timestamp& curr_time);

  /** \brief Sets the follower terms that come from the configuration */
  void loadFollowerConfig(FollowerTerms& follower, double q_dist) const;

  /**
   * \brief Fills the leader's predicted poses, the follower's own reference
   * poses and the corridor bounds of the MPC problem, and publishes them.
   * \return the follower's reference poses in the world frame
   */
  std::vector<Transformation> loadReferences(CasadiMPC::Config& mpc, FollowerTerms& follower,
                                             const Transformation& T_w_p,
                                             const Transformation& T_p_r_extp, double state_p,
                                             const tactic::LocalizationChain::Ptr& chain,
                                             const tactic::Timestamp& curr_time,
                                             VisualizationUtils& vis);

 private:
  void onLeaderPath(const PathMsg::SharedPtr path);
  void onLeaderRoute(const rclcpp::Client<FollowingRouteSrv>::SharedFuture future);

  PoseResultHomotopy selectReferences(const std::vector<Transformation>& leader_world_poses,
                                      const CasadiMPC::Config& mpc, double distance, double state_p,
                                      const tactic::LocalizationChain::Ptr& chain);

  const Config config_;
  const RobotState::Ptr robot_state_;
  const tactic::GraphBase::Ptr graph_;
  const double max_leader_speed_;
  const double nominal_leader_speed_;

  rclcpp::Subscription<PathMsg>::SharedPtr leader_rollout_sub_;
  rclcpp::Client<FollowingRouteSrv>::SharedPtr leader_route_srv_;
  rclcpp::Publisher<FloatMsg>::SharedPtr estimated_distance_pub_;

  PathMsg::SharedPtr recent_leader_path_;
  PathInterpolator::ConstPtr leader_path_interp_;
  Eigen::Vector2d leader_vel_ = Eigen::Vector2d::Zero();

  /** \brief transform from the leader's world frame to the follower's */
  tactic::EdgeTransform T_fw_lw_;
  tactic::VertexId leader_root_ = tactic::VertexId::Invalid();
  /** \brief index in the follower's chain to start searching for the leader from */
  unsigned leader_sid_ = 0;

  bool has_requested_leader_route_ = false;
  rclcpp::Time request_time_;
};

}  // namespace vtr::path_planning
