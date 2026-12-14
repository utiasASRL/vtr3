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
 * \file leader_tracker.cpp
 * \author Alec Krawciw, Autonomous Space Robotics Lab (ASRL)
 */

#include "vtr_path_planning/mpc/leader_tracker.hpp"

#include <limits>

#include <vtr_common/conversions/ros_lgmath.hpp>
#include <vtr_path_planning/mpc/mpc_common.hpp>

namespace vtr::path_planning {

void LeaderTracker::Config::loadFromROS(const rclcpp::Node::SharedPtr& node,
                                        const std::string& prefix) {
  leader_namespace = node->declare_parameter<std::string>(prefix + ".leader_namespace", leader_namespace);
  following_offset = node->declare_parameter<double>(prefix + ".follow_distance", following_offset);
  min_distance = node->declare_parameter<double>(prefix + ".min_distance", min_distance);
  max_distance = node->declare_parameter<double>(prefix + ".max_distance", max_distance);
  waypoint_selection = node->declare_parameter<std::string>(prefix + ".waypoint_selection", waypoint_selection);
}

LeaderTracker::LeaderTracker(const Config& config, const RobotState::Ptr& robot_state,
                             const tactic::GraphBase::Ptr& graph, double max_leader_speed,
                             double nominal_leader_speed)
    : config_(config),
      robot_state_(robot_state),
      graph_(graph),
      max_leader_speed_(max_leader_speed),
      nominal_leader_speed_(nominal_leader_speed) {
  CLOG(DEBUG, "mpc.follower") << "Choosing " << config_.waypoint_selection << " option for waypoint selection!";

  using std::placeholders::_1;
  const auto leader_path_topic = config_.leader_namespace + "/vtr/mpc_prediction";
  const auto leader_route_service = config_.leader_namespace + "/vtr/following_route_srv";
  CLOG(INFO, "mpc.follower") << "Listening for MPC rollouts on " << leader_path_topic;
  CLOG(INFO, "mpc.follower") << "Requesting the leader's route from " << leader_route_service;
  CLOG(INFO, "mpc.follower") << "Target separation: " << config_.following_offset;

  const auto& node = robot_state->node.ptr();
  leader_rollout_sub_ = node->create_subscription<PathMsg>(
      leader_path_topic, rclcpp::QoS(1).best_effort().durability_volatile(),
      std::bind(&LeaderTracker::onLeaderPath, this, _1));
  leader_route_srv_ = node->create_client<FollowingRouteSrv>(leader_route_service);
  estimated_distance_pub_ = node->create_publisher<FloatMsg>("estimated_leader_distance", 10);
}

void LeaderTracker::reset() {
  leader_root_ = tactic::VertexId::Invalid();
  leader_sid_ = 0;
  has_requested_leader_route_ = false;
}

bool LeaderTracker::ready(const tactic::Timestamp& curr_time) {
  if (leader_root_ == tactic::VertexId::Invalid()) {
    if (!has_requested_leader_route_ ||
        robot_state_->node->now() - request_time_ > rclcpp::Duration(1, 0)) {
      CLOG(INFO, "cbit.control") << "Leader root not yet set. Calling service";
      auto request = std::make_shared<FollowingRouteSrv::Request>();
      leader_route_srv_->async_send_request(
          request, std::bind(&LeaderTracker::onLeaderRoute, this, std::placeholders::_1));
      has_requested_leader_route_ = true;
      request_time_ = robot_state_->node->now();
    }
    return false;
  }

  const auto leader_path = recent_leader_path_;
  if (leader_path == nullptr || leader_path_interp_ == nullptr) {
    CLOG_EVERY_N(1, WARNING, "cbit.control") << "Follower has received no path from the leader yet. Stopping";
    return false;
  }

  const auto leader_path_time = rclcpp::Time(leader_path->header.stamp).nanoseconds();
  const auto delta_t = curr_time - leader_path_time;
  if (delta_t > 1e9) {
    CLOG_EVERY_N(1, WARNING, "cbit.control")
        << "Follower has received no path from the leader in more than 1 second. Stopping\n Delay: "
        << delta_t / 1e9;
    return false;
  }

  return true;
}

void LeaderTracker::loadFollowerConfig(FollowerTerms& follower, double q_dist) const {
  follower.Q_dist = q_dist;
  follower.distance = config_.following_offset;
  follower.distance_min = config_.min_distance;
  follower.distance_max = config_.max_distance;
}

std::vector<LeaderTracker::Transformation> LeaderTracker::loadReferences(
    CasadiMPC::Config& mpc, FollowerTerms& follower, const Transformation& T_w_p,
    const Transformation& T_p_r_extp, double state_p,
    const tactic::LocalizationChain::Ptr& chain, const tactic::Timestamp& curr_time,
    VisualizationUtils& vis) {
  // the subscription callback may swap this out while we use it
  const auto leader_path = leader_path_interp_;

  // current separation from the leader, for monitoring
  const auto T_w_l = T_fw_lw_ * leader_path->at(curr_time);
  const auto T_f_l = (T_w_p * T_p_r_extp).inverse() * T_w_l;
  const Eigen::Vector<double, 3> dist_vec = T_f_l.r_ab_inb();
  FloatMsg internal_dist;
  internal_dist.data = dist_vec.head<2>().norm();
  CLOG(DEBUG, "mpc.follower") << "Displacement to leader:\n" << dist_vec;
  CLOG(DEBUG, "mpc.follower") << "Dist to leader: " << internal_dist.data << " at stamp " << curr_time;
  estimated_distance_pub_->publish(internal_dist);

  // independent: keep the follower's own scheduled speed
  if (config_.waypoint_selection != "independent") mpc.VF = abs(leader_vel_(0));

  // leader's predicted poses over the horizon
  std::vector<Transformation> leader_world_poses;
  follower.leader_reference_poses.clear();
  for (int i = 0; i < mpc.N; i++) {
    const auto T_w_lp = T_fw_lw_ * leader_path->at(curr_time + (1 + i) * mpc.DT * 1e9);
    follower.leader_reference_poses.push_back(tf_to_global(T_w_p.inverse() * T_w_lp));
    leader_world_poses.push_back(T_w_lp);
    CLOG(DEBUG, "mpc.follower.target") << "Leader target " << tf_to_global(T_w_p.inverse() * T_w_lp);
  }

  // the follower's own references
  const auto referenceInfo = selectReferences(leader_world_poses, mpc, follower.distance, state_p, chain);
  mpc.reference_poses.clear();
  for (const auto& Tf : referenceInfo.poses) {
    mpc.reference_poses.push_back(tf_to_global(T_w_p.inverse() * Tf));
    CLOG(DEBUG, "mpc.follower.target") << "Own target " << tf_to_global(T_w_p.inverse() * Tf);
  }
  mpc.up_barrier_q = referenceInfo.barrier_q_max;
  mpc.low_barrier_q = referenceInfo.barrier_q_min;
  CLOG(DEBUG, "mpc.follower") << "Max corridor width " << referenceInfo.barrier_q_max;

  vis.publishReferencePoses(referenceInfo.poses, curr_time);
  leader_world_poses.insert(leader_world_poses.begin(), T_w_l);
  vis.publishLeaderRollout(leader_world_poses, curr_time, mpc.DT);

  return referenceInfo.poses;
}

PoseResultHomotopy LeaderTracker::selectReferences(const std::vector<Transformation>& leader_world_poses,
                                                   const CasadiMPC::Config& mpc, double distance,
                                                   double state_p,
                                                   const tactic::LocalizationChain::Ptr& chain) {
  if (config_.waypoint_selection == "euclidean") {
    const auto final_leader_p_value = findRobotSegmentInfo(leader_world_poses.back(), chain, leader_sid_).state_p;
    const auto initial_leader_segment = findRobotSegmentInfo(leader_world_poses.front(), chain, leader_sid_);
    const auto initial_leader_p_value = initial_leader_segment.state_p;
    leader_sid_ = initial_leader_segment.start_sid;
    if (final_leader_p_value < state_p || initial_leader_p_value < state_p) {
      CLOG(ERROR, "mpc.follower") << "The leader is believed to be behind the follower. Cannot proceed!";
      throw std::runtime_error("Leader p was behind follower.");
    }
    std::vector<double> max_p_vals;
    for (float i = 0; i < leader_world_poses.size(); i++) {
      max_p_vals.push_back(initial_leader_p_value + i / (leader_world_poses.size() - 1) *
                                                        (final_leader_p_value - initial_leader_p_value));
    }
    return generateFollowerReferencePosesEuclidean(leader_world_poses, max_p_vals, chain, state_p, distance);
  }

  if (config_.waypoint_selection == "arclength") {
    const auto final_leader_seg = findRobotSegmentInfo(leader_world_poses.back(), chain, leader_sid_);
    leader_sid_ = final_leader_seg.start_sid;
    CLOG(DEBUG, "mpc.follower") << "Leader sid is " << leader_sid_ << " robot p is " << final_leader_seg.state_p;
    if (final_leader_seg.state_p < state_p) {
      CLOG(ERROR, "mpc.follower") << "The leader is believed to be behind the follower. Cannot proceed!";
      throw std::runtime_error("Leader p was behind follower.");
    }
    return generateFollowerReferencePosesArclength(leader_world_poses, final_leader_seg.state_p, chain, state_p, distance);
  }

  // leader_vel / independent: advance along our own path at the leader's / own speed
  std::vector<double> p_rollout;
  for (int j = 1; j < mpc.N + 1; j++) {
    p_rollout.push_back(state_p + j * mpc.VF * mpc.DT);
  }
  return generateHomotopyReference(p_rollout, chain);
}

void LeaderTracker::onLeaderPath(const PathMsg::SharedPtr path) {
  using namespace vtr::common::conversions;

  // reconstruct the leader's velocity from its first two predicted poses
  if (path->poses.size() > 1) {
    const Transformation T_w_p0 = tfFromPoseMessage(path->poses[0].pose);
    const Transformation T_w_p1 = tfFromPoseMessage(path->poses[1].pose);
    const auto dt = rclcpp::Time(path->poses[1].header.stamp) - rclcpp::Time(path->poses[0].header.stamp);
    auto vel = (T_w_p0.inverse() * T_w_p1).vec() / dt.seconds();
    if (vel(0, 0) > max_leader_speed_) {
      CLOG(WARNING, "mpc.follower") << "Erroneous velocity " << vel
                                    << " capped to nominal forward speed. DT=" << dt.seconds();
      leader_vel_ << nominal_leader_speed_, 0.0;
    } else {
      leader_vel_ << vel(0, 0), vel(5, 0);
    }
    CLOG(DEBUG, "mpc.follower") << "Estimated leader velo: " << leader_vel_;
  }

  leader_path_interp_ = std::make_shared<const PathInterpolator>(path);
  recent_leader_path_ = path;
}

void LeaderTracker::onLeaderRoute(const rclcpp::Client<FollowingRouteSrv>::SharedFuture future) {
  auto result = future.get();
  auto route = result->following_route;
  if (!robot_state_->chain.valid() || robot_state_->chain->sequence().size() == 0 || route.ids.size() == 0) {
    CLOG(WARNING, "mpc.follower") << "Leader route received but robot state chain is not valid or empty. Cannot update leader root.";
    has_requested_leader_route_ = false;
    return;
  }
  if (route.ids.front() == leader_root_) return;

  leader_root_ = route.ids.front();
  CLOG(INFO, "mpc.follower") << "Updated leader's root to: " << leader_root_;
  const auto& sequence = robot_state_->chain->sequence();
  const auto follower_root = sequence.front();
  CLOG(INFO, "mpc.follower") << "Follower's root to: " << follower_root;

  auto eval = std::make_shared<pose_graph::eval::mask::privileged::Eval<tactic::GraphBase>>(*graph_);
  auto connected = graph_->dijkstraSearch(follower_root, leader_root_,
                                          std::make_shared<pose_graph::eval::weight::ConstEval>(1, 1), eval);

  leader_sid_ = 0;
  for (const auto& seq_elem : sequence) {
    if (seq_elem == leader_root_) break;
    leader_sid_++;
  }

  T_fw_lw_ = pose_graph::eval::ComposeTfAccumulator(connected->beginDfs(follower_root), connected->end(),
                                                    tactic::EdgeTransform(true));
  CLOG(INFO, "mpc.follower") << "Set relative transform to : " << T_fw_lw_;
  has_requested_leader_route_ = false;

  if (leader_sid_ == sequence.size()) {
    leader_root_ = tactic::VertexId::Invalid();
    leader_sid_ = 0;
    CLOG(ERROR, "mpc.follower") << "Leader's root vertex was not found within the follower's chain. Undefined state.";
  }
}

}  // namespace vtr::path_planning
