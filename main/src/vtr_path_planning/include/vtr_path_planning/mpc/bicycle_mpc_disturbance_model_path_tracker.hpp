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
 * \file unicycle_mpc_path_tracker.hpp
 * \author Luka Antonyshyn Autonomous Space Robotics Lab (ASRL)
 */
#pragma once

#include <vtr_logging/logging.hpp>
#include <vtr_tactic/types.hpp>
#include <vtr_path_planning/mpc/bicycle_mpc_path_tracker.hpp>
#include <vtr_path_planning/mpc/casadi_path_planners.hpp>
#include <vtr_path_planning/mpc/speed_scheduler.hpp>
#include <vtr_path_planning/mpc/custom_gn_solver/gn_mpc.hpp>
#include <cstdint>
#include <iostream>
#include <fstream>
#include <unordered_map>

#include <vtr_path_planning/cbit/visualization_utils.hpp>

namespace vtr {
namespace path_planning {

namespace{
// Data sample structure necessary to fit / evaluate a GP-based disturbance model
// x_k and x_k_p1 are expressed relative to the path vertex ahead of x_k (vertex_id), so x_k[0] is
// the along-track offset (<= 0), x_k[1] the lateral error and x_k[2] the heading error
struct DisturbanceSample {
  double s_k;   // distance along the path at x_k
  double dt;    // measured time between x_k and x_k_p1
  std::array<double, 2> v_k_m1;
  std::array<double, 3> x_k;
  std::array<double, 2> u_k;
  std::array<double, 2> u_k_m1;
  std::array<double, 3> x_k_p1;
  // Bookkeeping for binning and recall
  int vertex_id;
  int trial_id;
  double store_time = -1.0;  // wall time it was recorded; < 0 for samples loaded from disk
  std::uint64_t seq = 0;     // insertion order, for replacing the oldest experience in a bin
};
}

class BicycleMPCDisturbanceModelPathTracker : public BicycleMPCPathTracker {
 public:
  PTR_TYPEDEFS(BicycleMPCDisturbanceModelPathTracker);

  static constexpr auto static_name = "bicycle_mpc_disturbance_model";

  // Note all rosparams that are in the config yaml file need to be declared here first, though they can be then changes using the declareparam function for ros in the cpp file
  struct Config : public BicycleMPCPathTracker::Config {
    PTR_TYPEDEFS(Config);
    std::string csv_path="";
    // Experience management, following the original implementation (Experience_Management)
    int max_experiences_per_bin = 3;    // per vertex and commanded speed
    double bin_speed_tolerance = 0.1;   // experiences within this commanded speed share a bin
    double min_experience_age = 10.0;  // s; newer experiences are not recalled
    double min_experience_spacing = 0.3;  // |dv_cmd| + |ds| between recalled experiences
    int n_gp_inputs = 50;               // target GP training set size

    // Nominal model -- must match what the GP hyperparameters were fit against
    double dt = 0.25;
    double alpha_v = 0.4;
    double alpha_psi = 0.9;

    // Gauss-Newton solver
    int gn_max_iters = 8;

    std::string gp_hyperparam_path = "";

    static void loadConfig(Config::Ptr config,
                   const rclcpp::Node::SharedPtr& node,
                   const std::string& prefix = "path_planning.mpc");

    static Ptr fromROS(const rclcpp::Node::SharedPtr& node,
                       const std::string& prefix = "path_planning.mpc");
  };
  BicycleMPCDisturbanceModelPathTracker(const Config::ConstPtr& config,
                 const RobotState::Ptr& robot_state,
                 const tactic::GraphBase::Ptr& graph,
                 const Callback::Ptr& callback);

  ~BicycleMPCDisturbanceModelPathTracker() override;

 protected:
 
  void loadMPCConfig(
      CasadiBicycleMPC::Config::Ptr mpc_config, Eigen::Matrix<double, 6, 1> w_p_r_in_r, Eigen::Vector2d applied_vel,
                            const bool isReversing);

  virtual CasadiMPC::Config::Ptr getMPCConfig(Eigen::Matrix<double, 6, 1> w_p_r_in_r, Eigen::Vector2d applied_vel,
                            const bool isReversing) override;
  
  void loadMPCPath(CasadiMPC::Config::Ptr mpcConfig, const lgmath::se3::Transformation& T_w_p,
                            const lgmath::se3::Transformation& T_p_r_extp,
                            const double state_p,
                            RobotState& robot_state, 
                            const tactic::Timestamp& curr_time) override;

  virtual std::map<std::string, casadi::DM> callSolver(CasadiMPC::Config::Ptr config) override;

 private: 
  VTR_REGISTER_PATH_PLANNER_DEC_TYPE(BicycleMPCDisturbanceModelPathTracker);

  void loadDisturbanceSamples();
  DisturbanceSample parseDisturbanceSample(const std::string& line) const;

  void writeDisturbanceSample(const DisturbanceSample& sample);

  bool loadGPHyperparams(const std::string& path);

  // Store an experience in its vertex's bins (Experience_Management::addExperience)
  void binDisturbanceSample(const DisturbanceSample& sample);

  // Experiences at the vertices the horizon reaches, closest in commanded speed to v_ref first
  // (Experience_Management::getGpDataFromExperimentExperience)
  std::vector<lbnmpc::Experience> selectLocalExperiences(double v_ref) const;

  // Distance along the path of chain vertex sid (0 if unknown)
  double pathDistance(int sid) const;

  // CSV to dump / read previous experiences from
  std::ofstream csv_writer_; 

  int failure_count = 0;
  int success_count = 0;
  Config::ConstPtr config_;
  // Gauss-Newton MPC with the GP disturbance model in the loop
  lbnmpc::KinematicBicycle model_;
  lbnmpc::DisturbanceGP gp_;
  bool gp_enabled_ = false;
  // Previous solution, shifted to warm start the next solve
  std::vector<lbnmpc::Input> warm_U_;
  // Path vertices the horizon can reach, in the trunk frame the MPC solves in
  std::vector<lbnmpc::State> horizon_vertices_;
  std::vector<double> horizon_vertex_s_;
  // Distance along the path of every chain vertex, by sequence id
  std::vector<double> path_s_;
  // Sequence ids spanned by horizon_vertices_ (inclusive)
  int horizon_sid_first_ = 0;
  int horizon_sid_last_ = 0;
  std::vector<DisturbanceSample> disturbance_samples_;
  // Experiences by vertex id; bins within a vertex are formed by commanded speed
  std::unordered_map<int, std::vector<DisturbanceSample>> bins_;
  std::uint64_t next_seq_ = 0;

  // Record one observation g = R^T (x_{k+1} - f(x_k, u_k)) / dt from localized poses
  void recordDisturbanceSample(const tactic::LocalizationChain& chain,
                               const lgmath::se3::Transformation& T_w_p,
                               const lgmath::se3::Transformation& T_p_r,
                               const tactic::Timestamp stamp,
                               const Eigen::Matrix<double, 6, 1>& w_p_r_in_r,
                               const unsigned curr_sid);
  // Start a new observation window at the current pose
  void anchorDisturbanceSample(const tactic::LocalizationChain& chain,
                               const lgmath::se3::Transformation& T_w_p,
                               const lgmath::se3::Transformation& T_p_r,
                               const tactic::Timestamp stamp,
                               const unsigned curr_sid);

  double last_v_ = 0.0;
  // x_k relative to the path vertex ahead of it
  std::array<double, 3> x_k_ = {0.0, 0.0, 0.0};
  double s_k_ = 0.0;
  // Path vertex ahead of x_k; x_{k+1} is expressed relative to this vertex too
  lgmath::se3::Transformation T_w_v_k_;
  int vertex_k_ = 0;
  tactic::Timestamp stamp_k_ = 0;
  bool have_prev_sample_ = false;
  // Localization chain velocity at x_k (v_{k-1} in the GP features and the solver's initial velocity)
  std::array<double, 2> v_k_m1_ = {0.0, 0.0};
  std::array<double, 2> u_k_ = {0.0, 0.0};
  std::array<double, 2> u_k_m1_ = {0.0, 0.0};
  int sid_ = 0;
  int trial_id_ = 0;
};

}  // namespace path_planning
}  // namespace vtr
