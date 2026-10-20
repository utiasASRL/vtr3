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
#include <deque>
#include <iostream>
#include <fstream>

#include <vtr_path_planning/cbit/visualization_utils.hpp>

namespace vtr {
namespace path_planning {

namespace{
// Data sample structure necessary to fit / evaluate a GP-based disturbance model
struct DisturbanceSample {
  std::array<double, 2> v_k_m1;
  std::array<double, 3> x_k;
  std::array<double, 2> u_k;
  std::array<double, 2> u_k_m1;
  std::array<double, 3> x_k_p1;
  // Bookkeeping for binning and FIFO bins
  int vertex_id;
  int trial_id;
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
    double bin_resolution = 0.1;
    int bin_size = 10;
    int vertex_range = 3;
    int velocity_bin_range = 2;
    int n_gp_inputs = 350;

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

  int velocityBin(double v_cmd) const;

  // Experiences from bins at the vertices the horizon reaches (padded by vertex_range)
  // and near the reference speed, newest first
  std::vector<lbnmpc::Experience> selectLocalExperiences(double v_ref) const;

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
  // Sequence ids spanned by horizon_vertices_ (inclusive)
  int horizon_sid_first_ = 0;
  int horizon_sid_last_ = 0;
  std::vector<DisturbanceSample> disturbance_samples_;
  // Bin experiences according to Ostafew, 2014, by vertex id and velocity
  using BinKey = std::pair<int, int>;  // (vertex_id, velocity_bin)
  struct BinKeyHash {
  size_t operator()(const BinKey& k) const {
    return std::hash<int>()(k.first) ^ (std::hash<int>()(k.second) << 1);
  }
  };
  std::unordered_map<BinKey, std::deque<DisturbanceSample>, BinKeyHash> bins_;

  void recordDisturbanceSample(const lgmath::se3::Transformation& T_w_p,
                               const lgmath::se3::Transformation& T_p_r_extp,
                               const Eigen::Matrix<double, 6, 1>& w_p_r_in_r);

  double last_v_ = 0.0;
  std::array<double, 3> x_k_ = {0.0, 0.0, 0.0};
  // Trunk (path) frame x_k_ is expressed in; x_{k+1} is recorded in this frame too
  lgmath::se3::Transformation T_w_p_k_;
  bool have_prev_sample_ = false;
  std::array<double, 2> v_k_m1_ = {0.0, 0.0};
  std::array<double, 2> u_k_ = {0.0, 0.0};
  std::array<double, 2> u_k_m1_ = {0.0, 0.0};
  int sid_ = 0;
  int trial_id_ = 0;
};

}  // namespace path_planning
}  // namespace vtr
