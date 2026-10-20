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
 * \file bicycle_mpc_path_tracker_disturbance_model.cpp
 * \author Luka Antonyshyn, Autonomous Space Robotics Lab (ASRL)
 */

#include "vtr_path_planning/mpc/bicycle_mpc_disturbance_model_path_tracker.hpp"

#include <tf2/convert.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <vtr_path_planning/cbit/utils.hpp>
#include <yaml-cpp/yaml.h>

namespace{
  lbnmpc::State toState(const std::array<double, 3>& arr){
    return lbnmpc::State(arr[0], arr[1], arr[2]);
  }
  lbnmpc::Input toInput(const std::array<double, 2>& arr){
    return lbnmpc::Input(arr[0], arr[1]);
  }
  lbnmpc::Input toInput(const casadi::DM& dm){
    return lbnmpc::Input(dm(0).scalar(), dm(1).scalar());
  }
}

namespace vtr::path_planning {


auto BicycleMPCDisturbanceModelPathTracker::Config::loadConfig(BicycleMPCDisturbanceModelPathTracker::Config::Ptr config, 
		           const rclcpp::Node::SharedPtr& node,
                           const std::string& prefix)->void{
  config->csv_path = node->declare_parameter<std::string>(prefix + ".dist_model.csv_path", config->csv_path);
  config->gp_hyperparam_path = node->declare_parameter<std::string>(prefix + ".dist_model.gp_hyperparam_path", config->gp_hyperparam_path);
  config->bin_resolution = node->declare_parameter<double>(prefix + ".dist_model.bin_resolution", config->bin_resolution);
  config->bin_size = node->declare_parameter<int>(prefix + ".dist_model.bin_size", config->bin_size);
  config->vertex_range = node->declare_parameter<int>(prefix + ".dist_model.vertex_range", config->vertex_range);
  config->velocity_bin_range = node->declare_parameter<int>(prefix + ".dist_model.velocity_bin_range", config->velocity_bin_range);
  config->n_gp_inputs = node->declare_parameter<int>(prefix + ".dist_model.n_gp_inputs", config->n_gp_inputs);
  config->dt = node->declare_parameter<double>(prefix + ".dist_model.dt", config->dt);
  config->alpha_v = node->declare_parameter<double>(prefix + ".dist_model.alpha_v", config->alpha_v);
  config->alpha_psi = node->declare_parameter<double>(prefix + ".dist_model.alpha_psi", config->alpha_psi);
  config->gn_max_iters = node->declare_parameter<int>(prefix + ".dist_model.gn_max_iters", config->gn_max_iters);
}

auto BicycleMPCDisturbanceModelPathTracker::Config::fromROS(const rclcpp::Node::SharedPtr& node, const std::string& prefix) -> Ptr {
  auto config = std::make_shared<Config>();

  auto base_config = std::static_pointer_cast<BicycleMPCPathTracker::Config>(config);
  *base_config =  *BicycleMPCPathTracker::Config::fromROS(node, prefix);
  loadConfig(config, node, prefix);

  CLOG(INFO, "cbit.control") << "Loaded BicycleMPCDisturbanceModelPathTracker config from ROS parameters";
  CLOG(INFO, "cbit.control") << "CSV path: " << config->csv_path;
  CLOG(INFO, "cbit.control") << "GP hyperparam path: " << config->gp_hyperparam_path;
  CLOG(INFO, "cbit.control") << "Bin resolution: " << config->bin_resolution;
  CLOG(INFO, "cbit.control") << "Bin size: " << config->bin_size;
  CLOG(INFO, "cbit.control") << "Vertex range: " << config->vertex_range;
  CLOG(INFO, "cbit.control") << "Velocity bin range: " << config->velocity_bin_range;
  CLOG(INFO, "cbit.control") << "Number of GP inputs: " << config->n_gp_inputs;
  CLOG(INFO, "cbit.control") << "Nominal model dt: " << config->dt
                             << ", alpha_v: " << config->alpha_v
                             << ", alpha_psi: " << config->alpha_psi;
  CLOG(INFO, "cbit.control") << "Gauss-Newton max iterations: " << config->gn_max_iters;

  return config;
}

BicycleMPCDisturbanceModelPathTracker::BicycleMPCDisturbanceModelPathTracker(const Config::ConstPtr& config,
                               const RobotState::Ptr& robot_state,
                               const tactic::GraphBase::Ptr& graph,
                               const Callback::Ptr& callback)
    : BicycleMPCPathTracker(config, robot_state, graph, callback),
    config_(config) {
      CLOG(DEBUG, "cbit.control") << "Constructed Bicycle tracker";

    model_.L = config_->wheelbase;
    model_.dt = config_->dt;
    model_.alpha_v = config_->alpha_v;
    model_.alpha_psi = config_->alpha_psi;

    std::ifstream file(config->csv_path);
    std::string line;
    if (!std::getline(file, line)){
      CLOG(INFO, "cbit.control") << "CSV file is empty, writing header";
      csv_writer_.open(config->csv_path, std::ios::app);
      csv_writer_ << "trial_id,vertex_id,"
            << "v_k_m1[0],v_k_m1[1],"
            << "x_k[0],x_k[1],x_k[2],"
            << "u_k[0],u_k[1],"
            << "u_k_m1[0],u_k_m1[1],"
            << "x_k_p1[0],x_k_p1[1],x_k_p1[2]\n";
    }
    else{
      CLOG(INFO, "cbit.control") << "CSV file already has header, not writing header";
      csv_writer_.open(config->csv_path, std::ios::app);
      loadDisturbanceSamples();
    }

    gp_enabled_ = loadGPHyperparams(config->gp_hyperparam_path);
    if (!gp_enabled_) {
      CLOG(WARNING, "cbit.control")
          << "GP hyperparameters missing or invalid -- "
          << "the MPC will run on the nominal model only.";
    }
}

BicycleMPCDisturbanceModelPathTracker::~BicycleMPCDisturbanceModelPathTracker() {}

bool BicycleMPCDisturbanceModelPathTracker::loadGPHyperparams(const std::string& path) {
  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const YAML::Exception& e) {
    CLOG(WARNING, "cbit.control") << "Failed to parse GP hyperparameter YAML: " << e.what();
    return false;
  }

  // Written by scripts/fit_disturbance_gp.py, one entry per output dimension
  static const std::array<std::string, 3> kDimKeys = {"x", "y", "yaw"};

  lbnmpc::DisturbanceGP::Params params;
  for (size_t dim = 0; dim < kDimKeys.size(); ++dim) {
    const auto& key = kDimKeys[dim];
    if (!root[key]) {
      CLOG(WARNING, "cbit.control") << "GP hyperparameter file missing dimension: " << key;
      return false;
    }
    try {
      const auto& entry = root[key];
      const auto length_scales = entry["length_scales"].as<std::vector<double>>();
      if (length_scales.size() != lbnmpc::kNumFeat) {
        CLOG(WARNING, "cbit.control")
            << "Expected " << lbnmpc::kNumFeat << " length scales for dimension '" << key
            << "', got " << length_scales.size();
        return false;
      }
      params.ell[dim] = Eigen::Map<const lbnmpc::Feat>(length_scales.data());
      params.sf2(dim) = entry["sigma_f2"].as<double>();
      params.sn2(dim) = entry["sigma_n2"].as<double>();
    } catch (const YAML::Exception& e) {
      CLOG(WARNING, "cbit.control")
          << "Malformed entry for dimension '" << key << "' in GP hyperparameter file: " << e.what();
      return false;
    }
  }

  gp_ = lbnmpc::DisturbanceGP(params);
  CLOG(INFO, "cbit.control") << "Loaded GP hyperparameters from " << path;
  return true;
}


void BicycleMPCDisturbanceModelPathTracker::writeDisturbanceSample(const DisturbanceSample& sample) {
  // Write the disturbance sample to the CSV file
  csv_writer_ << sample.trial_id << ","
              << sample.vertex_id << ","
              << sample.v_k_m1[0] << ","
              << sample.v_k_m1[1] << ","
              << sample.x_k[0] << ","
              << sample.x_k[1] << ","
              << sample.x_k[2] << ","
              << sample.u_k[0] << ","
              << sample.u_k[1] << ","
              << sample.u_k_m1[0] << ","
              << sample.u_k_m1[1] << ","
              << sample.x_k_p1[0] << ","
              << sample.x_k_p1[1] << ","
              << sample.x_k_p1[2]
              << "\n";
}



void BicycleMPCDisturbanceModelPathTracker::loadDisturbanceSamples() {
  std::ifstream file(config_->csv_path);
  if (!file.is_open()) {
    CLOG(WARNING, "cbit.control") << "Could not open CSV for reading: " << config_->csv_path;
    return;
  }

  std::string line;
  // Skip header row
  if (!std::getline(file, line)) {
    CLOG(INFO, "cbit.control") << "CSV file empty, nothing to load.";
    return;
  }

  int max_trial_id = -1;
  int loaded_count = 0;

  while (std::getline(file, line)) {
    if (line.empty()) continue;

    DisturbanceSample sample;
    try {
      sample = parseDisturbanceSample(line);
    } catch (const std::exception& e) {
      CLOG(WARNING, "cbit.control")
          << "Skipping malformed CSV row: " << e.what() << " | line: " << line;
      continue;
    }

    disturbance_samples_.push_back(sample);

    // Populate bins with FIFO eviction, binned by commanded speed (Ostafew, 2014)
    BinKey key{sample.vertex_id, velocityBin(sample.u_k[0])};
    auto& bin = bins_[key];
    bin.push_back(sample);
    if (static_cast<int>(bin.size()) > config_->bin_size) {
      bin.pop_front();
    }

    max_trial_id = std::max(max_trial_id, sample.trial_id);
    ++loaded_count;
  }

  trial_id_ = max_trial_id + 1;  // continue from the next fresh trial id

  CLOG(INFO, "cbit.control")
      << "Loaded " << loaded_count << " disturbance samples from "
      << config_->csv_path << ". Next trial_id = " << trial_id_;
}

DisturbanceSample BicycleMPCDisturbanceModelPathTracker::parseDisturbanceSample(const std::string& line) const {
  std::stringstream ss(line);
  std::vector<double> vals;
  std::string field;

  while (std::getline(ss, field, ',')) {
    if (field.empty()) {
      throw std::runtime_error("empty field in CSV row");
    }
    vals.push_back(std::stod(field));
  }

  constexpr size_t kExpectedFields = 14;  // matches the fixed header above
  if (vals.size() != kExpectedFields) {
    throw std::runtime_error(
        "expected " + std::to_string(kExpectedFields) +
        " fields, got " + std::to_string(vals.size()));
  }

  DisturbanceSample sample;
  size_t i = 0;
  sample.trial_id  = static_cast<int>(vals[i++]);
  sample.vertex_id = static_cast<int>(vals[i++]);
  sample.v_k_m1    = {vals[i], vals[i+1]}; i += 2;
  sample.x_k       = {vals[i], vals[i+1], vals[i+2]}; i += 3;
  sample.u_k       = {vals[i], vals[i+1]}; i += 2;
  sample.u_k_m1    = {vals[i], vals[i+1]}; i += 2;
  sample.x_k_p1    = {vals[i], vals[i+1], vals[i+2]}; i += 3;

  return sample;
}

std::vector<lbnmpc::Experience> BicycleMPCDisturbanceModelPathTracker::selectLocalExperiences(double v_ref) const {
  std::vector<lbnmpc::Experience> data;
  const int v_bin = velocityBin(v_ref);

  // Vertices the horizon reaches, padded by vertex_range, ordered outward from the
  // current vertex (ahead before behind)
  const int first = std::max(0, std::min(horizon_sid_first_, sid_) - config_->vertex_range);
  const int last = std::max(horizon_sid_last_, sid_) + config_->vertex_range;
  std::vector<int> vertex_ids;
  for (int d = 0; sid_ + d <= last || sid_ - d >= first; ++d) {
    if (sid_ + d <= last) vertex_ids.push_back(sid_ + d);
    if (d > 0 && sid_ - d >= first) vertex_ids.push_back(sid_ - d);
  }

  // Speed bin for the remaining values
  for (int db = 0; db <= config_->velocity_bin_range; ++db) {
    for (const int bin_id : {v_bin + db, v_bin - db}) {
      for (const int vertex_id : vertex_ids) {
        const auto it = bins_.find(BinKey{vertex_id, bin_id});
        if (it == bins_.end()) continue;
        for (auto s = it->second.rbegin(); s != it->second.rend(); ++s) {
          if (static_cast<int>(data.size()) >= config_->n_gp_inputs) return data;
          const auto x_k = toState(s->x_k);
          const auto u_k = toInput(s->u_k);
          const auto u_k_m1 = toInput(s->u_k_m1);
          data.push_back({lbnmpc::features(x_k, toInput(s->v_k_m1), u_k, u_k_m1),
                          lbnmpc::residual(model_, x_k, u_k, u_k_m1, toState(s->x_k_p1))});
        }
      }
      if (db == 0) break;
    }
  }
  return data;
}

int BicycleMPCDisturbanceModelPathTracker::velocityBin(double v_cmd) const {
  // Calculate the bin index for the given commanded velocity
  int bin_index = static_cast<int>(std::floor(v_cmd / config_->bin_resolution));
  return bin_index;
}

void BicycleMPCDisturbanceModelPathTracker::loadMPCConfig(
    CasadiBicycleMPC::Config::Ptr mpc_config, Eigen::Matrix<double, 6, 1> w_p_r_in_r, Eigen::Vector2d applied_vel, const bool isReversing) {
  // Set the MPC parameters based on the configuration
  mpc_config->DT           = config_->dt;
  mpc_config->VF           = config_->forward_vel;
  mpc_config->vel_max(0)   = isReversing ? 0.0 : config_->max_lin_vel;
  mpc_config->vel_min(0)   = isReversing ? -config_->max_lin_vel : 0.0;
  mpc_config->vel_max(1)   = config_->max_ang_vel;
  mpc_config->vel_min(1)   = -config_->max_ang_vel;
  mpc_config->previous_vel = {-w_p_r_in_r(0, 0), applied_vel(1)};
  mpc_config->wheelbase    = config_->wheelbase;

  // Set the MPC costs based on if we're reversing or not
  mpc_config->Q_lat  = isReversing ? config_->r_q_lat : config_->f_q_lat;
  mpc_config->Q_lon  = isReversing ? config_->r_q_lon : config_->f_q_lon;
  mpc_config->Q_th   = isReversing ? config_->r_q_th : config_->f_q_th;
  mpc_config->R1     = isReversing ? config_->r_r1 : config_->f_r1; 
  mpc_config->R2     = isReversing ? config_->r_r2 : config_->f_r2;
  mpc_config->Acc_R1 = isReversing ? config_->r_racc1 : config_->f_racc1;
  mpc_config->Acc_R2 = isReversing ? config_->r_racc2 : config_->f_racc2; 

  if (failure_count >= config_->failure_threshold) {
    CLOG(WARNING, "cbit.control") << "Failure count exceeded threshold. Enabling recovery mode.";
    mpc_config->recovery = true;
    // If we're recovering, the only thing that matters is getting back to the path
    mpc_config->Q_lon      = 0.4;
    // TODO: make these parameters configurable
    mpc_config->vel_max(0) = 0.5*config_->max_lin_vel;
    mpc_config->vel_min(0) = -0.5*config_->max_lin_vel;
    mpc_config->R1         = 0.0;
    mpc_config->R2         = 0.0;
    mpc_config->Acc_R1     = 0.0;
    mpc_config->Acc_R2     = 0.0;
  }
}

CasadiMPC::Config::Ptr BicycleMPCDisturbanceModelPathTracker::getMPCConfig(Eigen::Matrix<double, 6, 1> w_p_r_in_r, Eigen::Vector2d applied_vel, const bool isReversing) {
  auto mpc_config = std::make_shared<CasadiBicycleMPC::Config>();
  loadMPCConfig(mpc_config, w_p_r_in_r, applied_vel, isReversing);
  return mpc_config;
}

void BicycleMPCDisturbanceModelPathTracker::loadMPCPath(CasadiMPC::Config::Ptr mpcConfig, const lgmath::se3::Transformation& T_w_p,
                         const lgmath::se3::Transformation& T_p_r_extp,
                         const double state_p,
                         RobotState& robot_state,
                         const tactic::Timestamp& t) {
  BicycleMPCPathTracker::loadMPCPath(mpcConfig, T_w_p, T_p_r_extp, state_p, robot_state, t);
  auto& chain = robot_state.chain.ptr();

  const auto [stamp, w_p_r_in_r, T_p_r, tmp, T_w_v_odo, T_r_v_odo, curr_sid] =
      getChainInfo(*chain);
  
  // We have not yet recorded any of the new info, so x is x_{k+1} - as such, we record a sample and progress one step
  recordDisturbanceSample(T_w_p, T_p_r_extp, w_p_r_in_r);

  horizon_vertices_.clear();
  const double reach = config_->max_lin_vel * mpcConfig->DT * mpcConfig->N + 1.0;
  const auto T_p_w = T_w_p.inverse();
  auto lock = chain->guard();
  const unsigned first = curr_sid > 0 ? curr_sid - 1 : 0;
  horizon_sid_first_ = static_cast<int>(first);
  horizon_sid_last_ = static_cast<int>(curr_sid);
  for (unsigned i = first; i < chain->size(); ++i) {
    const auto v = tf_to_global(T_p_w * chain->pose(i));
    if (i > curr_sid && std::hypot(v[0], v[1]) > reach) break;
    horizon_vertices_.emplace_back(v[0], v[1], v[2]);
    horizon_sid_last_ = static_cast<int>(i);
  }

  sid_ = curr_sid;
}

void BicycleMPCDisturbanceModelPathTracker::recordDisturbanceSample(const lgmath::se3::Transformation& T_w_p,
                                                                    const lgmath::se3::Transformation& T_p_r,
                                                                    const Eigen::Matrix<double, 6, 1>& w_p_r_in_r){
  // Signed forward speed and yaw rate (w_p_r_in_r is the negated body twist)
  std::array<double, 2> v_k = {-w_p_r_in_r(0), -w_p_r_in_r(5)};
  // Current pose in the current trunk frame
  const auto x_curr = tf_to_global(T_p_r);

  // Without a previous step there is no x_k (or frame) to pair this pose with
  if (!have_prev_sample_) {
    v_k_m1_ = v_k;
    x_k_ = {x_curr[0], x_curr[1], x_curr[2]};
    T_w_p_k_ = T_w_p;
    have_prev_sample_ = true;
    return;
  }

  // Express x_{k+1} in the trunk frame x_k was recorded in
  const auto tmp = tf_to_global(T_w_p_k_.inverse() * T_w_p * T_p_r);
  std::array<double, 3> x_k_p1 = {tmp[0], tmp[1], tmp[2]};
  // Construct sample from cached values
  DisturbanceSample sample;
  sample.v_k_m1 = v_k_m1_;
  sample.u_k = u_k_;
  sample.u_k_m1 = u_k_m1_;
  sample.x_k = x_k_;
  sample.x_k_p1 = x_k_p1;
  sample.vertex_id = sid_;
  sample.trial_id = trial_id_;
  disturbance_samples_.push_back(sample);
  // Move window
  v_k_m1_ = v_k;
  x_k_ = {x_curr[0], x_curr[1], x_curr[2]};
  T_w_p_k_ = T_w_p;
  // Control inputs are handled in that loop
  // Append to CSV
  writeDisturbanceSample(sample);
  // Write to bin by commanded speed - pop FIFO if bin is at capacity
  BinKey key{sample.vertex_id, velocityBin(sample.u_k[0])};
  auto& bin = bins_[key];
  bin.push_back(sample);
  if (static_cast<int>(bin.size()) > config_->bin_size) {
    bin.pop_front();
  }
}

std::map<std::string, casadi::DM> BicycleMPCDisturbanceModelPathTracker::callSolver(CasadiMPC::Config::Ptr config) {
  const auto& mpc_config = dynamic_cast<const CasadiBicycleMPC::Config&>(*config);
  const int N = mpc_config.N;
  std::map<std::string, casadi::DM> result;
  u_k_m1_ = u_k_;

  // Solver parameters for this step (weights / bounds change with direction and recovery)
  lbnmpc::MpcParams params;
  params.N = N;
  params.q = Eigen::Vector3d(mpc_config.Q_lon, mpc_config.Q_lat, mpc_config.Q_th);
  params.r = Eigen::Vector2d(mpc_config.R1, mpc_config.R2);
  params.r_acc = Eigen::Vector2d(mpc_config.Acc_R1, mpc_config.Acc_R2);
  params.u_min = toInput(mpc_config.vel_min);
  params.u_max = toInput(mpc_config.vel_max);
  params.du_max = lbnmpc::Input(mpc_config.lin_acc_max * mpc_config.DT, mpc_config.ang_acc_max * mpc_config.DT);
  params.max_iters = config_->gn_max_iters;

  // Reference, per-step weights, and a forced stop past the end of path
  lbnmpc::Horizon ref;
  const lbnmpc::State x0(mpc_config.T0(0).scalar(), mpc_config.T0(1).scalar(), mpc_config.T0(2).scalar());
  ref.x.push_back(x0);
  for (int k = 0; k < N; ++k) {
    const auto& pose = mpc_config.reference_poses.at(k);
    ref.x.emplace_back(pose(0).scalar(), pose(1).scalar(), pose(2).scalar());
    ref.w.push_back(mpc_config.cost_weights.at(k).scalar());
  }
  ref.vertices = horizon_vertices_;
  ref.u_lb.assign(N, params.u_min);
  ref.u_ub.assign(N, params.u_max);
  if (mpc_config.eop_index >= 0 && !mpc_config.recovery) {
    for (int k = mpc_config.eop_index; k < N; ++k) {
      ref.u_lb[k](0) = 0.0;
      ref.u_ub[k](0) = 0.0;
    }
  }

  // Refit the GP on experiences local to the current vertex and reference speed
  if (gp_enabled_) {
    gp_.fit(selectLocalExperiences(mpc_config.VF));
  }

  // u_{k-1} and the measured velocity at x0, in the same form the GP was trained on
  const lbnmpc::Input u_prev = toInput(u_k_);
  const lbnmpc::Input m0 = toInput(v_k_m1_);

  // Warm start from the shifted previous solution
  std::vector<lbnmpc::Input> U_warm(N, u_prev);
  if (static_cast<int>(warm_U_.size()) == N) {
    for (int k = 0; k < N; ++k) U_warm[k] = warm_U_[std::min(k + 1, N - 1)];
  }

  try {
    CLOG(INFO, "cbit.control") << "Attempting to solve the MPC problem";
    const lbnmpc::GaussNewtonMpc solver(model_, params, gp_enabled_ ? &gp_ : nullptr);
    const auto sol = solver.solve(x0, u_prev, m0, ref, U_warm);
    CLOG(INFO, "cbit.control") << "Solver called. Cost: " << sol.cost << ", iterations: " << sol.iters
                               << ", GP training points: " << (gp_enabled_ ? gp_.localSize() : 0);

    result["pose"] = casadi::DM::zeros(3, N + 1);
    result["vel"] = casadi::DM::zeros(2, N);
    bool finite = std::isfinite(sol.cost);
    for (int k = 0; k <= N; ++k) {
      for (int i = 0; i < 3; ++i) result["pose"](i, k) = sol.X[k](i);
      finite &= sol.X[k].allFinite();
    }
    for (int k = 0; k < N; ++k) {
      for (int i = 0; i < 2; ++i) result["vel"](i, k) = sol.U[k](i);
      finite &= sol.U[k].allFinite();
    }
    if (!finite) {
      throw std::runtime_error("Non-finite Gauss-Newton solution.");
    }
    if (std::abs(sol.U[0](0)) < 0.0001){
      throw std::invalid_argument("Velocity too low.");
    }
    warm_U_ = sol.U;
    success_count += 1;
    if(success_count > config_->recovery_steps){
        failure_count = 0;
    }
  } catch (std::exception& e) {
      CLOG(WARNING, "cbit.control")
          << "Gauss-Newton MPC failed! " << e.what() << ". Incrementing failure count. Current count: " << failure_count;
      failure_count += 1;
      // Only reset success count if we are not actively trying to recover
      // If we are failing consistently when recovering, we should just keep trying.
      if (failure_count < config_->failure_threshold){
          success_count = 0;
      }
      u_k_ = std::array<double, 2>({0.0,0.0});
      warm_U_.clear();
      throw;
  }

  u_k_ = {warm_U_[0](0), warm_U_[0](1)};
  return result;
}

}  // namespace vtr::path_planning
