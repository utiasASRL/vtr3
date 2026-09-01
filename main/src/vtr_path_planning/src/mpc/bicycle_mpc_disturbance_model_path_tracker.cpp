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
  Eigen::Vector3d arrayToV3(const std::array<double, 3>& arr){
    return Eigen::Vector3d(arr[0], arr[1], arr[2]);
  }
  Eigen::VectorXd arrayToVX(const std::array<double, 2>& arr){
    Eigen::VectorXd v(2);
    v << arr[0], arr[1];
    return v;
  }
  Eigen::VectorXd arrayToVX(const std::array<double, 3>& arr){
    Eigen::VectorXd v(3);
    v << arr[0], arr[1], arr[2];
    return v;
  }
}

namespace vtr::path_planning {

// Configure the class as a ROS2 node, get configurations from the ros parameter server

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
}

auto BicycleMPCDisturbanceModelPathTracker::Config::fromROS(const rclcpp::Node::SharedPtr& node, const std::string& prefix) -> Ptr {
  auto config = std::make_shared<Config>();

  auto base_config = std::static_pointer_cast<BicycleMPCDisturbanceModelPathTracker::Config>(config);
  *base_config =  *BicycleMPCDisturbanceModelPathTracker::Config::fromROS(node, prefix);
  loadConfig(config, node, prefix);

  CLOG(INFO, "cbit.control") << "Loaded BicycleMPCDisturbanceModelPathTracker config from ROS parameters";
  CLOG(INFO, "cbit.control") << "CSV path: " << config->csv_path;
  CLOG(INFO, "cbit.control") << "GP hyperparam path: " << config->gp_hyperparam_path;
  CLOG(INFO, "cbit.control") << "Bin resolution: " << config->bin_resolution;
  CLOG(INFO, "cbit.control") << "Bin size: " << config->bin_size;
  CLOG(INFO, "cbit.control") << "Vertex range: " << config->vertex_range;
  CLOG(INFO, "cbit.control") << "Velocity bin range: " << config->velocity_bin_range;
  CLOG(INFO, "cbit.control") << "Number of GP inputs: " << config->n_gp_inputs;

  return config;
}

BicycleMPCDisturbanceModelPathTracker::BicycleMPCDisturbanceModelPathTracker(const Config::ConstPtr& config,
                               const RobotState::Ptr& robot_state,
                               const tactic::GraphBase::Ptr& graph,
                               const Callback::Ptr& callback)
    : BicycleMPCPathTracker(config, robot_state, graph, callback),
    config_(config), 
    solver_{config_->mpc_verbosity} {
      CLOG(DEBUG, "cbit.control") << "Constructed Bicycle tracker";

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

    loadGPHyperparams(config->gp_hyperparam_path);

    if (!constructGPAlphas()) {
      CLOG(WARNING, "cbit.control")
          << "Failed to construct GP alphas (missing/invalid hyperparameters?) -- "
          << "GP correction will be unavailable until this is resolved.";
    }
}

BicycleMPCDisturbanceModelPathTracker::~BicycleMPCDisturbanceModelPathTracker() {}

void BicycleMPCDisturbanceModelPathTracker::loadGPHyperparams(const std::string& path) {
  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const YAML::Exception& e) {
    CLOG(WARNING, "cbit.control") << "Failed to parse GP hyperparameter YAML: " << e.what();
    return;
  }

  static const std::array<std::string, 3> kDimKeys = {"x", "y", "yaw"};

  for (size_t dim = 0; dim < kDimKeys.size(); ++dim) {
    const auto& key = kDimKeys[dim];
    if (!root[key]) {
      CLOG(WARNING, "cbit.control") << "GP hyperparameter file missing dimension: " << key;
      continue;
    }
    try {
      const auto& entry = root[key];
      GPHyperParams params;
      params.length_scales   = entry["length_scales"].as<std::vector<double>>();
      params.output_variance = entry["sigma_f2"].as<double>();
      params.noise_variance  = entry["sigma_n2"].as<double>();
      gp_hyperparams_[dim] = std::move(params);
    } catch (const YAML::Exception& e) {
      CLOG(WARNING, "cbit.control")
          << "Malformed entry for dimension '" << key << "' in GP hyperparameter file: " << e.what();
    }
  }

  CLOG(INFO, "cbit.control") << "Loaded GP hyperparameters from " << path;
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

    // Populate bins with FIFO eviction
    BinKey key{sample.vertex_id, velocityBin(sample.v_k_m1[0])};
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

namespace {
// Compute Alpha for GP computation in c++ for speedup
Eigen::VectorXd computeGpAlpha(
    const Eigen::MatrixXd& A_local,
    const Eigen::VectorXd& g_local,
    const Eigen::VectorXd& valid_mask,
    const Eigen::VectorXd& length_scales,
    double sigma_f2,
    double sigma_n2) {

  const int n = A_local.rows();

  // A_ell = A_local ./ length_scales  (broadcast length_scales across rows)
  Eigen::MatrixXd A_ell = A_local.array().rowwise() / length_scales.array().transpose();

  // sq_norms(i) = ||A_ell.row(i)||^2
  Eigen::VectorXd sq_norms = A_ell.rowwise().squaredNorm();

  // pairwise squared distances: sq_norms_i + sq_norms_j - 2*A_ell_i . A_ell_j
  Eigen::MatrixXd sqdist = sq_norms.replicate(1, n)
                          + sq_norms.transpose().replicate(n, 1)
                          - 2.0 * (A_ell * A_ell.transpose());

  Eigen::MatrixXd K = sigma_f2 * (-0.5 * sqdist.array()).exp();

  // mask out invalid rows/cols: K *= valid_mask * valid_mask^T
  Eigen::MatrixXd mask_outer = valid_mask * valid_mask.transpose();
  K = K.cwiseProduct(mask_outer);

  // K += sigma_n2 * diag(valid_mask) + diag(1 - valid_mask)  (dummy 1s on invalid diagonal)
  for (int i = 0; i < n; ++i) {
    K(i, i) += sigma_n2 * valid_mask(i) + (1.0 - valid_mask(i));
  }

  Eigen::VectorXd g_masked = g_local.cwiseProduct(valid_mask);

  // alpha = K^-1 * g_masked
  return K.ldlt().solve(g_masked);
}
}  // namespace

bool BicycleMPCDisturbanceModelPathTracker::getLocalDataset(
    int vertex_id, double v_cmd,
    Eigen::MatrixXd& A_local,
    Eigen::VectorXd& valid_mask,
    Eigen::MatrixXd& G_local) const {
  const BinKey key{vertex_id, velocityBin(v_cmd)};
  const auto it = bins_.find(key);
  if (it == bins_.end() || it->second.empty()) {
    return false;
  }

  const auto& bin = it->second;
  const int n_gp_inputs = config_->n_gp_inputs;
  const int n_have = static_cast<int>(bin.size());
  const int n_take = std::min(n_have, n_gp_inputs);

  A_local = Eigen::MatrixXd::Zero(n_gp_inputs, 9);  // GP_INPUTS: x_k(3), v_k_m1(2), u_k(2), u_k_m1(2)
  G_local = Eigen::MatrixXd::Zero(n_gp_inputs, 3);   // columns: x, y, yaw disturbance
  valid_mask = Eigen::VectorXd::Zero(n_gp_inputs);

  auto sample_it = bin.rbegin();
  for (int row = 0; row < n_take; ++row, ++sample_it) {
    const auto& s = *sample_it;

    A_local(row, 0) = s.x_k[0];
    A_local(row, 1) = s.x_k[1];
    A_local(row, 2) = s.x_k[2];
    A_local(row, 3) = s.v_k_m1[0];
    A_local(row, 4) = s.v_k_m1[1];
    A_local(row, 5) = s.u_k[0];
    A_local(row, 6) = s.u_k[1];
    A_local(row, 7) = s.u_k_m1[0];
    A_local(row, 8) = s.u_k_m1[1];

    const Eigen::Vector3d x_k_p1_obs = arrayToV3(s.x_k_p1);
    const Eigen::Vector3d x_k_p1_bar = BicycleKinematicModel(
        arrayToVX(s.x_k), arrayToVX(s.u_k), arrayToVX(s.u_k_m1),
        config_->dt, config_->alpha_v, config_->alpha_psi, config_->wheelbase);


    G_local(row, 0) = x_k_p1_obs[0] - x_k_p1_bar[0];
    G_local(row, 1) = x_k_p1_obs[1] - x_k_p1_bar[1];
    G_local(row, 2) = x_k_p1_obs[2] - x_k_p1_bar[2];

    valid_mask(row) = 1.0;
  }

  return true;
}

bool BicycleMPCDisturbanceModelPathTracker::constructGPAlphas() {
  bool any_ok = false;

  for (const auto& [key, bin] : bins_) {
    if (bin.empty()) continue;
    const int vertex_id = key.first;
    const double v_repr = bin.back().v_k_m1[0];

    Eigen::MatrixXd A_local, G_local;
    Eigen::VectorXd valid_mask;
    if (!getLocalDataset(vertex_id, v_repr, A_local, valid_mask, G_local)) {
      continue;
    }

    PrecomputedGPAlphas entry;
    entry.A_local = A_local;
    entry.valid_mask = valid_mask;

    static const std::array<std::string, 3> kDimKeys = {"x", "y", "yaw"};
    bool dims_ok = true;
    for (size_t dim = 0; dim < 3; ++dim) {
      const auto& hp = gp_hyperparams_[dim];
      if (hp.length_scales.empty()) {
        CLOG(WARNING, "cbit.control")
            << "Missing GP hyperparameters for dimension '" << kDimKeys[dim]
            << "', skipping alpha construction for vertex " << vertex_id;
        dims_ok = false;
        break;
      }
      Eigen::VectorXd length_scales = Eigen::Map<const Eigen::VectorXd>(
          hp.length_scales.data(), hp.length_scales.size());
      const Eigen::VectorXd g_dim = G_local.col(dim);
      entry.alpha[dim] = computeGpAlpha(
          A_local, g_dim, valid_mask, length_scales,
          hp.output_variance, hp.noise_variance);
    }
    if (!dims_ok) continue;

    gp_alpha_cache_[key] = std::move(entry);
    any_ok = true;
  }

  CLOG(INFO, "cbit.control")
      << "Constructed GP alphas for " << gp_alpha_cache_.size()
      << " (vertex_id, velocity_bin) pairs.";

  return any_ok;
}

int BicycleMPCDisturbanceModelPathTracker::velocityBin(double v_cmd) const {
  // Calculate the bin index for the given commanded velocity
  int bin_index = static_cast<int>(std::floor(v_cmd / config_->bin_resolution));
  return bin_index;
}



void BicycleMPCDisturbanceModelPathTracker::loadMPCConfig(
    CasadiBicycleGpMPC::Config::Ptr mpc_config, Eigen::Matrix<double, 6, 1> w_p_r_in_r, Eigen::Vector2d applied_vel, const bool isReversing) {
  // Set the MPC parameters based on the configuration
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
  auto mpc_config = std::make_shared<CasadiBicycleGpMPC::Config>();
  loadMPCConfig(mpc_config, w_p_r_in_r, applied_vel, isReversing);
  return mpc_config;
}

void BicycleMPCDisturbanceModelPathTracker::loadMPCPath(CasadiMPC::Config::Ptr mpcConfig, const lgmath::se3::Transformation& T_w_p,
                         const lgmath::se3::Transformation& T_p_r_extp,
                         const double state_p,
                         RobotState& robot_state,
                         const tactic::Timestamp& t) {
  auto mpc_config = std::static_pointer_cast<CasadiBicycleMPC::Config>(mpcConfig);
  BaseReferenceAdjustmentMPCPathTracker::loadMPCPath(mpcConfig, T_w_p, T_p_r_extp, state_p, robot_state, t);
  auto& chain = robot_state.chain.ptr();

  const auto [stamp, w_p_r_in_r, T_p_r, tmp, T_w_v_odo, T_r_v_odo, curr_sid] =
      getChainInfo(*chain);
  
  // We have not yet recorded any of the new info, so x is x_{k+1} - as such, we record a sample and progress one step
  recordDisturbanceSample(T_p_r_extp, w_p_r_in_r);

  sid_ = curr_sid;
}

void BicycleMPCDisturbanceModelPathTracker::recordDisturbanceSample(lgmath::se3::Transformation T_p_r, Eigen::Matrix<double, 6, 1> w_p_r_in_r){
  auto lin_vel = w_p_r_in_r.head(3).norm();
  //Yaw rate
  auto ang_vel = w_p_r_in_r(5);
  std::array<double, 2> v_k = {lin_vel, ang_vel};
  // SE3->vector space representation
  auto tmp = tf_to_global(T_p_r);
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
  x_k_ = x_k_p1;
  // Control inputs are handled in that loop
  // Append to CSV
  writeDisturbanceSample(sample);
  // Write to bin - pop FIFO if bin is at capacity
  BinKey key{sample.vertex_id, velocityBin(sample.v_k_m1[0])};
  auto& bin = bins_[key];
  bin.push_back(sample);
  if (static_cast<int>(bin.size()) > config_->bin_size) {
    bin.pop_front();
  }
}

std::map<std::string, casadi::DM> BicycleMPCDisturbanceModelPathTracker::callSolver(CasadiMPC::Config::Ptr config) {
  std::map<std::string, casadi::DM> result;
  u_k_m1_ = u_k_;

  try {
    CLOG(INFO, "cbit.control") << "Attempting to solve the MPC problem";
    result = solver_.solve(*config);
    CLOG(INFO, "cbit.control") << "Solver called";
    if (std::abs(result["vel"](casadi::Slice(),0).get_elements()[0]) < 0.0001){
      throw std::invalid_argument("Velocity too low.");
    }
    success_count += 1;
    if(success_count > config_->recovery_steps){
        failure_count = 0;
    }
  } catch (std::exception& e) {
      CLOG(WARNING, "cbit.control")
          << "casadi failed! " << e.what() << ". Incrementing failure count. Current count: " << failure_count;
      failure_count += 1;
      // Only reset success count if we are not actively trying to recover
      // If we are failing consistently when recovering, we should just keep trying.
      if (failure_count < config_->failure_threshold){
          success_count = 0;
      }
      u_k_ = std::array<double, 2>({0.0,0.0});
      throw e;
  }
  
  u_k_ = casadiResToControlVec(result);
  return result;
}

std::array<double, 2> BicycleMPCDisturbanceModelPathTracker::casadiResToControlVec(std::map<std::string, casadi::DM> result){
  const auto inputs = result["vel"](casadi::Slice(), 0).get_elements();
  std::array<double, 2> u = {inputs[0], inputs[1]};
  return u;
}

}  // namespace vtr::path_planning
