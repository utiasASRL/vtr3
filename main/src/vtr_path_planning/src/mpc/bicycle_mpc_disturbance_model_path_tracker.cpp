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

#include <chrono>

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

  // CSV columns; x_k / x_k_p1 are relative to the path vertex ahead of x_k (vertex_id)
  const std::string kCsvHeader =
      "trial_id,vertex_id,s_k,dt,"
      "v_k_m1[0],v_k_m1[1],"
      "x_k[0],x_k[1],x_k[2],"
      "u_k[0],u_k[1],"
      "u_k_m1[0],u_k_m1[1],"
      "x_k_p1[0],x_k_p1[1],x_k_p1[2]";

  // GP inputs in lbnmpc::FeatIdx order, as CSV columns; must match GP_INPUTS in fit_disturbance_gp.py
  const std::vector<std::string> kGpInputs = {
      "s_k", "v_k_m1[0]", "u_k_m1[1]", "u_k_m1[0]", "x_k[2]", "x_k[1]"};

  // Commanded speed tiers used to rank recalled experiences (getGpDataFromExperimentExperience)
  constexpr std::array<double, 8> kSpeedTiers = {0.05, 0.1, 0.18, 0.3, 0.5, 0.6, 0.7, 1.5};

  double wallTime() {
    return std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
  }
}

namespace vtr::path_planning {


auto BicycleMPCDisturbanceModelPathTracker::Config::loadConfig(BicycleMPCDisturbanceModelPathTracker::Config::Ptr config, 
		           const rclcpp::Node::SharedPtr& node,
                           const std::string& prefix)->void{
  config->csv_path = node->declare_parameter<std::string>(prefix + ".dist_model.csv_path", config->csv_path);
  config->gp_hyperparam_path = node->declare_parameter<std::string>(prefix + ".dist_model.gp_hyperparam_path", config->gp_hyperparam_path);
  config->max_experiences_per_bin = node->declare_parameter<int>(prefix + ".dist_model.max_experiences_per_bin", config->max_experiences_per_bin);
  config->bin_speed_tolerance = node->declare_parameter<double>(prefix + ".dist_model.bin_speed_tolerance", config->bin_speed_tolerance);
  config->min_experience_age = node->declare_parameter<double>(prefix + ".dist_model.min_experience_age", config->min_experience_age);
  config->min_experience_spacing = node->declare_parameter<double>(prefix + ".dist_model.min_experience_spacing", config->min_experience_spacing);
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
  CLOG(INFO, "cbit.control") << "Max experiences per bin: " << config->max_experiences_per_bin
                             << ", bin speed tolerance: " << config->bin_speed_tolerance;
  CLOG(INFO, "cbit.control") << "Min experience age: " << config->min_experience_age
                             << " s, min experience spacing: " << config->min_experience_spacing;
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
      csv_writer_ << kCsvHeader << "\n";
    }
    else if (line != kCsvHeader){
      // An older logging format: its poses / velocities mean something else, so neither
      // load it nor append to it
      CLOG(WARNING, "cbit.control")
          << "CSV " << config->csv_path << " has a different header (older format); "
          << "not loading or logging disturbance samples. Move it aside to start a new one.";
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

  // Written by scripts/fit_disturbance_gp.py, one entry per output dimension, plus the inputs
  // the length scales refer to
  static const std::array<std::string, 3> kDimKeys = {"x", "y", "yaw"};
  try {
    if (!root["inputs"] || root["inputs"].as<std::vector<std::string>>() != kGpInputs) {
      CLOG(WARNING, "cbit.control")
          << "GP hyperparameter file was fit on different inputs; refit with fit_disturbance_gp.py";
      return false;
    }
  } catch (const YAML::Exception& e) {
    CLOG(WARNING, "cbit.control") << "Malformed inputs in GP hyperparameter file: " << e.what();
    return false;
  }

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
  if (!csv_writer_.is_open()) return;
  // Write the disturbance sample to the CSV file
  csv_writer_ << sample.trial_id << ","
              << sample.vertex_id << ","
              << sample.s_k << ","
              << sample.dt << ","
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

    max_trial_id = std::max(max_trial_id, sample.trial_id);
    ++loaded_count;
  }

  trial_id_ = max_trial_id + 1;  // continue from the next fresh trial id

  // Bin after trial_id_ is known, so no loaded sample counts as part of the current trial
  for (const auto& sample : disturbance_samples_) binDisturbanceSample(sample);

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

  constexpr size_t kExpectedFields = 16;  // matches kCsvHeader
  if (vals.size() != kExpectedFields) {
    throw std::runtime_error(
        "expected " + std::to_string(kExpectedFields) +
        " fields, got " + std::to_string(vals.size()));
  }

  DisturbanceSample sample;
  size_t i = 0;
  sample.trial_id  = static_cast<int>(vals[i++]);
  sample.vertex_id = static_cast<int>(vals[i++]);
  sample.s_k       = vals[i++];
  sample.dt        = vals[i++];
  sample.v_k_m1    = {vals[i], vals[i+1]}; i += 2;
  sample.x_k       = {vals[i], vals[i+1], vals[i+2]}; i += 3;
  sample.u_k       = {vals[i], vals[i+1]}; i += 2;
  sample.u_k_m1    = {vals[i], vals[i+1]}; i += 2;
  sample.x_k_p1    = {vals[i], vals[i+1], vals[i+2]}; i += 3;

  return sample;
}

void BicycleMPCDisturbanceModelPathTracker::binDisturbanceSample(const DisturbanceSample& sample_in) {
  DisturbanceSample sample = sample_in;
  sample.seq = next_seq_++;
  auto& list = bins_[sample.vertex_id];

  // Experiences at this vertex with a similar commanded speed share a bin
  int num_entries = 0;
  int oldest = -1;
  int current_trial = -1;  // the current trial's entry furthest from the vertex, if replaceable
  double current_trial_ex = std::abs(sample.x_k[0]);
  bool found_current_trial = false;
  for (int i = 0; i < static_cast<int>(list.size()); ++i) {
    if (std::abs(list[i].u_k[0] - sample.u_k[0]) >= config_->bin_speed_tolerance) continue;
    ++num_entries;
    if (oldest < 0 || list[i].seq < list[oldest].seq) oldest = i;
    // Only experiences from the trial being driven now count as the current trial; when loading
    // earlier trials from disk, a full bin replaces its oldest experience
    if (sample.trial_id == trial_id_ && list[i].trial_id == trial_id_) {
      found_current_trial = true;
      // Keep the current trial's experience recorded closest to the vertex
      if (std::abs(list[i].x_k[0]) > current_trial_ex) {
        current_trial = i;
        current_trial_ex = std::abs(list[i].x_k[0]);
      }
    }
  }

  if (num_entries < config_->max_experiences_per_bin) {
    list.push_back(sample);
  } else if (found_current_trial) {
    if (current_trial >= 0) list[current_trial] = sample;
  } else {
    list[oldest] = sample;
  }
}

double BicycleMPCDisturbanceModelPathTracker::pathDistance(int sid) const {
  return (sid >= 0 && sid < static_cast<int>(path_s_.size())) ? path_s_[sid] : 0.0;
}

std::vector<lbnmpc::Experience> BicycleMPCDisturbanceModelPathTracker::selectLocalExperiences(double v_ref) const {
  // Candidates from the vertices the horizon reaches, ranked by how close their commanded speed
  // is to v_ref; experiences recorded in the last min_experience_age seconds are left out
  std::array<std::vector<const DisturbanceSample*>, kSpeedTiers.size()> by_tier;
  const double now = wallTime();
  for (int vid = horizon_sid_first_; vid <= horizon_sid_last_; ++vid) {
    const auto it = bins_.find(vid);
    if (it == bins_.end()) continue;
    for (const auto& sample : it->second) {
      if (sample.store_time >= 0.0 && now - sample.store_time <= config_->min_experience_age) continue;
      const double dv = std::abs(sample.u_k[0] - v_ref);
      for (size_t t = 0; t < kSpeedTiers.size(); ++t) {
        if (dv < kSpeedTiers[t]) {
          by_tier[t].push_back(&sample);
          break;
        }
      }
    }
  }

  // Fill the training set from the closest tier outward, skipping experiences too close in
  // commanded speed and distance along the path to one already chosen
  std::vector<lbnmpc::Experience> data;
  std::vector<std::pair<double, double>> chosen;  // (v_cmd, s)
  for (const auto& tier : by_tier) {
    for (const auto* sample : tier) {
      if (static_cast<int>(data.size()) >= config_->n_gp_inputs) return data;
      // Distance along the path is taken from the current path, as experiences are recalled by vertex
      const double s = pathDistance(sample->vertex_id) + sample->x_k[0];
      bool too_close = false;
      for (const auto& [v_c, s_c] : chosen) {
        if (std::abs(v_c - sample->u_k[0]) + std::abs(s_c - s) < config_->min_experience_spacing) {
          too_close = true;
          break;
        }
      }
      if (too_close) continue;
      chosen.emplace_back(sample->u_k[0], s);

      const auto x_k = toState(sample->x_k);
      const auto u_k = toInput(sample->u_k);
      const auto u_k_m1 = toInput(sample->u_k_m1);
      lbnmpc::PathErrors e;
      e.s = s;
      e.e_head = sample->x_k[2];
      e.e_lat = sample->x_k[1];
      data.push_back({lbnmpc::features(e, toInput(sample->v_k_m1), u_k_m1),
                      lbnmpc::residual(model_, x_k, u_k, u_k_m1, toState(sample->x_k_p1), sample->dt)});
    }
  }
  return data;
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

  const auto [stamp, w_p_r_in_r, T_p_r, T_w_p_chain, T_w_v_odo, T_r_v_odo, curr_sid] =
      getChainInfo(*chain);

  horizon_vertices_.clear();
  horizon_vertex_s_.clear();
  const double reach = config_->max_lin_vel * mpcConfig->DT * mpcConfig->N + 1.0;
  const auto T_p_w = T_w_p.inverse();
  auto lock = chain->guard();

  // Distance along the path of every vertex, a GP input
  path_s_.resize(chain->size());
  for (unsigned i = 0; i < chain->size(); ++i) path_s_[i] = chain->dist(i);

  // We have not yet recorded any of the new info, so x is x_{k+1} - as such, we record a sample and progress one step
  recordDisturbanceSample(*chain, T_w_p_chain, T_p_r, stamp, w_p_r_in_r, curr_sid);

  const unsigned first = curr_sid > 0 ? curr_sid - 1 : 0;
  horizon_sid_first_ = static_cast<int>(first);
  horizon_sid_last_ = static_cast<int>(curr_sid);
  for (unsigned i = first; i < chain->size(); ++i) {
    const auto v = tf_to_global(T_p_w * chain->pose(i));
    if (i > curr_sid && std::hypot(v[0], v[1]) > reach) break;
    horizon_vertices_.emplace_back(v[0], v[1], v[2]);
    horizon_vertex_s_.push_back(path_s_[i]);
    horizon_sid_last_ = static_cast<int>(i);
  }

  sid_ = curr_sid;
}

void BicycleMPCDisturbanceModelPathTracker::anchorDisturbanceSample(const tactic::LocalizationChain& chain,
                                                                    const lgmath::se3::Transformation& T_w_p,
                                                                    const lgmath::se3::Transformation& T_p_r,
                                                                    const tactic::Timestamp stamp,
                                                                    const unsigned curr_sid) {
  // Path vertices around the trunk, in the same trunk-frame (x, y, yaw) form the solver uses
  const auto T_p_w = T_w_p.inverse();
  const unsigned first = curr_sid > 0 ? curr_sid - 1 : 0;
  const unsigned last = std::min<unsigned>(curr_sid + 3, chain.size());
  std::vector<lbnmpc::State> vertices;
  std::vector<double> vertex_s;
  for (unsigned i = first; i < last; ++i) {
    const auto v = tf_to_global(T_p_w * chain.pose(i));
    vertices.emplace_back(v[0], v[1], v[2]);
    vertex_s.push_back(chain.dist(i));
  }
  if (vertices.empty()) {
    have_prev_sample_ = false;
    return;
  }
  const auto x = tf_to_global(T_p_r);
  double along = 0.0;
  std::size_t ahead = 0;
  const auto e = lbnmpc::pathErrors(lbnmpc::State(x[0], x[1], x[2]), vertices, vertex_s,
                                    nullptr, &along, &ahead);

  x_k_ = {along, e.e_lat, e.e_head};
  s_k_ = e.s;
  vertex_k_ = static_cast<int>(first + ahead);
  T_w_v_k_ = chain.pose(vertex_k_);
  stamp_k_ = stamp;
  have_prev_sample_ = true;
}

void BicycleMPCDisturbanceModelPathTracker::recordDisturbanceSample(const tactic::LocalizationChain& chain,
                                                                    const lgmath::se3::Transformation& T_w_p,
                                                                    const lgmath::se3::Transformation& T_p_r,
                                                                    const tactic::Timestamp stamp,
                                                                    const Eigen::Matrix<double, 6, 1>& w_p_r_in_r,
                                                                    const unsigned curr_sid) {
  // Signed forward speed and yaw rate at this pose (w_p_r_in_r is the negated body twist).
  // Used for v_{k-1} instead of the paper's finite difference of poses (Ostafew et al. 2014,
  // Sec. V-A): differencing 10 Hz lidar poses is several times noisier, and the GP's dependence
  // on v_{k-1} turned that noise into steering chatter. Predicted steps still use finite
  // differences of the (noise-free) predicted poses, see GaussNewtonMpc::evaluate.
  const std::array<double, 2> v_chain = {-w_p_r_in_r(0), -w_p_r_in_r(5)};

  // Without a previous step there is no x_k (or vertex) to pair this pose with
  if (!have_prev_sample_) {
    anchorDisturbanceSample(chain, T_w_p, T_p_r, stamp, curr_sid);
    v_k_m1_ = v_chain;
    return;
  }

  // No new localization since the last tick: a new command is about to be issued against a
  // stale x_k, so this window no longer matches f(x_k, u_k). Restart on the next estimate.
  if (stamp == stamp_k_) {
    have_prev_sample_ = false;
    return;
  }

  // The target uses the measured dt, but a much longer gap spans several commands that the sample
  // can't represent, so only keep transitions close to one control period
  const double dt_meas = static_cast<double>(stamp - stamp_k_) * 1e-9;
  if (std::abs(dt_meas - config_->dt) > 0.5 * config_->dt) {
    CLOG(DEBUG, "cbit.control") << "Skipping disturbance sample spanning " << dt_meas
                                << " s (model dt " << config_->dt << " s)";
    anchorDisturbanceSample(chain, T_w_p, T_p_r, stamp, curr_sid);
    v_k_m1_ = v_chain;
    return;
  }

  // Express x_{k+1} relative to the vertex ahead of x_k, as x_k is
  const auto T_p_w = T_w_p.inverse();
  const auto v = tf_to_global(T_p_w * T_w_v_k_);
  const auto x = tf_to_global(T_p_r);
  double along = 0.0;
  const auto e = lbnmpc::pathErrors(lbnmpc::State(x[0], x[1], x[2]),
                                    {lbnmpc::State(v[0], v[1], v[2])}, {0.0}, nullptr, &along);
  // Construct sample from cached values
  DisturbanceSample sample;
  sample.s_k = s_k_;
  sample.dt = dt_meas;
  sample.v_k_m1 = v_k_m1_;
  sample.u_k = u_k_;
  sample.u_k_m1 = u_k_m1_;
  sample.x_k = x_k_;
  sample.x_k_p1 = {along, e.e_lat, e.e_head};
  sample.vertex_id = vertex_k_;
  sample.trial_id = trial_id_;
  sample.store_time = wallTime();

  disturbance_samples_.push_back(sample);
  // Move window
  anchorDisturbanceSample(chain, T_w_p, T_p_r, stamp, curr_sid);
  v_k_m1_ = v_chain;
  // Append to CSV
  writeDisturbanceSample(sample);
  binDisturbanceSample(sample);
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
  ref.vertex_s = horizon_vertex_s_;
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
