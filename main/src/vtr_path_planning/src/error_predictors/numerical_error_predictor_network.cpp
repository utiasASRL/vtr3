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
 * \file numerical_error_predictor_network.cpp
 * \author Luka Antonyshyn, Autonomous Space Robotics Lab (ASRL)
 */

#include "vtr_path_planning/error_predictors/numerical_error_predictor_network.hpp"
#include "vtr_path_planning/error_predictors/correction_utils.hpp"

#include <torch/script.h>
#include <torch/cuda.h>
#include <vtr_torch/types.hpp>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <vtr_path_planning/cbit/utils.hpp>

#include <stdexcept>
#include "vtr_common/timing/stopwatch.hpp"

namespace vtr {
namespace path_planning {

struct NumericalErrorPredictorNetwork::Impl {
  Module model;
  torch::Device device{torch::kCPU};
};

namespace {

torch::Tensor castPoseTo2D(const torch::Tensor pose, torch::Device device) {
  // Keep only planar components
  auto pose_2d = torch::zeros({1, 3}, torch::dtype(torch::kFloat32).device(device));
  pose_2d[0][0] = pose[0][0];  // x
  pose_2d[0][1] = pose[0][1];  // y
  pose_2d[0][2] = pose[0][5];  // yaw
  return pose_2d;
}

torch::Tensor castVelTo2D(const torch::Tensor vel, torch::Device device) {
  // vel is (1,6) tensor: [vx, vy, vz, wx, wy, wz]
  // We want to keep vx, vy and wz only
  auto vel_2d = torch::zeros({1, 3}, torch::dtype(torch::kFloat32).device(device));
  vel_2d[0][0] = vel[0][0];  // vx
  vel_2d[0][1] = vel[0][1];  // vy
  vel_2d[0][2] = vel[0][5];  // wz
  return vel_2d;
}

torch::Tensor projectSE3ToSE2(const torch::Tensor T, torch::Device device) {
  // T is (1,6) tensor: [tx, ty, tz, rx, ry, rz]
  // We want to keep tx, ty and rz only
  auto T_2d = torch::zeros({1, 3}, torch::dtype(torch::kFloat32).device(device));
  T_2d[0][0] = T[0][0];  // tx
  T_2d[0][1] = T[0][1];  // ty
  T_2d[0][2] = T[0][5]; // rz
  return T_2d;
}

// Rotate body-frame accel to world frame using the IMU orientation quaternion
std::array<double, 3> accelToWorld(const ImuMsg& msg) {
  const double ax = msg.linear_acceleration.x;
  const double ay = msg.linear_acceleration.y;
  const double az = msg.linear_acceleration.z;
  tf2::Quaternion q;
  tf2::fromMsg(msg.orientation, q);
  tf2::Matrix3x3 R(q);
  return {R[0][0]*ax + R[0][1]*ay + R[0][2]*az,
          R[1][0]*ax + R[1][1]*ay + R[1][2]*az,
          R[2][0]*ax + R[2][1]*ay + R[2][2]*az};
}

// Rotate the frozen world-frame gravity estimate into the robot body frame
torch::Tensor gravityTensor(const Eigen::Vector3d& g_world,
                            const lgmath::se3::Transformation& T_r_w,
                            torch::Device device) {
  Eigen::Vector3d g_body = T_r_w.matrix().topLeftCorner<3,3>() * g_world;
  std::array<float, 3> grav{
      static_cast<float>(g_body(0)),
      static_cast<float>(g_body(1)),
      static_cast<float>(g_body(2)),
  };
  return torch::tensor(torch::ArrayRef<float>(grav.data(), grav.size())).to(device);
}

std::array<double, 6> poseToVecArr(const lgmath::se3::Transformation& T) {
  const Eigen::Matrix4d M = T.matrix();
  const double tx = M(0, 3), ty = M(1, 3), tz = M(2, 3);

  const double r00 = M(0,0), r01 = M(0,1), r02 = M(0,2);
  const double r10 = M(1,0), r11 = M(1,1), r12 = M(1,2);
  const double r20 = M(2,0), r21 = M(2,1), r22 = M(2,2);

  const double cos_phi = std::clamp((r00 + r11 + r22 - 1.0) / 2.0, -1.0, 1.0);
  const double phi = std::acos(cos_phi);

  // scale = phi / (2 sin phi); use sinc to handle phi→0 safely
  const double sinc_val = (std::abs(phi) < 1e-8)
      ? 1.0
      : std::sin(phi) / phi;
  const double scale = 0.5 / sinc_val;

  return {tx, ty, tz,
          scale * (r21 - r12),
          scale * (r02 - r20),
          scale * (r10 - r01)};
}

torch::Tensor poseToVec(const lgmath::se3::Transformation& T) {
  const auto vals64 = poseToVecArr(T);
  std::array<float, 6> vals{
      static_cast<float>(vals64[0]), static_cast<float>(vals64[1]),
      static_cast<float>(vals64[2]), static_cast<float>(vals64[3]),
      static_cast<float>(vals64[4]), static_cast<float>(vals64[5]),
  };
  return torch::tensor(torch::ArrayRef<float>(vals.data(), vals.size()));
}

}  // namespace

NumericalErrorPredictorNetwork::NumericalErrorPredictorNetwork(
    rclcpp::Node::SharedPtr node,
    const std::string& imu_topic,
    const std::string& model_path,
    bool use_gpu,
    bool invert_correction,
    bool lateral_only_correction,
    bool planar_ablation,
    bool velocity_ablation,
    bool pose_ablation,
    int apply_n_corrections,
    NNTargetMode nn_target_mode,
    double smoothing_alpha)
    : impl_(std::make_unique<Impl>()),
      invert_correction_(invert_correction),
      lateral_only_correction_(lateral_only_correction),
      planar_ablation_(planar_ablation),
      velocity_ablation_(velocity_ablation),
      pose_ablation_(pose_ablation),
      apply_n_corrections_(apply_n_corrections),
      nn_target_mode_(nn_target_mode),
      smoothing_alpha_(smoothing_alpha) {
  if (use_gpu) {
    if (torch::cuda::is_available()) {
      impl_->device = torch::kCUDA;
    } else {
      CLOG(WARNING, "path_planning")
          << "NumericalErrorPredictorNetwork: CUDA requested but not available, "
             "falling back to CPU.";
    }
  }

  try {
    impl_->model = torch::jit::load(model_path);
  } catch (const c10::Error& e) {
    throw std::runtime_error(
        "NumericalErrorPredictorNetwork: failed to load model from " + model_path +
        ": " + e.what());
  }

  impl_->model.to(impl_->device);
  impl_->model.eval();

  imu_sub_ = node->create_subscription<ImuMsg>(
      imu_topic, rclcpp::QoS(10),
      [this](const ImuMsg::SharedPtr msg) {
        cur_imu_msg_ = msg;
        if (!msg->header.stamp.sec && !msg->header.stamp.nanosec) return;
        const int64_t stamp_ns = static_cast<int64_t>(msg->header.stamp.sec) * 1000000000LL
                                 + msg->header.stamp.nanosec;

        std::lock_guard<std::mutex> lock(imu_mutex_);
        if (gravity_locked_) return;

        if (gravity_first_stamp_ns_ < 0) gravity_first_stamp_ns_ = stamp_ns;
        const int64_t window_ns = static_cast<int64_t>(kGravWindowSeconds * 1e9);
        if ((stamp_ns - gravity_first_stamp_ns_) > window_ns ||
            gravity_sample_count_ >= kGravMaxSamples) {
          gravity_world_ = gravity_sample_count_ > 0
                                ? Eigen::Vector3d(gravity_world_sum_ / static_cast<double>(gravity_sample_count_))
                                : Eigen::Vector3d(Eigen::Vector3d::Zero());
          gravity_locked_ = true;
          CLOG(INFO, "path_planning")
              << "NumericalErrorPredictorNetwork: locked gravity estimate after "
              << gravity_sample_count_ << " samples: " << gravity_world_.transpose();
          return;
        }

        auto world_accel = accelToWorld(*msg);
        gravity_world_sum_ += Eigen::Vector3d(world_accel[0], world_accel[1], world_accel[2]);
        ++gravity_sample_count_;
      });

  CLOG(INFO, "path_planning")
      << "NumericalErrorPredictorNetwork: loaded model from " << model_path
      << ", device = " << impl_->device;
}

NumericalErrorPredictorNetwork::~NumericalErrorPredictorNetwork() = default;

std::vector<std::array<double, 3>> NumericalErrorPredictorNetwork::predictError(
    const RobotState& robot_state,
    const tactic::Timestamp& curr_time,
    std::vector<lgmath::se3::Transformation>& reference_poses,
    const lgmath::se3::Transformation& T_p_r_extp,
    bool apply_correction,
    PredictorInputSnapshot* input_snapshot) {

  std::vector<std::array<double, 3>> corrections(reference_poses.size(), {0.0, 0.0, 0.0});

  if (reference_poses.empty()) {
    CLOG(WARNING, "path_planning")
        << "NumericalErrorPredictorNetwork::predictError: reference_poses is empty.";
    return corrections;
  }

  using Stopwatch = common::timing::Stopwatch<>;
  std::vector<std::unique_ptr<Stopwatch>> timer;
  std::vector<std::string> clock_str;
  clock_str.push_back("NumericalErrorPredictorNetwork::predictError: ");
  timer.push_back(std::make_unique<Stopwatch>());
  clock_str.push_back("NumericalErrorPredictorNetwork::input_setup: ");
  timer.push_back(std::make_unique<Stopwatch>());
  clock_str.push_back("NumericalErrorPredictorNetwork::forward_pass: ");
  timer.push_back(std::make_unique<Stopwatch>());
  clock_str.push_back("NumericalErrorPredictorNetwork::post_processing: ");
  timer.push_back(std::make_unique<Stopwatch>());

  timer[0]->start();
  timer[1]->start();
  auto& chain = robot_state.chain.ptr();
  const auto [stamp, w_p_r_in_r, T_p_r, T_w_p, T_w_v_odo, T_r_v_odo, curr_sid] =
      getChainInfo(*chain);
  CLOG(DEBUG, "path_planning")
      << "NumericalErrorPredictorNetwork: cycle curr_time=" << static_cast<int64_t>(curr_time)
      << " stamp=" << static_cast<int64_t>(stamp) << " curr_sid=" << curr_sid;

  torch::NoGradGuard no_grad;

  // Sequence input: (1, T, 6): reference poses from MPC in SE3
  const int64_t T = static_cast<int64_t>(reference_poses.size());
  std::vector<torch::Tensor> pose_vecs;
  pose_vecs.reserve(T);
  for (const auto& pose : reference_poses) {
    pose_vecs.push_back(poseToVec(pose));
  }
  torch::Tensor sequence = torch::stack(pose_vecs, 0)
                               .unsqueeze(0)
                               .to(impl_->device);
  CLOG(DEBUG, "path_planning") << "NumericalErrorPredictorNetwork: sequence = " << sequence;

  const Eigen::Matrix<double, 6, 1> loc_res_xi = T_p_r_extp.vec();

  const Eigen::Vector3d robot_xyz_in_path = T_p_r_extp.r_ab_inb();
  // TODO: Try inverse here for the TF
  std::array<float, 6> loc_res_arr{
      static_cast<float>(robot_xyz_in_path(0)),
      static_cast<float>(robot_xyz_in_path(1)),
      static_cast<float>(robot_xyz_in_path(2)),
      static_cast<float>(loc_res_xi(3)),
      static_cast<float>(loc_res_xi(4)),
      static_cast<float>(loc_res_xi(5)),
  };
  auto loc_res_tensor = torch::tensor(torch::ArrayRef<float>(loc_res_arr.data(), loc_res_arr.size()))
                            .unsqueeze(0).to(impl_->device);  // (1,6)
  CLOG(DEBUG, "path_planning") << "NumericalErrorPredictorNetwork: loc_res_tensor = "
                              << loc_res_tensor;

  // Negate x vel
  const Eigen::Matrix<double, 6, 1> odom_vel = -w_p_r_in_r;
  // TODO: Double check this
  std::array<float, 6> odom_vel_arr{
      static_cast<float>(odom_vel(0)), static_cast<float>(odom_vel(1)),
      static_cast<float>(odom_vel(2)), static_cast<float>(odom_vel(3)),
      static_cast<float>(odom_vel(4)), static_cast<float>(odom_vel(5)),
  };
  CLOG(DEBUG, "path_planning") << "NumericalErrorPredictorNetwork: odom_vel_arr = "
                              << odom_vel_arr[0] << ", " << odom_vel_arr[1]
                              << ", " << odom_vel_arr[2] << ", "
                              << odom_vel_arr[3] << ", " << odom_vel_arr[4]
                              << ", " << odom_vel_arr[5];
  auto odom_vel_tensor =
      torch::tensor(torch::ArrayRef<float>(odom_vel_arr.data(), odom_vel_arr.size()))
          .unsqueeze(0).to(impl_->device);  // (1,6)

  const lgmath::se3::Transformation T_r_w = (T_w_p * T_p_r_extp).inverse();
  // Double check this as well
  Eigen::Vector3d g_world;
  bool grav_ready;
  {
    std::lock_guard<std::mutex> lock(imu_mutex_);
    g_world = gravity_world_;
    grav_ready = gravity_locked_;
  }
  if (!grav_ready) {
    CLOG(WARNING, "path_planning")
        << "NumericalErrorPredictorNetwork::predictError: gravity estimate not yet "
           "locked (still accumulating first " << kGravWindowSeconds
        << "s of IMU data); using zero gravity for this cycle.";
  }
  torch::Tensor grav_vec = gravityTensor(g_world, T_r_w, impl_->device).unsqueeze(0);  // (1,3)
  CLOG(DEBUG, "path_planning") << "NumericalErrorPredictorNetwork: grav_vec = " << grav_vec;

  std::vector<torch::Tensor> vec_inputs_list{};
  if (planar_ablation_){
    loc_res_tensor = castPoseTo2D(loc_res_tensor, impl_->device);
    odom_vel_tensor = castVelTo2D(odom_vel_tensor, impl_->device);
    std::vector<torch::Tensor> sequence_2d_rows;
    sequence_2d_rows.reserve(T);
    for (int i = 0; i < T; ++i) {
      sequence_2d_rows.push_back(projectSE3ToSE2(sequence[0][i].unsqueeze(0), impl_->device));
    }
    sequence = torch::stack(sequence_2d_rows, 1);  // (1, T, 3)
  }
  if (!pose_ablation_) {
    vec_inputs_list.push_back(loc_res_tensor);
  }
  if (!velocity_ablation_) {
    vec_inputs_list.push_back(odom_vel_tensor);
  }
  if (!planar_ablation_) {
    vec_inputs_list.push_back(grav_vec);
  }
  
  torch::Tensor vector_inputs = torch::cat(vec_inputs_list, 1);  // (1,15)
  CLOG(DEBUG, "path_planning") << "NumericalErrorPredictorNetwork: vector_inputs "
                              << "[loc_res, odom_vel, grav_vec] = "
                              << vector_inputs;
  timer[1]->stop();

  // Run inference
  timer[2]->start();
  std::vector<torch::jit::IValue> inputs{vector_inputs, sequence};
  torch::Tensor output;
  try {
    // Model output: (1, T, 3)
    output = impl_->model.forward(inputs).toTensor().cpu();
  } catch (const c10::Error& e) {
    CLOG(ERROR, "path_planning")
        << "NumericalErrorPredictorNetwork: forward pass failed: " << e.what();
    return corrections;
  }
  timer[2]->stop();

  // Apply predicted errors to reference poses
  timer[3]->start();
  auto out = output.squeeze(0);  // (T, 3)
  const int64_t n = std::min(T, out.size(0));
  const float* data = out.data_ptr<float>();
  CLOG(DEBUG, "path_planning") << "NumericalErrorPredictorNetwork: output = " << output;

  const bool have_prev = (smoothing_alpha_ < 1.0) &&
                         (prev_sid_ == static_cast<int>(curr_sid)) &&
                         (static_cast<int64_t>(prev_corrections_.size()) >= n);
  std::vector<std::array<double, 3>> filtered(n);


  for (int64_t i = 0; i < apply_n_corrections_; ++i) {
    const double raw_dx   = static_cast<double>(data[i * 3 + 0]);
    const double raw_dy   = static_cast<double>(data[i * 3 + 1]);
    const double raw_dyaw = static_cast<double>(data[i * 3 + 2]);

    double dx = raw_dx, dy = raw_dy, dyaw = raw_dyaw;
    if (invert_correction_) {
      dx = -dx;
      dy = -dy;
    }

    if (have_prev) {
      const auto& prev = prev_corrections_[i];
      dx   = smoothing_alpha_ * dx   + (1.0 - smoothing_alpha_) * prev[0];
      dy   = smoothing_alpha_ * dy   + (1.0 - smoothing_alpha_) * prev[1];
      dyaw = smoothing_alpha_ * dyaw + (1.0 - smoothing_alpha_) * prev[2];
    }
    filtered[i] = {dx, dy, dyaw};

    corrections[i] = {dx, dy, dyaw};

    if (apply_correction) {
      reference_poses[i] = (nn_target_mode_ == NNTargetMode::SE2)
          ? applySE2Correction(reference_poses[i], dx, dy, dyaw)
          : applyPoseCorrection(reference_poses[i], dx, dy, dyaw);
    }
  }

  if (smoothing_alpha_ < 1.0) {
    prev_corrections_ = std::move(filtered);
    prev_sid_ = static_cast<int>(curr_sid);
  }

  timer[3]->stop();
  timer[0]->stop();
  CLOG(DEBUG, "path_planning") << "Dump timing info: ";
  for (size_t i = 0; i < clock_str.size(); i++) {
    CLOG(DEBUG, "path_planning") << clock_str[i] << timer[i]->count() << "ms";
  }

  CLOG(DEBUG, "path_planning")
      << "NumericalErrorPredictorNetwork: computed corrections for " << n
      << " reference poses (applied=" << apply_correction << ").";

  return corrections;
}

}  // namespace path_planning
}  // namespace vtr
