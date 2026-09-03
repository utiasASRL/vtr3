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

#include "vtr_path_planning/error_predictors/elm_error_predictor.hpp"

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

struct ELMErrorPredictor::Impl {
  Module model;
  torch::Device device{torch::kCPU};
};

namespace {

torch::Tensor getELMInputs(
    const RobotState::Ptr& robot_state,
    const Command::Ptr& command,
    const Command::Ptr& prev_command,
    torch::Device device) {

  auto& chain = robot_state->chain.ptr();
  const auto [stamp, w_p_r_in_r, T_p_r, T_w_p, T_w_v_odo, T_r_v_odo, curr_sid] =
      getChainInfo(*chain);

  // Robot xy position in the planning frame
  const Eigen::Vector3d r_p_r_inp = T_p_r.r_ab_inb();
  // Robot yaw in the planning frame
  const double yaw = -std::atan2(T_p_r.C_ba()(1, 0), T_p_r.C_ba()(0, 0));
  // Body-frame velocity twist: [xdot, ydot, zdot, wx, wy, yawdot]
  const double xdot = -w_p_r_in_r(0);
  const double ydot = w_p_r_in_r(1);
  const double yawdot = w_p_r_in_r(5);
  // Slip proxy
  constexpr double kAlphaV = 0.4;  // must match ALPHA_V in elm_ds_from_graph.py
  const double v_filtered = kAlphaV * prev_command->linear.x + (1.0 - kAlphaV) * command->linear.x;
  const double slip_proxy = xdot - v_filtered;  // xdot = w_p_r_in_r(0), already computed above

  // Last commanded steering angle
  const double psi = command->angular.z;

  // Same ordering as python
  std::array<float, 8> inputs_arr{
      static_cast<float>(r_p_r_inp.x()),
      static_cast<float>(r_p_r_inp.y()),
      static_cast<float>(yaw),
      static_cast<float>(yawdot),
      static_cast<float>(xdot),
      static_cast<float>(ydot),
      static_cast<float>(slip_proxy),
      static_cast<float>(psi),
  };

  auto inputs_tensor = torch::tensor(torch::ArrayRef<float>(inputs_arr.data(), inputs_arr.size()))
                           .unsqueeze(0).to(device);  // (1,8)

  return inputs_tensor;
}

}  // namespace

ELMErrorPredictor::ELMErrorPredictor(
    const std::string& model_path,
    bool use_gpu)
    : impl_(std::make_unique<Impl>()) {
  if (use_gpu) {
    if (torch::cuda::is_available()) {
      impl_->device = torch::kCUDA;
    } else {
      CLOG(WARNING, "path_planning")
          << "ELMErrorPredictor: CUDA requested but not available, "
             "falling back to CPU.";
    }
  }

  try {
    impl_->model = torch::jit::load(model_path);
  } catch (const c10::Error& e) {
    throw std::runtime_error(
        "ELMErrorPredictor: failed to load model from " + model_path +
        ": " + e.what());
  }

  impl_->model.to(impl_->device);
  impl_->model.eval();

  CLOG(INFO, "path_planning")
      << "ELMErrorPredictor: loaded model from " << model_path
      << ", device = " << impl_->device;
}
ELMErrorPredictor::~ELMErrorPredictor() = default;

float ELMErrorPredictor::predictError(
    const RobotState::Ptr& robot_state, const Command::Ptr& command, const Command::Ptr& prev_command) {

  using Stopwatch = common::timing::Stopwatch<>;
  std::vector<std::unique_ptr<Stopwatch>> timer;
  std::vector<std::string> clock_str;
  clock_str.push_back("ELMErrorPredictor::predictError: ");
  timer.push_back(std::make_unique<Stopwatch>());
  clock_str.push_back("ELMErrorPredictor::input_setup: ");
  timer.push_back(std::make_unique<Stopwatch>());
  clock_str.push_back("ELMErrorPredictor::forward_pass: ");
  timer.push_back(std::make_unique<Stopwatch>());

  timer[0]->start();
  timer[1]->start();

  torch::NoGradGuard no_grad;

  std::vector<torch::jit::IValue> inputs{getELMInputs(robot_state, command, prev_command, impl_->device)};

  torch::Tensor output;
  try {
    // Model output: (1, T, 3)
    output = impl_->model.forward(inputs).toTensor().cpu();
  } catch (const c10::Error& e) {
    CLOG(ERROR, "path_planning")
        << "ELMErrorPredictor: forward pass failed: " << e.what();
    return 0.0;
  }
  timer[2]->stop();

  timer[0]->stop();
  CLOG(DEBUG, "path_planning") << "Dump timing info: ";
  for (size_t i = 0; i < clock_str.size(); i++) {
    CLOG(DEBUG, "path_planning") << clock_str[i] << timer[i]->count() << "ms";
  }

  auto out = output.squeeze(0);  // (1,)
  const double pred_error = * out.data_ptr<float>();

  return pred_error;
}

}  // namespace path_planning
}  // namespace vtr
