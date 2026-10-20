#pragma once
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
 * \file bicycle.hpp
 * \author Luka Antonyshyn, Autonomous Space Robotics Lab (ASRL)
 */
// Nominal discrete-time kinematic bicycle model with analytic Jacobians.
#include <Eigen/Dense>
#include <cmath>

namespace lbnmpc {

using State = Eigen::Vector3d;              // [px, py, theta]
using Input = Eigen::Vector2d;              // [v, delta]  (speed, steering angle)
using Mat3 = Eigen::Matrix3d;
using Mat32 = Eigen::Matrix<double, 3, 2>;
using Mat2 = Eigen::Matrix2d;

inline double wrapAngle(double a) { return std::atan2(std::sin(a), std::cos(a)); }

struct KinematicBicycle {
  double L = 0.65;         // wheelbase [m]
  double dt = 0.25;        // control period [s]
  double alpha_v = 0.4;    // lag on speed
  double alpha_psi = 0.9;  // lag on steering

  /// Lagged inputs seen by the vehicle
  Input effective(const Input& u, const Input& u_p) const {
    return Input(alpha_v * u_p(0) + (1 - alpha_v) * u(0),
                 alpha_psi * u_p(1) + (1 - alpha_psi) * u(1));
  }

  /// x_{k+1} = f(x_k, u_k, u_{k-1})
  State step(const State& x, const Input& u, const Input& u_p, Mat3* A = nullptr,
             Mat32* B = nullptr, Mat32* Bp = nullptr) const {
    const double c = std::cos(x(2)), s = std::sin(x(2));
    const Input ue = effective(u, u_p);
    const double v = ue(0), td = std::tan(ue(1));
    State xn(x(0) + dt * v * c, x(1) + dt * v * s, x(2) + dt * v * td / L);
    if (A) {
      A->setIdentity();
      (*A)(0, 2) = -dt * v * s;
      (*A)(1, 2) = dt * v * c;
    }
    if (B || Bp) {
      // d x+ / d [ve, de], then chain through the lag
      const double cd = std::cos(ue(1));
      Mat32 Be = Mat32::Zero();
      Be(0, 0) = dt * c;
      Be(1, 0) = dt * s;
      Be(2, 0) = dt * td / L;
      Be(2, 1) = dt * v / (L * cd * cd);
      if (B) *B = Be * Eigen::Vector2d(1 - alpha_v, 1 - alpha_psi).asDiagonal();
      if (Bp) *Bp = Be * Eigen::Vector2d(alpha_v, alpha_psi).asDiagonal();
    }
    return xn;
  }

  Input measured(const Input& u, const Input& u_p, Mat2* Du = nullptr, Mat2* Dp = nullptr) const {
    const Input ue = effective(u, u_p);
    const double v = ue(0), td = std::tan(ue(1)), cd = std::cos(ue(1));
    if (Du || Dp) {
      Mat2 De;  // d m / d [ve, de]
      De << 1.0, 0.0,
            td / L, v / (L * cd * cd);
      if (Du) *Du = De * Eigen::Vector2d(1 - alpha_v, 1 - alpha_psi).asDiagonal();
      if (Dp) *Dp = De * Eigen::Vector2d(alpha_v, alpha_psi).asDiagonal();
    }
    return Input(v, v * td / L);
  }
};

}  // namespace lbnmpc
