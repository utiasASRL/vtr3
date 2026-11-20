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
 * \file gp.hpp
 * \author Luka Antonyshyn, Autonomous Space Robotics Lab (ASRL)
 */


#include "bicycle.hpp"

#include <Eigen/Cholesky>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

// GP disturbance model for the bicycle, following Ostafew et al. (ICRA 2014) and their
// implementation (asrl path_tracker_mpc, MpcNominalModel):
//   x_{k+1} = f_nom(x_k, u_k, u_{k-1}) + dt * R(theta_k) g(a_k)
// where g is a rate expressed in the robot frame at k.

namespace lbnmpc {

constexpr int kNumFeat = 6;
using Feat = Eigen::Matrix<double, kNumFeat, 1>;
using Mat3F = Eigen::Matrix<double, 3, kNumFeat>;

using Mat23 = Eigen::Matrix<double, 2, 3>;

/// Indices into the GP input vector a_k. Follows extract_disturbance_dependencies() in the
/// original implementation, without the current commands or the measured yaw rate (see features()).
enum FeatIdx : int {
  kDistAlongPath = 0,  // distance along the path (m)
  kVActKm1 = 1,        // measured speed at x_k
  kSteerCmdKm1 = 2,    // previous steering command
  kVCmdKm1 = 3,        // previous speed command
  kHeadErr = 4,        // heading relative to the path vertex ahead
  kLatErr = 5,         // lateral offset relative to the path vertex ahead
};

/// Position of x along the path: distance along the path, heading and lateral error relative to
/// the first path vertex the robot has not yet passed (computeInterpolatedDesiredPoseNew /
/// computeDistAlongPath in the original implementation).
struct PathErrors {
  double s = 0.0;       // distance along the path
  double e_head = 0.0;  // heading relative to the vertex ahead
  double e_lat = 0.0;   // lateral offset in the frame of the vertex ahead
};

/// vertices / vertex_s: path vertex poses (in the frame x is in) and their distances along the
/// path, in path order. D (optional) is d[e_head, e_lat]/dx; s is not differentiated, as in the
/// original. along (optional) is x's along-track offset from that vertex (<= 0 before it) and idx
/// (optional) its index.
inline PathErrors pathErrors(const State& x, const std::vector<State>& vertices,
                             const std::vector<double>& vertex_s, Mat23* D = nullptr,
                             double* along = nullptr, std::size_t* idx = nullptr) {
  PathErrors e;
  if (vertices.empty()) {
    if (D) D->setZero();
    if (along) *along = 0.0;
    if (idx) *idx = 0;
    return e;
  }
  // First vertex the robot has not passed; the last one if it has passed them all
  std::size_t i = 0;
  for (; i + 1 < vertices.size(); ++i) {
    const State& v = vertices[i];
    if (std::cos(v(2)) * (x(0) - v(0)) + std::sin(v(2)) * (x(1) - v(1)) <= 0.0) break;
  }
  const State& v = vertices[i];
  const double c = std::cos(v(2)), sn = std::sin(v(2));
  const double dx = x(0) - v(0), dy = x(1) - v(1);
  const double a = c * dx + sn * dy;
  e.s = (i < vertex_s.size() ? vertex_s[i] : 0.0) + a;
  e.e_head = wrapAngle(x(2) - v(2));
  e.e_lat = -sn * dx + c * dy;
  if (D) *D << 0.0, 0.0, 1.0,
               -sn, c, 0.0;
  if (along) *along = a;
  if (idx) *idx = i;
  return e;
}

/// Velocity over the step x_p -> x from finite differences of poses, as v_{k-1} is defined in
/// Ostafew et al. (2014, Sec. V-A). The linear speed is signed by projecting the displacement
/// onto the heading of x_p, so it stays differentiable and handles reversing.
/// Dx / Dxp (optional) are the Jacobians with respect to x and x_p.
inline Input finiteDifferenceVelocity(const State& x_p, const State& x, double dt,
                                      Mat23* Dx = nullptr, Mat23* Dxp = nullptr) {
  const double c = std::cos(x_p(2)), s = std::sin(x_p(2));
  const double dx = x(0) - x_p(0), dy = x(1) - x_p(1);
  if (Dx) *Dx << c / dt, s / dt, 0.0,
                 0.0, 0.0, 1.0 / dt;
  if (Dxp) *Dxp << -c / dt, -s / dt, (-s * dx + c * dy) / dt,
                   0.0, 0.0, -1.0 / dt;
  return Input((c * dx + s * dy) / dt, wrapAngle(x(2) - x_p(2)) / dt);
}

/// a_k = [s, v_act, steer_cmd_km1, v_cmd_km1, e_head, e_lat] (see FeatIdx), where
/// m_p = (v, omega) is the measured velocity at x and u_p = (v, steer) the previous command.
/// Deviates from Ostafew et al. (2014, Eq. 4) by leaving out
///  - the current input u: under a smooth feedback controller u is almost fully determined by
///    u_p and m_p, so the data cannot identify how g depends on u on its own, and the GP's slope
///    in u ends up cancelling or inverting the nominal steering response. The immediate effect
///    of u comes from f.
///  - the measured yaw rate: the yaw target is close to (measured yaw rate - nominal yaw rate), so
///    the GP learns to pass it through. That predicts the first step well but halves the steering
///    response over the horizon, compounds on its own predictions, and feeds yaw-rate noise into
///    the plan; without it the GP learns the location- and command-dependent disturbance instead.
inline Feat features(const PathErrors& e, const Input& m_p, const Input& u_p) {
  Feat z;
  z << e.s, m_p(0), u_p(1), u_p(0), e.e_head, e.e_lat;
  return z;
}

/// Squared-exponential kernel with ARD lengthscales
struct SEKernel {
  Feat inv_ell2 = Feat::Ones();  // 1 / lengthscale^2
  double sf2 = 1.0;              // signal variance

  static SEKernel make(const Feat& ell, double sf2) {
    SEKernel k;
    k.inv_ell2 = ell.array().square().inverse().matrix();
    k.sf2 = sf2;
    return k;
  }
  double operator()(const Feat& a, const Feat& b) const {
    return sf2 * std::exp(-0.5 * ((a - b).array().square() * inv_ell2.array()).sum());
  }
};

/// Single-output GP regression (posterior mean, its gradient, and variance).
class ScalarGP {
 public:
  ScalarGP() = default;
  ScalarGP(const SEKernel& k, double sn2) : k_(k), sn2_(sn2) {}

  /// Fit to N inputs Z and targets y. O(N^3) Cholesky; alpha = (K + sn^2 I)^-1 y
  void fit(const std::vector<Feat>& Z, const Eigen::VectorXd& y) {
    Z_ = Z;
    const int n = static_cast<int>(Z.size());
    if (n == 0) {
      alpha_.resize(0);
      return;
    }
    Eigen::MatrixXd K(n, n);
    for (int i = 0; i < n; ++i) {
      K(i, i) = k_.sf2 + sn2_;
      for (int j = 0; j < i; ++j) K(i, j) = K(j, i) = k_(Z[i], Z[j]);
    }
    llt_.compute(K);
    alpha_ = llt_.solve(y);
  }

  /// Posterior mean mu(z) = k*(z)^T alpha, and optionally d mu / d z
  double mean(const Feat& z, Feat* grad = nullptr) const {
    double mu = 0.0;
    if (grad) grad->setZero();
    for (std::size_t i = 0; i < Z_.size(); ++i) {
      const Feat d = z - Z_[i];
      const double ki = k_.sf2 * std::exp(-0.5 * (d.array().square() * k_.inv_ell2.array()).sum());
      mu += alpha_(i) * ki;
      if (grad) *grad -= (alpha_(i) * ki) * (k_.inv_ell2.array() * d.array()).matrix();
    }
    return mu;
  }

  /// Posterior variance (not used by the nominal LB-NMPC cost; useful for the
  /// robust/min-max variants, or for gating how much you trust the GP)
  double variance(const Feat& z) const {
    if (Z_.empty()) return k_.sf2;
    Eigen::VectorXd ks(Z_.size());
    for (std::size_t i = 0; i < Z_.size(); ++i) ks(i) = k_(z, Z_[i]);
    return std::max(0.0, k_.sf2 - llt_.matrixL().solve(ks).squaredNorm());
  }

  int size() const { return static_cast<int>(Z_.size()); }

 private:
  SEKernel k_;
  double sn2_ = 1e-4;
  std::vector<Feat> Z_;
  Eigen::VectorXd alpha_;
  Eigen::LLT<Eigen::MatrixXd> llt_;
};

/// One recorded transition: features and the model residual.
struct Experience {
  Feat z;
  Eigen::Vector3d y;  // [dx/dt, dy/dt, dtheta/dt] model error rate, in the robot frame at x
};

/// Model error rate of a measured transition over dt, in the robot frame at x
/// (compute_disturbance_from_state in the original), matching constructInputTargetsPairs() in
/// fit_disturbance_gp.py. The nominal model is integrated over the measured dt.
inline Eigen::Vector3d residual(KinematicBicycle m, const State& x, const Input& u,
                                const Input& u_p, const State& x_next, double dt) {
  m.dt = dt;
  State r = x_next - m.step(x, u, u_p);
  r(2) = wrapAngle(r(2));
  const double c = std::cos(x(2)), s = std::sin(x(2));
  return Eigen::Vector3d(c * r(0) + s * r(1), -s * r(0) + c * r(1), r(2)) / dt;
}

/// Hyperparameters for each output [x, y, yaw]; these are what fit_disturbance_gp.py writes.
struct DisturbanceGPParams {
  std::array<Feat, 3> ell{Feat::Ones(), Feat::Ones(), Feat::Ones()};  // ARD lengthscales
  Eigen::Vector3d sf2{4e-4, 4e-4, 4e-4};                            // signal variance
  Eigen::Vector3d sn2{1.6e-5, 1.6e-5, 9e-6};                        // noise variance
};

/// Vector disturbance model: 3 independent scalar GPs over a shared local training set.
class DisturbanceGP {
 public:
  using Params = DisturbanceGPParams;

  explicit DisturbanceGP(const Params& p = Params()) : p_(p) {}

  bool active() const { return gp_[0].size() > 0; }
  int localSize() const { return gp_[0].size(); }
  const Params& params() const { return p_; }

  /// Refit the GPs on a local set of experiences 
  void fit(const std::vector<Experience>& data) {
    std::vector<Feat> Z;
    Z.reserve(data.size());
    for (const auto& e : data) Z.push_back(e.z);
    for (int o = 0; o < 3; ++o) {
      Eigen::VectorXd y(data.size());
      for (std::size_t i = 0; i < data.size(); ++i) y(i) = data[i].y(o);
      gp_[o] = ScalarGP(SEKernel::make(p_.ell[o], p_.sf2(o)), p_.sn2(o));
      gp_[o].fit(Z, y);
    }
  }

  /// Disturbance g(z) and optionally dg/dz (3 x kNumFeat).
  Eigen::Vector3d eval(const Feat& z, Mat3F* Dz = nullptr) const {
    Eigen::Vector3d g;
    for (int o = 0; o < 3; ++o) {
      Feat gr;
      g(o) = gp_[o].mean(z, Dz ? &gr : nullptr);
      if (Dz) Dz->row(o) = gr.transpose();
    }
    return g;
  }

  /// Predictive std per output (diagnostics).
  Eigen::Vector3d stddev(const Feat& z) const {
    return Eigen::Vector3d(std::sqrt(gp_[0].variance(z)), std::sqrt(gp_[1].variance(z)),
                           std::sqrt(gp_[2].variance(z)));
  }

 private:
  Params p_;
  ScalarGP gp_[3];
};

}  // namespace lbnmpc
