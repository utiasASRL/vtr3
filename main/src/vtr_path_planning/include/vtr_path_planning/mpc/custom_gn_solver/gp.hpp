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

// GP disturbance model g(x,u) for the bicycle, in the style of Ostafew et al. (ICRA 2014):
//   x_{k+1} = f_nom(x_k, u_k, u_{k-1}) + g(z_k)

namespace lbnmpc {

constexpr int kNumFeat = 9;
using Feat = Eigen::Matrix<double, kNumFeat, 1>;
using Mat39 = Eigen::Matrix<double, 3, kNumFeat>;

/// Pose of x relative to the nearest (by Euclidean distance) of the given path
/// vertices, as the GP pose input is defined in Ostafew et al. (2014, Fig. 4)
inline State relativeToNearestVertex(const State& x, const std::vector<State>& vertices,
                                     Mat3* D = nullptr) {
  if (vertices.empty()) {
    if (D) D->setIdentity();
    return x;
  }
  std::size_t best = 0;
  double best_d2 = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < vertices.size(); ++i) {
    const double d2 = (x.head<2>() - vertices[i].head<2>()).squaredNorm();
    if (d2 < best_d2) {
      best_d2 = d2;
      best = i;
    }
  }
  const State& v = vertices[best];
  const double c = std::cos(v(2)), s = std::sin(v(2));
  Mat3 Rt;
  Rt << c, s, 0, -s, c, 0, 0, 0, 1;
  if (D) *D = Rt;
  State rel = Rt * (x - v);
  rel(2) = wrapAngle(rel(2));
  return rel;
}

/// z = [x(3), m_p(2), u(2), u_p(2)], where x is the pose relative to the nearest
/// path vertex, m_p is the measured velocity at x
/// and u_p the previous input
inline Feat features(const State& x, const Input& m_p, const Input& u, const Input& u_p) {
  Feat z;
  z << x, m_p, u, u_p;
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

  /// Posterior mean mu(z) = k*(z)^T alpha, and optionally d mu / d z.
  /// For the SE kernel: d k(z, z_i)/dz = -k(z, z_i) * Lambda^-1 (z - z_i).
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
  /// robust/min-max variants, or for gating how much you trust the GP).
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
  Eigen::Vector3d y;  // [d_x, d_y, d_theta] in the same (path) frame as x
};

/// Residual between a measured transition and the nominal model, matching
/// constructInputTargetsPairs() in fit_disturbance_gp.py.
inline Eigen::Vector3d residual(const KinematicBicycle& m, const State& x, const Input& u,
                                const Input& u_p, const State& x_next) {
  State r = x_next - m.step(x, u, u_p);
  r(2) = wrapAngle(r(2));
  return r;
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

  /// Refit the GPs on a local set of experiences (selected by the caller, e.g.
  /// by nearby vertex / velocity bin). An empty set deactivates the GP.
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

  /// Disturbance g(z) and optionally dg/dz (3 x 9).
  Eigen::Vector3d eval(const Feat& z, Mat39* Dz = nullptr) const {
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
