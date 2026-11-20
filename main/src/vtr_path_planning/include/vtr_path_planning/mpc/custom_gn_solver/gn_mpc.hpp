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
 * \file gn_mpc.hpp
 * \author Luka Antonyshyn, Autonomous Space Robotics Lab (ASRL)
 */
 
#include "bicycle.hpp"
#include "gp.hpp"

#include <algorithm>
#include <limits>
#include <vector>

// Gauss-Newton (damped, projected) NMPC for the bicycle with a GP in the loop.
namespace lbnmpc {

struct MpcParams {
  int N = 15;                              // horizon length
  Eigen::Vector3d q{1.0, 20.0, 2.0};       // weights: [longitudinal, lateral, heading] error
  Eigen::Vector2d r{0.05, 0.05};           // weights on u
  Eigen::Vector2d r_acc{2.0, 10.0};        // weights on (u_k - u_{k-1})
  Input u_min{0.0, -0.5};
  Input u_max{1.5, 0.5};
  Input du_max{std::numeric_limits<double>::infinity(),
               std::numeric_limits<double>::infinity()};  // max |u_k - u_{k-1}| per step
  int max_iters = 8;
  double lambda = 1e-6;                    // Levenberg-Marquardt damping
  double rel_tol = 1e-6;                   // stop when relative cost decrease < rel_tol
  int max_line_search = 10;
};

/// Reference over the horizon: x has N+1 entries (x[0] unused).
struct Horizon {
  std::vector<State> x;
  std::vector<State> vertices;
  std::vector<double> vertex_s;  // distance along the path of each vertex
  std::vector<double> w;
  std::vector<Input> u_lb;
  std::vector<Input> u_ub;
};

struct MpcSolution {
  std::vector<Input> U;   // optimal inputs u_0..u_{N-1}
  std::vector<State> X;   // predicted states x_0..x_N
  double cost = 0.0;
  int iters = 0;
};

class GaussNewtonMpc {
 public:
  GaussNewtonMpc(const KinematicBicycle& model, const MpcParams& p, const DisturbanceGP* gp = nullptr)
      : m_(model), p_(p), gp_(gp) {}

  const MpcParams& params() const { return p_; }

  /// Learned prediction model x+ = f_nom(x,u,u_p) + dt R(theta) g(a) and its Jacobians, with g
  /// the model error rate in the robot frame (f_x_linearizedUncertainty in the original).
  /// As in the original, no derivatives are taken through the distance along the path or the
  /// speed inputs; g depends on neither u nor the measured yaw rate, so d x+ / d u is the nominal
  /// model's and d x+ / d m_p is zero (see features()).
  State predict(const State& x, const Input& u, const Input& u_p, const Input& m_p,
                const std::vector<State>& vertices, const std::vector<double>& vertex_s,
                Mat3* A = nullptr, Mat32* B = nullptr, Mat32* Bp = nullptr,
                Mat32* Bm = nullptr) const {
    State xn = m_.step(x, u, u_p, A, B, Bp);
    if (Bm) Bm->setZero();
    if (gp_ && gp_->active()) {
      const bool jac = A || Bp || Bm;
      Mat23 De;
      const PathErrors e = pathErrors(x, vertices, vertex_s, &De);
      Mat3F Dz;
      const Eigen::Vector3d g = gp_->eval(features(e, m_p, u_p), jac ? &Dz : nullptr);
      const double c = std::cos(x(2)), s = std::sin(x(2));
      Mat3 R;
      R << c, -s, 0, s, c, 0, 0, 0, 1;
      xn += m_.dt * R * g;
      if (A) {
        Mat3 dRg = Mat3::Zero();  // d(R g)/d theta
        dRg(0, 2) = -s * g(0) - c * g(1);
        dRg(1, 2) = c * g(0) - s * g(1);
        Eigen::Matrix<double, 3, 2> Dzerr;
        Dzerr << Dz.col(kHeadErr), Dz.col(kLatErr);
        *A += m_.dt * (dRg + R * Dzerr * De);
      }
      if (Bp) Bp->col(1) += m_.dt * R * Dz.col(kSteerCmdKm1);
    }
    return xn;
  }

  /// Stacked weighted residual r(U) (7N) and, if J != nullptr, dr/dU (7N x 2N)
  std::vector<State> evaluate(const State& x0, const Input& u_prev, const Input& m0,
                              const Horizon& ref, const Eigen::VectorXd& U,
                              Eigen::VectorXd* r, Eigen::MatrixXd* J) const {
    const int N = p_.N;
    const Eigen::Vector3d sq = p_.q.cwiseSqrt();
    const Eigen::Vector2d sr = p_.r.cwiseSqrt();
    const Eigen::Vector2d srd = p_.r_acc.cwiseSqrt();

    r->resize(7 * N);
    if (J) J->setZero(7 * N, 2 * N);
    std::vector<State> X(N + 1);
    X[0] = x0;
    Eigen::MatrixXd dX = Eigen::MatrixXd::Zero(3, 2 * N);      // d x_k / d U
    Eigen::MatrixXd dX_prev = Eigen::MatrixXd::Zero(3, 2 * N); // d x_{k-1} / d U

    for (int k = 0; k < N; ++k) {
      const Input uk = U.segment<2>(2 * k);
      const Input up = (k == 0) ? u_prev : Input(U.segment<2>(2 * k - 2));

      // Velocity at x_k: measured at k = 0, otherwise the finite difference of the predicted
      // poses (Ostafew et al. 2014, Sec. V-A), so it follows the learned model, not the nominal one
      Input mk = m0;
      Mat23 Mx, Mxp;  // d m_k / d x_k, d m_k / d x_{k-1}
      if (k > 0) {
        mk = finiteDifferenceVelocity(X[k - 1], X[k], m_.dt, J ? &Mx : nullptr, J ? &Mxp : nullptr);
      }

      Mat3 A;
      Mat32 B, Bp, Bm;
      X[k + 1] = predict(X[k], uk, up, mk, ref.vertices, ref.vertex_s, J ? &A : nullptr, J ? &B : nullptr,
                         J ? &Bp : nullptr, J ? &Bm : nullptr);
      if (J) {
        // dx_{k+1}/dU = A_k dx_k/dU + Bm_k (Mx_k dx_k/dU + Mxp_k dx_{k-1}/dU) + B_k e_k + Bp_k e_{k-1}
        Eigen::MatrixXd dX_next = A * dX;
        if (k > 0) dX_next += Bm * (Mx * dX + Mxp * dX_prev);
        dX_next.middleCols<2>(2 * k) += B;
        if (k > 0) dX_next.middleCols<2>(2 * k - 2) += Bp;
        dX_prev = dX;
        dX = dX_next;
      }

      // Tracking error expressed in the reference path frame to match the Casadi implementation
      const State& xr = ref.x[k + 1];
      const double c = std::cos(xr(2)), s = std::sin(xr(2));
      Mat3 E;
      E << c, s, 0, -s, c, 0, 0, 0, 1;
      State e = X[k + 1] - xr;
      e(2) = wrapAngle(e(2));

      const double sw = ref.w.empty() ? 1.0 : std::sqrt(ref.w[k]);
      const int row = 7 * k;
      r->segment<3>(row) = sw * (sq.asDiagonal() * (E * e));
      r->segment<2>(row + 3) = sw * sr.cwiseProduct(uk);
      r->segment<2>(row + 5) = sw * srd.cwiseProduct(uk - up);

      if (J) {
        J->block(row, 0, 3, 2 * (k + 1)) = sw * sq.asDiagonal() * E * dX.leftCols(2 * (k + 1));
        J->block<2, 2>(row + 3, 2 * k) = sw * sr.asDiagonal();
        J->block<2, 2>(row + 5, 2 * k) = sw * srd.asDiagonal();
        if (k > 0) J->block<2, 2>(row + 5, 2 * k - 2) = -sw * Eigen::Matrix2d(srd.asDiagonal());
      }
    }
    return X;
  }

  /// Solve from state x0 (with measured velocity m0), given the previously applied
  /// input and previous solution for warm start
  MpcSolution solve(const State& x0, const Input& u_prev, const Input& m0, const Horizon& ref,
                    const std::vector<Input>& U_warm) const {
    const int N = p_.N;
    Eigen::VectorXd U(2 * N);
    for (int k = 0; k < N; ++k) U.segment<2>(2 * k) = U_warm[k];
    // Project onto valid space, instead of formally enforcing constraints
    project(U, u_prev, ref);

    Eigen::VectorXd r, r_try;
    Eigen::MatrixXd J;
    std::vector<State> X = evaluate(x0, u_prev, m0, ref, U, &r, &J);
    double cost = r.squaredNorm();

    int it = 0;
    for (; it < p_.max_iters; ++it) {
      Eigen::MatrixXd H = J.transpose() * J;
      H.diagonal().array() += p_.lambda;
      const Eigen::VectorXd g = J.transpose() * r;
      const Eigen::VectorXd dU = -H.ldlt().solve(g);

      // Projected backtracking line search
      double alpha = 1.0, cost_try = cost;
      Eigen::VectorXd U_try;
      bool accepted = false;
      for (int ls = 0; ls < p_.max_line_search; ++ls, alpha *= 0.5) {
        U_try = U + alpha * dU;
        project(U_try, u_prev, ref);
        evaluate(x0, u_prev, m0, ref, U_try, &r_try, nullptr);
        cost_try = r_try.squaredNorm();
        if (cost_try < cost) {
          accepted = true;
          break;
        }
      }
      if (!accepted) break;

      const double rel = (cost - cost_try) / std::max(cost, 1e-12);
      U = U_try;
      X = evaluate(x0, u_prev, m0, ref, U, &r, &J);
      cost = r.squaredNorm();
      if (rel < p_.rel_tol) {
        ++it;
        break;
      }
    }

    MpcSolution sol;
    sol.U.resize(N);
    for (int k = 0; k < N; ++k) sol.U[k] = U.segment<2>(2 * k);
    sol.X = std::move(X);
    sol.cost = cost;
    sol.iters = it;
    return sol;
  }

 private:
  void project(Eigen::VectorXd& U, const Input& u_prev, const Horizon& ref) const {
    Input prev = u_prev;
    for (int k = 0; k < p_.N; ++k) {
      const Input lo = ref.u_lb.empty() ? p_.u_min : ref.u_lb[k];
      const Input hi = ref.u_ub.empty() ? p_.u_max : ref.u_ub[k];
      for (int i = 0; i < 2; ++i) {
        double& v = U(2 * k + i);
        v = std::clamp(v, prev(i) - p_.du_max(i), prev(i) + p_.du_max(i));
        v = std::clamp(v, lo(i), hi(i));
      }
      prev = U.segment<2>(2 * k);
    }
  }

  KinematicBicycle m_;
  MpcParams p_;
  const DisturbanceGP* gp_;
};

}  // namespace lbnmpc
