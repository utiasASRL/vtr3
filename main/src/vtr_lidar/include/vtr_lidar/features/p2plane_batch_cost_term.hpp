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
 * \file p2plane_batch_cost_term.hpp
 * \author Wenda Zhao, Autonomous Space Robotics Lab (ASRL)
 *
 * \brief Batched lidar point-to-plane cost term for STEAM.
 *
 * Same cost and Gauss-Newton terms as one WeightedLeastSqCostTerm<3> with
 * p2pError per point (L2 loss), for many points at once. Points sharing a pose
 * T_ms form a group: the pose is evaluated once, the point terms are summed
 * in its 6x6 perturbation space, and the sum is chained to the state
 * variables once. This is exact, and avoids building an evaluator graph per
 * point.
 */
#pragma once

#include <algorithm>
#include <iterator>
#include <map>
#include <vector>

#include <Eigen/Core>

#include "lgmath.hpp"
#include "steam.hpp"

namespace vtr {
namespace lidar {

class P2PlaneBatchCostTerm : public steam::BaseCostTerm {
 public:
  using Ptr = std::shared_ptr<P2PlaneBatchCostTerm>;
  using ConstPtr = std::shared_ptr<const P2PlaneBatchCostTerm>;
  using PoseEvaluable = steam::Evaluable<lgmath::se3::Transformation>;

  /// One lidar correspondence.
  struct Point {
    Eigen::Vector3d query;      ///< measured point (sensor frame)
    Eigen::Vector3d reference;  ///< map point (map frame)
    Eigen::Matrix3d W;          ///< information matrix
  };

  /// For localization (LocalizationICPBatchModule): every point is matched
  /// with the one pose T_ms, so all points[begin, end) form one group. The
  /// points are copied once, into the term.
  static Ptr MakeShared(const PoseEvaluable::ConstPtr& T_ms,
                        const std::vector<Point>& points, 
                        const size_t begin,
                        const size_t end, 
                        const bool rm_ori = false) {
    return std::make_shared<P2PlaneBatchCostTerm>(T_ms, points, begin, end, rm_ori);
  }

  /// For odometry (OdometryICPBatchModule): points[k] uses the pose
  /// T_ms[pose_index[k]], for k in [begin, end). With trajectory estimation
  /// T_ms holds one pose per firing time, otherwise just the scan-end pose.
  /// Neighbouring points with the same pose form one group, so sort the
  /// points by pose_index first. The points are copied once, into the term.
  static Ptr MakeShared(const std::vector<PoseEvaluable::ConstPtr>& T_ms,
                        const std::vector<int>& pose_index,
                        const std::vector<Point>& points, 
                        const size_t begin,
                        const size_t end, 
                        const bool rm_ori = false) {
    return std::make_shared<P2PlaneBatchCostTerm>(T_ms, pose_index, points, begin, end, rm_ori);
  }

  /// Localization: one group, all points[begin, end) at the pose T_ms.
  P2PlaneBatchCostTerm(const PoseEvaluable::ConstPtr& T_ms,
                       const std::vector<Point>& points, 
                       const size_t begin,
                       const size_t end, 
                       const bool rm_ori = false)
      : groups_(1), rm_ori_(rm_ori) {
    name_ = "P2PlaneBatchCostTerm";
    groups_[0].T_ms = T_ms;
    groups_[0].points.assign(
      points.begin() + begin, 
      points.begin() + end);
  }

  /// Odometry: one group per run of points[begin, end) with the same pose.
  P2PlaneBatchCostTerm(const std::vector<PoseEvaluable::ConstPtr>& T_ms,
                       const std::vector<int>& pose_index,
                       const std::vector<Point>& points, 
                       const size_t begin,
                       const size_t end, 
                       const bool rm_ori = false)
      : rm_ori_(rm_ori) {
    name_ = "P2PlaneBatchCostTerm";
    for (size_t k = begin; k < end; ++k) {
      // a new group whenever the pose changes
      if (groups_.empty() || pose_index[k] != pose_index[k - 1]){
        Group g;
        g.T_ms = T_ms[pose_index[k]];
        g.points = std::vector<Point>();
        groups_.push_back(g);
      }
      groups_.back().points.push_back(points[k]);
    }
  }

  size_t numPoints() const {
    size_t n = 0;
    for (const auto& g : groups_) n += g.points.size();
    return n;
  }

  /** \brief sum_j 0.5 e_j^T W_j e_j (L2 loss, as the per-point terms) */
  double cost() const override {
    double cost = 0.0;
    for (const auto& g : groups_) {
      const Eigen::Matrix4d T = g.T_ms->value().matrix();
      const Eigen::Matrix3d C = T.block<3, 3>(0, 0);
      const Eigen::Vector3d r = T.block<3, 1>(0, 3);
      for (const auto& p : g.points) {
        const Eigen::Vector3d e = p.reference - (C * p.query + r);
        cost += 0.5 * e.dot(p.W * e);
      }
    }
    return cost;
  }

  void getRelatedVarKeys(KeySet& keys) const override {
    for (const auto& g : groups_) g.T_ms->getRelatedVarKeys(keys);
  }

  void buildGaussNewtonTerms(const steam::StateVector& state_vec,
                             steam::BlockSparseMatrix* approximate_hessian,
                             steam::BlockVector* gradient_vector) 
                             const override {
    // contributions of all groups, summed per state block (pair)
    std::map<unsigned int, Eigen::MatrixXd> b_blocks;
    std::map<std::pair<unsigned int, unsigned int>, Eigen::MatrixXd> A_blocks;

    // A batch is one cost term containing a chunk of points,
    // allowing STEAM to process multiple batches in parallel.
    //
    // Within each batch, points sharing the same pose T_ms
    // are organized into a group. Each group accumulates its
    // point contributions into a 6x6 H and a 6x1 grad before
    // propagating them to the state space.
    //
    // Localization: one pose per batch, hence one group.
    // Continuous-time odometry: potentially multiple poses
    // per batch, hence multiple groups.
    for (const auto& g : groups_) {
      if (!g.T_ms->active() || g.points.empty()) continue;

      // Compute points-to-pose Hessian and gradient contributions
      // pose once per group
      const auto node = g.T_ms->forward();
      const Eigen::Matrix4d T = node->value().matrix();
      const Eigen::Matrix3d C = T.block<3, 3>(0, 0);
      const Eigen::Vector3d r = T.block<3, 1>(0, 3);

      // sum of the point terms in the pose perturbation space
      Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
      Eigen::Matrix<double, 6, 1> grad = Eigen::Matrix<double, 6, 1>::Zero();
      Eigen::Matrix<double, 3, 6> J;
      // For point-to-plane cost, we follow the formulation as Jp2p^T*(nn^T)*Jp2p, 
      // where nn is the plane normal and Jp2p is the point-to-point Jacobian
      // point-to-point jacobian: J = -[I, -Tq^]
      J.leftCols<3>() = -Eigen::Matrix3d::Identity();
      for (const auto& p : g.points) {
        const Eigen::Vector3d Tq = C * p.query + r;
        const Eigen::Vector3d e = p.reference - Tq;
        // J = -[I, -Tq^] (= -point2fs(Tq), as P2PErrorEvaluator)
        J.rightCols<3>() = lgmath::so3::hat(Tq);
        if (rm_ori_) J.col(5).setZero();
        const Eigen::Matrix<double, 6, 3> JtW = J.transpose() * p.W;
        H.noalias() += JtW * J;
        grad.noalias() += JtW * e;
      }

      // Compute the Jacobians of the pose w.r.t. the state variables, once per group
      // follow the coding style in "weighted_least_sq_cost_term.hpp"
      steam::Jacobians jacobian_container;
      g.T_ms->backward(Eigen::Matrix<double, 6, 6>::Identity(), node,
                       jacobian_container);
      const auto &jacobians = jacobian_container.get();

      // Get map keys into a vector for sorting
      std::vector<steam::StateKey> keys;
      keys.reserve(jacobians.size());
      std::transform(jacobians.begin(), jacobians.end(), std::back_inserter(keys),
                     [](const auto &pair) { return pair.first; });

      // For each jacobian
      for (size_t i = 0; i < keys.size(); i++) {
        const auto &key1 = keys.at(i);
        const auto &jac1 = jacobians.at(key1);

        // Get the key and state range affected
        unsigned int blkIdx1 = state_vec.getStateBlockIndex(key1);

        // Calculate terms needed to update the right-hand-side
        // Apply the batch computed gradient to the right-hand side of the system
        Eigen::MatrixXd newGradTerm = (-1) * jac1.transpose() * grad;
        // Accumulate the right-hand side of this term (written once below)
        auto it_b = b_blocks.find(blkIdx1);
        if (it_b == b_blocks.end()) {
          // create a new block if it does not exist
          b_blocks.emplace(blkIdx1, newGradTerm);
        } else {
          // accumulate into the existing block if it already exists
          it_b->second += newGradTerm;
        }

        // For each jacobian (in upper half)
        for (size_t j = i; j < keys.size(); j++) {
          const auto &key2 = keys.at(j);
          const auto &jac2 = jacobians.at(key2);

          // Get the key and state range affected
          unsigned int blkIdx2 = state_vec.getStateBlockIndex(key2);

          // Calculate terms needed to update the Gauss-Newton left-hand side
          unsigned int row, col;
          const Eigen::MatrixXd newHessianTerm = [&]() -> Eigen::MatrixXd {
            if (blkIdx1 <= blkIdx2) {
              row = blkIdx1;
              col = blkIdx2;
              // Apply the batch computed Hessian to the left-hand side of the system
              return jac1.transpose() * H * jac2;
            } else {
              row = blkIdx2;
              col = blkIdx1;
              // Apply the batch computed Hessian to the left-hand side of the system
              return jac2.transpose() * H * jac1;
            }
          }();

          // Accumulate the left-hand side of this term (written once below)
          auto it_A = A_blocks.find(std::make_pair(row, col));
          if (it_A == A_blocks.end()) {
            A_blocks.emplace(std::make_pair(row, col), newHessianTerm);
          } else {
            it_A->second += newHessianTerm;
          }

        }  // end row loop
      }    // end column loop
    }      // end group loop

    // Update the right-hand side (thread critical), once per state block
    for (const auto &kv : b_blocks) {
#pragma omp critical(b_update)
      { gradient_vector->mapAt(kv.first) += kv.second; }
    }

    // Update the left-hand side (thread critical), once per state block 
    for (const auto &kv : A_blocks) {
      const unsigned int row = kv.first.first;
      const unsigned int col = kv.first.second;
      const Eigen::MatrixXd &hessianTerm = kv.second;
      
      steam::BlockSparseMatrix::BlockRowEntry &entry =
          approximate_hessian->rowEntryAt(row, col, true);

      omp_set_lock(&entry.lock);
      entry.data += hessianTerm;
      omp_unset_lock(&entry.lock);
    }
  }

 private:
  /// Points that share one pose T_ms (map <- sensor).
  struct Group {
    PoseEvaluable::ConstPtr T_ms;
    std::vector<Point> points;
  };

  std::vector<Group> groups_;
  bool rm_ori_ = false;
};

}  // namespace lidar
}  // namespace vtr
