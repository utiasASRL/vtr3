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
 * \file history_lookup_error_predictor.cpp
 * \author Luka Antonyshyn, Autonomous Space Robotics Lab (ASRL)
 */

#include "vtr_path_planning/error_predictors/history_lookup_error_predictor.hpp"
#include "vtr_path_planning/error_predictors/correction_utils.hpp"
#include "vtr_path_planning/mpc/mpc_common.hpp"

#include <vtr_storage/stream/message.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace vtr::path_planning {

namespace {
double wrapToPi(double angle) {
  angle = std::fmod(angle + M_PI, 2.0 * M_PI);
  if (angle <= 0.0) angle += 2.0 * M_PI;
  return angle - M_PI;
}

double yawOf(const lgmath::se3::Transformation& T) {
  const auto M = T.matrix();
  const double r00 = M(0, 0), r11 = M(1, 1), r22 = M(2, 2);
  const double r10 = M(1, 0), r01 = M(0, 1);
  const double cos_phi = std::clamp((r00 + r11 + r22 - 1.0) / 2.0, -1.0, 1.0);
  const double phi = std::acos(cos_phi);
  const double sinc = (std::abs(phi) < 1e-8) ? 1.0 : std::sin(phi) / phi;
  return 0.5 / sinc * (r10 - r01);
}

// A flat (dx, dy, dyaw) correction/error, in the teach-path/trunk frame
// Used to store past corrections for accumulator
struct Correction {
  double dx = 0.0;
  double dy = 0.0;
  double dyaw = 0.0;

  static Correction fromTransform(const lgmath::se3::Transformation& T) {
    return {T.r_ba_ina()(0), T.r_ba_ina()(1), yawOf(T)};
  }

  Correction operator+(const Correction& o) const {
    return {dx + o.dx, dy + o.dy, dyaw + o.dyaw};
  }
};

Correction interpolate(const Correction& a, const Correction& b, double interp) {
  return {a.dx + interp * (b.dx - a.dx), a.dy + interp * (b.dy - a.dy),
          a.dyaw + interp * (b.dyaw - a.dyaw)};
}

std::optional<Correction> accumulateCorrections(
    const std::vector<std::array<double, 3>>& errs) {
  if (errs.empty()) return std::nullopt;
  Correction sum;
  for (const auto& [dx, dy, dyaw] : errs) sum = sum + Correction{dx, dy, dyaw};
  return sum;
}

// Recover TF from correction type above
lgmath::se3::Transformation toTransform(const Correction& c) {
  Eigen::Matrix3d C_ba = Eigen::Matrix3d::Identity();
  C_ba(0, 0) = std::cos(c.dyaw);  C_ba(0, 1) = -std::sin(c.dyaw);
  C_ba(1, 0) = std::sin(c.dyaw);  C_ba(1, 1) = std::cos(c.dyaw);
  const Eigen::Vector3d r_ba_ina(c.dx, c.dy, 0.0);
  return lgmath::se3::Transformation(C_ba, r_ba_ina);
}
}  // namespace

HistoryLookupErrorPredictor::HistoryLookupErrorPredictor(HistoryLookupMode mode,
                                                       const tactic::GraphBase::Ptr& graph,
                                                       bool invert_correction,
                                                       bool lateral_only_correction,
                                                       bool use_lateral_heading_error)
    : mode_(mode),
      graph_(graph),
      invert_correction_(invert_correction),
      lateral_only_correction_(lateral_only_correction),
      use_lateral_heading_error_(use_lateral_heading_error) {
  const char* mode_str =
      mode_ == HistoryLookupMode::PreviousRepeat ? "PreviousRepeat"
      : mode_ == HistoryLookupMode::Accumulating ? "Accumulating"
      : mode_ == HistoryLookupMode::PathTrackingError ? "PathTrackingError"
      : "KNearestNeighbour";
  CLOG(INFO, "path_planning")
      << "HistoryLookupErrorPredictor: mode = " << mode_str
      << ", invert_correction = " << invert_correction_
      << ", lateral_only_correction = " << lateral_only_correction_
      << ", use_lateral_heading_error = " << use_lateral_heading_error_
      << ", graph = " << (graph_ ? "set" : "null");
}

HistoryLookupErrorPredictor::~HistoryLookupErrorPredictor() = default;

std::optional<lgmath::se3::Transformation>
HistoryLookupErrorPredictor::lookupLastRepeatError(
    const tactic::VertexId& teach_vid, uint32_t max_major_id) const {
  if (!graph_ || !graph_->contains(teach_vid)) return std::nullopt;

  const auto neighbours = graph_->neighbors(teach_vid);
  CLOG(DEBUG, "path_planning") << "Looking up max major id" << max_major_id;
  for (auto it = neighbours.rbegin(); it != neighbours.rend(); ++it) {
    if (it->majorId() > max_major_id) continue;
    const tactic::EdgeId edge_id(teach_vid, *it);
    if (!graph_->contains(edge_id)) continue;
    const auto edge = graph_->at(edge_id);
    // Filter teach edges
    if (!edge->isSpatial()) continue;
    const auto T = edge->T();
    return lgmath::se3::Transformation(invert_correction_ ? T.inverse() : T);
  }
  return std::nullopt;
}

std::vector<std::pair<uint32_t, lgmath::se3::Transformation>>
HistoryLookupErrorPredictor::lookupLastRepeatErrors(
    const tactic::VertexId& teach_vid, int num_repeats) const {
  std::vector<std::pair<uint32_t, lgmath::se3::Transformation>> errs;
  if (!graph_ || !graph_->contains(teach_vid)) return errs;

  uint32_t max_major_id = std::numeric_limits<uint32_t>::max();
  for (int i = 0; i < num_repeats; ++i) {
    const auto neighbours = graph_->neighbors(teach_vid);
    std::optional<uint32_t> found_major_id;
    std::optional<lgmath::se3::Transformation> found_T;
    for (auto it = neighbours.rbegin(); it != neighbours.rend(); ++it) {
      if (it->majorId() > max_major_id) continue;
      const tactic::EdgeId edge_id(teach_vid, *it);
      if (!graph_->contains(edge_id)) continue;
      const auto edge = graph_->at(edge_id);
      if (!edge->isSpatial()) continue;
      const auto T = edge->T();
      found_major_id = it->majorId();
      found_T = lgmath::se3::Transformation(invert_correction_ ? T.inverse() : T);
      break;
    }
    if (!found_major_id.has_value()) break;  // no more prior runs at this vertex
    errs.emplace_back(*found_major_id, *found_T);
    if (*found_major_id == 0) break;  // can't go further back
    max_major_id = *found_major_id - 1;
  }
  return errs;
}

std::pair<double, double> HistoryLookupErrorPredictor::calculateLateralHeadingError(
    const lgmath::se3::Transformation& T_w_pose,
    const lgmath::se3::Transformation& T_w_ref) {
  const double x = T_w_pose.r_ab_inb()(0);
  const double y = T_w_pose.r_ab_inb()(1);
  const double theta = lgmath::so3::rot2vec(T_w_pose.C_ba())(2);

  const double x_ref = T_w_ref.r_ab_inb()(0);
  const double y_ref = T_w_ref.r_ab_inb()(1);
  const double theta_ref = lgmath::so3::rot2vec(T_w_ref.C_ba())(2);

  // Signed lateral (cross-track) error assuming locally linear-ish
  const double dx = x - x_ref;
  const double dy = y - y_ref;
  const double lateral_error = -std::sin(theta_ref) * dx + std::cos(theta_ref) * dy;

  // Heading error, wrapped to (-pi, pi]
  const double heading_error = wrapToPi(theta - theta_ref);

  return {lateral_error, heading_error};
}

std::array<double, 3> HistoryLookupErrorPredictor::correctionFromLookup(
    const lgmath::se3::Transformation& T, unsigned teach_sid,
    const tactic::LocalizationChain::Ptr& chain,
    const lgmath::se3::Transformation& T_w_ref) const {
  if (!use_lateral_heading_error_) {
    const auto c = Correction::fromTransform(T);
    return {c.dx, c.dy, c.dyaw};
  }
  const auto T_w_repeat = chain->pose(teach_sid) * T;
  const auto [lateral_error, heading_error] =
      calculateLateralHeadingError(T_w_repeat, T_w_ref);
  return {0.0, lateral_error, heading_error};
}

ErrorTrend HistoryLookupErrorPredictor::classifyTrend(
    const std::vector<double>& history) {
  const size_t window = std::min(kTrendWindow, history.size() - 1);
  if (window < 1) return ErrorTrend::Unknown;

  int improving = 0, worsening = 0;
  for (size_t i = history.size() - window; i < history.size(); ++i) {
    const double prev = history[i - 1];
    const double curr = history[i];
    const double denom = std::abs(prev) > 1e-9 ? std::abs(prev) : 1e-9;
    const double rel_change = (curr - prev) / denom;
    if (rel_change <= -kPlateauRelTol) {
      ++improving;
    } else if (rel_change >= kPlateauRelTol) {
      ++worsening;
    }
  }
  if (improving > 0 && worsening == 0) return ErrorTrend::Improving;
  if (worsening > 0 && improving == 0) return ErrorTrend::Worsening;
  return ErrorTrend::Plateaued;
}

std::vector<std::array<double, 3>> HistoryLookupErrorPredictor::predictError(
    const RobotState& robot_state,
    const tactic::Timestamp& curr_time,
    std::vector<lgmath::se3::Transformation>& reference_poses,
    const lgmath::se3::Transformation& T_p_r_extp,
    bool apply_correction,
    PredictorInputSnapshot* /*input_snapshot*/) {
  std::vector<std::array<double, 3>> corrections(reference_poses.size(), {0.0, 0.0, 0.0});
  if (reference_poses.empty() || !graph_) return corrections;

  auto& chain = robot_state.chain.ptr();
  const auto [stamp, w_p_r_in_r, T_p_r, T_w_p, T_w_v_odo, T_r_v_odo,
              curr_sid] = getChainInfo(*chain);


  // Use the live/repeat-run vertex here, not chain->sequence()[curr_sid]
  // (which is the teach/trunk-side sequence and always has majorId() == 0)
  // -- otherwise this transition check can never fire more than once.
  const tactic::VertexId curr_vid = chain->petioleVertexId();
  if (!current_major_id_.has_value() || curr_vid.majorId() != *current_major_id_) {
    if (repeat_error_count_ > 0) {
      repeat_mean_error_history_.push_back(repeat_error_sum_ / repeat_error_count_);
      error_trend_ = classifyTrend(repeat_mean_error_history_);
      if (error_trend_ == ErrorTrend::Improving || error_trend_ == ErrorTrend::Unknown) {
        ++active_window_k_;
      }
      // Plateaued/Worsening: freeze active_window_k_ at its current value.
      const char* trend_str =
          error_trend_ == ErrorTrend::Improving ? "Improving"
          : error_trend_ == ErrorTrend::Worsening ? "Worsening"
          : error_trend_ == ErrorTrend::Plateaued ? "Plateaued"
          : "Unknown";
      CLOG(DEBUG, "path_planning")
          << "HistoryLookupErrorPredictor: repeat " << repeat_count_
          << " (major id " << *current_major_id_ << ") mean error = "
          << repeat_mean_error_history_.back() << ", trend = " << trend_str
          << ", active_window_k = " << active_window_k_;
    }
    repeat_error_sum_ = 0.0;
    repeat_error_count_ = 0;
    current_major_id_ = curr_vid.majorId();
    ++repeat_count_;
    // Latch the non-accumulating lookup bound once, on the first repeat
    if (repeat_count_ == 1) {
      repeat_start_max_major_id_ = *current_major_id_ > 0
          ? *current_major_id_ - 1
          : std::numeric_limits<uint32_t>::max();
    }
    CLOG(DEBUG, "path_planning")
        << "HistoryLookupErrorPredictor: starting repeat " << repeat_count_
        << " (major id " << *current_major_id_
        << "), non-accumulating lookup bound = " << repeat_start_max_major_id_;
  }

  unsigned last_sid = curr_sid;
  for (size_t i = 0; i < reference_poses.size(); ++i) {
    const lgmath::se3::Transformation T_wr = T_w_p * reference_poses[i];
    const auto segment = findClosestSegment(T_wr, chain, last_sid);
    last_sid = segment.start_sid;

    double interp = 0.0;
    const auto T_w_teach_ref = interpolatePath(T_wr, chain->pose(segment.start_sid),
                    chain->pose(segment.end_sid), interp);
    interp = std::clamp(interp, 0.0, 1.0);

    const tactic::VertexId start_vid = chain->sequence()[segment.start_sid];
    const tactic::VertexId end_vid = chain->sequence()[segment.end_sid];

    std::optional<Correction> err;
    if (use_lateral_heading_error_) {
      std::optional<Correction> corr_start, corr_end;
      if (mode_ == HistoryLookupMode::Accumulating) {
        std::vector<std::array<double, 3>> start_raw, end_raw;
        for (const auto& [major_id, T] : lookupLastRepeatErrors(start_vid, active_window_k_)) {
          const auto c = Correction::fromTransform(T);
          start_raw.push_back({c.dx, c.dy, c.dyaw});
        }
        for (const auto& [major_id, T] : lookupLastRepeatErrors(end_vid, active_window_k_)) {
          const auto c = Correction::fromTransform(T);
          end_raw.push_back({c.dx, c.dy, c.dyaw});
        }
        corr_start = accumulateCorrections(start_raw);
        corr_end = accumulateCorrections(end_raw);
      } else {
        const auto T_start = lookupLastRepeatError(start_vid, repeat_start_max_major_id_);
        const auto T_end = lookupLastRepeatError(end_vid, repeat_start_max_major_id_);
        if (T_start.has_value()) corr_start = Correction::fromTransform(*T_start);
        if (T_end.has_value()) corr_end = Correction::fromTransform(*T_end);
      }
      if (!corr_start.has_value() && !corr_end.has_value()) continue;  // cold start

      const lgmath::se3::Transformation T_w_expected_start =
          corr_start.has_value()
              ? chain->pose(segment.start_sid) * toTransform(*corr_start)
              : chain->pose(segment.start_sid);
      const lgmath::se3::Transformation T_w_expected_end =
          corr_end.has_value()
              ? chain->pose(segment.end_sid) * toTransform(*corr_end)
              : chain->pose(segment.end_sid);
      const auto T_w_expected =
          interpolatePoses(interp, T_w_expected_start, T_w_expected_end);

      const auto [lateral_error, heading_error] =
          calculateLateralHeadingError(T_w_expected, T_w_teach_ref);
      err = Correction{0.0, lateral_error, heading_error};
    } else {
      std::optional<Correction> err_start, err_end;
      if (mode_ == HistoryLookupMode::Accumulating) {
        std::vector<std::array<double, 3>> start_corrections, end_corrections;
        for (const auto& [major_id, T] : lookupLastRepeatErrors(start_vid, active_window_k_))
          start_corrections.push_back(correctionFromLookup(T, segment.start_sid, chain, T_w_teach_ref));
        for (const auto& [major_id, T] : lookupLastRepeatErrors(end_vid, active_window_k_))
          end_corrections.push_back(correctionFromLookup(T, segment.end_sid, chain, T_w_teach_ref));
        err_start = accumulateCorrections(start_corrections);
        err_end = accumulateCorrections(end_corrections);
      } else {
        const auto T_start = lookupLastRepeatError(start_vid, repeat_start_max_major_id_);
        const auto T_end = lookupLastRepeatError(end_vid, repeat_start_max_major_id_);
        if (T_start.has_value()) {
          const auto c = correctionFromLookup(*T_start, segment.start_sid, chain, T_w_teach_ref);
          err_start = Correction{c[0], c[1], c[2]};
        }
        if (T_end.has_value()) {
          const auto c = correctionFromLookup(*T_end, segment.end_sid, chain, T_w_teach_ref);
          err_end = Correction{c[0], c[1], c[2]};
        }
      }

      if (err_start.has_value() && err_end.has_value()) {
        err = interpolate(*err_start, *err_end, interp);
      } else if (err_start.has_value()) {
        err = err_start;
      } else if (err_end.has_value()) {
        err = err_end;
      }
    }
    if (!err.has_value()) continue;  // cold start: no prior repeat here yet

    corrections[i] = {err->dx, err->dy, err->dyaw};
    repeat_error_sum_ += std::hypot(err->dx, err->dy);
    ++repeat_error_count_;
    if (apply_correction) {
      reference_poses[i] = applyLateralPoseCorrection(reference_poses[i], err->dx, err->dy, err->dyaw);
    }
  }
  return corrections;
}

}  // namespace vtr::path_planning
