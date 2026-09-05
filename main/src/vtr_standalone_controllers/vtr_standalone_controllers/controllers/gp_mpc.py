#!/usr/bin/env python3

# Copyright 2026, Autonomous Space Robotics Lab (ASRL)
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Python reimplementation of the GP-augmented NMPC path tracker described in
Ostafew, Schoellig & Barfoot, "Learning-based Nonlinear Model Predictive
Control to Improve Vision-based Mobile Robot Path Tracking" (ICRA 2014),
and refined in the IJRR 2016 follow-up ("Robust Constrained Learning-based
NMPC enabling reliable mobile robot path tracking").

Design choices, relative to that paper and this repo's earlier CasADi/IPOPT
port (bicycle_gp_dist_solver_pt.py) and C++ port
(bicycle_mpc_disturbance_model_path_tracker.cpp):
  - Solver: scipy.optimize.least_squares (multiple-shooting NLLS), not
    CasADi/IPOPT -- IPOPT solve times were untenable for this application,
    and a hand-rolled NLLS was judged not worth building when scipy already
    provides one.
  - GP: a local/sparse GP (nearest-n_local-points, masked kernel + a
    precomputed alpha = K^-1 g, same trick as bicycle_gp_dist_solver_pt.py)
    rather than a full GP over all data -- necessary for real-time solves.
  - Binning: experiences are binned by (trunk vertex ID, commanded-velocity
    bin), matching the ICRA 2014 paper's Section V-C ("experiences were
    binned at each path vertex by commanded velocity ... drawn from the
    bins at nearby path vertices based on commanded velocity") -- an earlier
    version of this file binned by vertex only, but that let a GP fit on
    e.g. steady ~0.9 m/s data get queried during a 1.0-1.5 m/s regime at the
    same vertex, producing large, sign-swinging extrapolated corrections the
    MPC then trusted (observed in practice: aggressive path-departure late
    in a run once commanded speed diverged from the training regime).
  - Neighbor search: per the IJRR 2016 paper's Section 4.2/5.2, when the
    current (vertex, velocity-bin)'s own bin doesn't have n_local samples
    yet, the local window is filled from a fixed +/-5-vertex neighborhood
    (c_vertex=5, an 11-vertex window) AT THE SAME velocity bin, rather than
    a global pool, a strictly-per-vertex (uncorrected-until-populated)
    policy, or mixing across velocity bins (which is the failure mode above).
    This also reproduces the ICRA 2014 paper's Fig. 13/14 zero-disturbance
    behavior for an out-of-distribution query "for free": if no (vertex,
    vbin) within the neighborhood has any data, valid_mask is all-zero and
    the disturbance is definitionally zero -- no separate confidence/variance
    mechanism is used for this (the paper explicitly does not use GP
    variance either: "we do not make use of the variance information in our
    controller", Section IV-B).
  - Hyperparameters (length scales, sigma_f2, sigma_n2) are fit ONCE
    globally across all accumulated data, matching fit_disturbance_gp.py --
    only the training *data* used to build each query's local window/alpha
    is vertex-specific, not the kernel hyperparameters themselves.
  - v_k_m1 (GP_INPUTS): per the paper's ak = (xk, vk-1, uk, uk-1), vk-1 is
    the ACTUAL/measured previous velocity, distinct from uk-1 (commanded).
    This is now sourced from linear_vel/angular_vel (real odometry twist)
    in compute_command -- an earlier version of this file assigned it from
    self._u_km1 (commanded) instead, collapsing v_k_m1 and u_k_m1 into the
    same signal for the GP's entire history, which made a deadman-inactive
    stretch (commanded velocity nonzero, robot not actually moving)
    indistinguishable from normal operation to the model.
"""

import os
import csv
import time
import warnings
from collections import deque

import numpy as np
import pandas as pd
import yaml
from geometry_msgs.msg import Twist
from scipy.optimize import least_squares
import sklearn.gaussian_process as gp
from sklearn.gaussian_process.kernels import ConstantKernel, RBF, WhiteKernel
from sklearn.exceptions import ConvergenceWarning

from vtr_standalone_controllers.controllers.fbl_mpc import yaw_from_quaternion
from vtr_standalone_controllers.controllers.base_controller import (
    BaseController, TimingLogger, RowLogger, make_timing_log_path,
)

GP_INPUTS = ["x_k[0]", "x_k[1]", "x_k[2]", "v_k_m1[0]", "v_k_m1[1]",
             "u_k[0]", "u_k[1]", "u_k_m1[0]", "u_k_m1[1]"]
OBSERVED_STATE = ["x_k_p1[0]", "x_k_p1[1]", "x_k_p1[2]"]
GP_DIM_NAMES = ["x", "y", "yaw"]
N_GP_INPUTS = len(GP_INPUTS)


def velocity_bin(v_cmd, bin_resolution):
  """Matches bicycle_mpc_disturbance_model_path_tracker.cpp's velocityBin:
  floor(v_cmd / bin_resolution), an integer bin index for commanded linear
  velocity. Same resolution/floor semantics kept for parity with that
  reference implementation and the ICRA 2014 paper's binning scheme."""
  return int(np.floor(v_cmd / bin_resolution))


def nominal_kinematic_model(x, u, u_km1, dt, alpha_v=0.4, alpha_psi=0.9, L=0.65):
  weighted_v = alpha_v * u_km1[0] + (1 - alpha_v) * u[0]
  weighted_psi = alpha_psi * u_km1[1] + (1 - alpha_psi) * u[1]
  theta = x[2]
  dx = dt * np.array([
      weighted_v * np.cos(theta),
      weighted_v * np.sin(theta),
      weighted_v / L * np.tan(weighted_psi),
  ])
  return x + dx


def so2_error(ref_theta, theta):
  return np.arctan2(np.sin(theta - ref_theta), np.cos(theta - ref_theta))


def compute_gp_alpha(A_local, g_local, valid_mask, length_scales, sigma_f2, sigma_n2):
  A_ell = A_local / length_scales
  sq_norms = np.sum(A_ell ** 2, axis=1)
  K = sigma_f2 * np.exp(-0.5 * (sq_norms[:, None] + sq_norms[None, :] - 2 * A_ell @ A_ell.T))
  mask_outer = np.outer(valid_mask, valid_mask)
  K = K * mask_outer
  K = K + sigma_n2 * np.diag(valid_mask) + np.diag(1.0 - valid_mask)
  g_masked = g_local * valid_mask
  return np.linalg.solve(K, g_masked)


def gp_predict_mean(a_query, A_local, valid_mask, length_scales, sigma_f2, alpha):
  A_ell = A_local / length_scales
  q_ell = a_query / length_scales
  sq_norms = np.sum(A_ell ** 2, axis=1)
  q_sq_norm = np.sum(q_ell ** 2)
  k_star = sigma_f2 * np.exp(-0.5 * (q_sq_norm + sq_norms - 2 * A_ell @ q_ell)) * valid_mask
  return float(k_star @ alpha)


def gp_predict_mean_and_grad(a_query, A_local, valid_mask, length_scales, sigma_f2, alpha):
  A_ell = A_local / length_scales
  q_ell = a_query / length_scales
  sq_norms = np.sum(A_ell ** 2, axis=1)
  q_sq_norm = np.sum(q_ell ** 2)
  k_star = sigma_f2 * np.exp(-0.5 * (q_sq_norm + sq_norms - 2 * A_ell @ q_ell)) * valid_mask
  mean = float(k_star @ alpha)
  # (A_ell - q_ell): (n_local, p); weight each row by alpha_i * k_star_i, sum, divide by length_scales.
  weights = alpha * k_star
  grad = (weights[:, None] * (A_ell - q_ell)).sum(axis=0) / length_scales
  return mean, grad


def gp_predict_mean_and_grad_batched(a_query, A_ell_stack, sq_norms_stack, valid_mask,
                                      length_scales_stack, sigma_f2_stack, alpha_stack):
  """Vectorized gp_predict_mean_and_grad over the leading (n_dims,) axis of the
  per-dim GP blocks, replacing n_dims separate Python calls (each redoing
  A_local/length_scales from scratch) with one batched numpy computation.
  A_ell_stack/sq_norms_stack are precomputed once per gp_block (see
  _precompute_gp_block), not per query, since A_local/length_scales are
  constant across all rollout steps and solver iterations within one solve.
  """
  # Plain broadcasted elementwise ops throughout (no einsum/@) -- these arrays
  # are tiny (n_dims=3, n_local<=~50, input_size=9), so BLAS/einsum dispatch
  # overhead dominates actual FLOPs; this matters a lot on weak-single-core /
  # reference-BLAS platforms (e.g. Jetson) where that overhead is much larger
  # than on a desktop with OpenBLAS/MKL.
  # q_ell_stack, k_star_stack: (n_dims, n_local)
  q_ell_stack = a_query[None, :] / length_scales_stack
  q_sq_norms = np.sum(q_ell_stack ** 2, axis=1)
  # cross[d, n] = sum_p A_ell_stack[d, n, p] * q_ell_stack[d, p]
  cross = np.sum(A_ell_stack * q_ell_stack[:, None, :], axis=2)
  k_star_stack = (sigma_f2_stack[:, None]
                  * np.exp(-0.5 * (q_sq_norms[:, None] + sq_norms_stack - 2 * cross))
                  * valid_mask[None, :])
  mean = np.sum(k_star_stack * alpha_stack, axis=1)
  weights = alpha_stack * k_star_stack  # (n_dims, n_local)
  # (A_ell_stack - q_ell_stack[:, None, :]): (n_dims, n_local, p)
  grad = np.sum(weights[:, :, None] * (A_ell_stack - q_ell_stack[:, None, :]), axis=1) / length_scales_stack
  return mean, grad


def nominal_kinematic_model_and_jac(x, u, u_km1, dt, alpha_v=0.4, alpha_psi=0.9, L=0.65):
  weighted_v = alpha_v * u_km1[0] + (1 - alpha_v) * u[0]
  weighted_psi = alpha_psi * u_km1[1] + (1 - alpha_psi) * u[1]
  theta = x[2]
  cos_t, sin_t = np.cos(theta), np.sin(theta)
  sec2_psi = 1.0 / np.cos(weighted_psi) ** 2  # d/dpsi[tan(psi)] = sec^2(psi)

  f = x + dt * np.array([
      weighted_v * cos_t,
      weighted_v * sin_t,
      weighted_v / L * np.tan(weighted_psi),
  ])

  df_dx = np.eye(3)
  df_dx[0, 2] = -dt * weighted_v * sin_t
  df_dx[1, 2] = dt * weighted_v * cos_t
  # df[2]/dx[2] = 0 (theta doesn't affect the yaw-rate term)

  df_du = np.zeros((3, 2))
  dv_du0 = (1 - alpha_v)
  dpsi_du1 = (1 - alpha_psi)
  df_du[0, 0] = dt * dv_du0 * cos_t
  df_du[1, 0] = dt * dv_du0 * sin_t
  df_du[2, 0] = dt * dv_du0 / L * np.tan(weighted_psi)
  df_du[2, 1] = dt * weighted_v / L * dpsi_du1 * sec2_psi

  df_dukm1 = np.zeros((3, 2))
  dv_dukm1_0 = alpha_v
  dpsi_dukm1_1 = alpha_psi
  df_dukm1[0, 0] = dt * dv_dukm1_0 * cos_t
  df_dukm1[1, 0] = dt * dv_dukm1_0 * sin_t
  df_dukm1[2, 0] = dt * dv_dukm1_0 / L * np.tan(weighted_psi)
  df_dukm1[2, 1] = dt * weighted_v / L * dpsi_dukm1_1 * sec2_psi

  return f, df_dx, df_du, df_dukm1


class GPMPCBicycleController(BaseController):

  def __init__(self, params: dict, logger=None):
    super().__init__(params, logger=logger)

    self._dt = params.get("dt", 0.25)
    self._wheelbase = params.get("L", 0.65)
    self._N = params.get("N", 15)
    self._alpha_v = params.get("alpha_v", 0.4)
    self._alpha_psi = params.get("alpha_psi", 0.9)

    self._q_lat = params.get("q_lat", 5.0)
    self._q_lon = params.get("q_lon", 5.0)
    self._q_theta = params.get("q_theta", 0.5)
    self._r1 = params.get("r1", 0.0)
    self._r2 = params.get("r2", 0.0)
    # Acceleration-rate soft cost, matching Acc_R1/Acc_R2 in the CasADi bicycle
    # solvers (bicycle_solver_pt.py / bicycle_gp_dist_solver_pt.py): penalizes
    # (u_k - u_{k-1})^T diag(acc_r1, acc_r2) (u_k - u_{k-1}) at every step.
    self._acc_r1 = params.get("acc_r1", 0.0)
    self._acc_r2 = params.get("acc_r2", 0.0)
    # Hard acceleration bound, matching lin_acc_max/ang_acc_max in
    # casadi_path_planners.cpp: |u_k - u_{k-1}| <= acc_max * dt. Only
    # enforceable as a true box bound at k=0 (see _solve_mpc), where u_{-1}
    # is the fixed, already-applied previous command rather than a decision
    # variable.
    self._lin_acc_max = params.get("lin_acc_max", np.inf)
    self._ang_acc_max = params.get("ang_acc_max", np.inf)
    self._v_bounds = tuple(params.get("v_bounds", (0.0, 2.0)))
    self._psi_bounds = tuple(params.get("psi_bounds", (
        -params.get("max_steering_angle", np.radians(30)),
        params.get("max_steering_angle", np.radians(30)),
    )))
    self._max_nfev = params.get("max_nfev", 50)
    # least_squares' convergence tolerances -- scipy's defaults (~1e-8) are
    # far tighter than a real-time controller needs: the accepted solution
    # only has to be good enough for one control cycle before being
    # re-solved next cycle (warm-started from self._U_prev, already close
    # to optimal). Profiling showed solve time is dominated by
    # gp_predict_mean_and_grad_batched, called once per rollout step per
    # solver iteration -- so fewer iterations (looser tolerances) is the
    # most direct lever on wall-clock solve time, independent of GP caching.
    self._ftol = params.get("ftol", 1e-3)
    self._xtol = params.get("xtol", 1e-3)
    self._gtol = params.get("gtol", 1e-3)

    # Local-GP-window / (vertex, velocity)-binning parameters (see module docstring).
    self._n_local = params.get("n_local", 50)
    self._c_vertex = params.get("c_vertex", 5)   # +-vertices searched when a bin is sparse
    self._c_bin = params.get("c_bin", 4)         # max experiences kept per (vertex, vbin) bin (FIFO)
    # Commanded-velocity bin width [m/s] for the binning key -- see velocity_bin().
    # Matches bicycle_mpc_disturbance_model_path_tracker.cpp's dist_model.bin_resolution.
    self._bin_resolution = params.get("bin_resolution", 0.1)
    # Minimum MEASURED linear velocity [m/s] required to log a training row.
    # Guards against contaminating the GP with near-zero-displacement rows
    # collected while the deadman switch is inactive (commanded velocity
    # nonzero and ramping, but the robot isn't actually moving) -- observed
    # in practice as a large, spurious learned x-disturbance at low vertex
    # IDs. Gated on measured speed (v in compute_command), not commanded,
    # since commanded velocity is exactly what stays nonzero in that failure
    # mode.
    self._min_vel = params.get("min_vel", 0.05)

    self._gp_param_path = params.get("gp_param_path", "")
    self._data_path = params.get("gp_data_path", "")
    self._num_restarts = params.get("gp_num_restarts", 0)
    self._disable_gp = params.get("disable_gp", False)

    # Gates the per-control-cycle logger.info() calls only (buffered training
    # row, first-step GP disturbance) -- one-time init/fit/shutdown logs and
    # warnings always fire regardless. On the real robot this is the useful
    # per-cycle trace; in gp_mpc_sim.py it's thousands of lines/trial of pure
    # noise, so the sim harness passes verbose_logging=False.
    self._verbose_logging = params.get("verbose_logging", True)

    # dict[dim -> {"length_scales", "sigma_f2", "sigma_n2"}], shared across
    # all (vertex, vbin) bins -- only the training data pooled per query is
    # (vertex, vbin)-specific.
    self._gp_hyperparams = None
    # dict[(vertex_id, velocity_bin) -> deque[(a_k, g_hat)]], each deque capped at c_bin.
    self._vertex_bins = {}
    # dict[(vertex_id, velocity_bin) -> gp_block], memoizing _precompute_gp_block's
    # O(n_local^3) alpha solve. Valid ONLY while (2*c_vertex+1)*c_bin <= n_local
    # -- i.e. the local window's nearest-n_local trim never actually discards a
    # candidate, so the block is a pure function of the (vertex, vbin) key (+
    # _vertex_bins content), not of the per-cycle query_a used to rank
    # candidates by distance. See _precompute_gp_block/_get_local_window.
    # Entries within c_vertex of a vertex that gets new data (at that same
    # velocity bin) are evicted precisely in _add_experience (NOT a blanket
    # clear -- _add_experience runs every compute_command cycle via
    # _log_training_row, so clearing everything here would defeat this cache).
    self._gp_block_cache = {}
    self._data_rows = []  # buffered training rows, flushed to self._data_path

    # Fixed n_local-sized, all-invalid gp_block -- returned by _precompute_gp_block
    # whenever there's no real cached block (GP unfit, disabled, or a cache
    # miss), instead of None. gp_predict_mean_and_grad_batched multiplies every
    # k_star term by valid_mask, so an all-zero valid_mask predicts exactly
    # zero disturbance regardless of A_ell_stack/alpha_stack content -- but it
    # runs through the SAME O(n_local) batched call as a real block, rather
    # than a separate near-zero-cost early-return. Keeps per-cycle MPC solve
    # time constant across the GP's whole lifecycle (before any fit exists,
    # while disabled, and at steady state), instead of cheap-until-first-fit
    # then suddenly paying the real cost once a block gets cached.
    self._default_gp_block = {
        "valid_mask": np.zeros(self._n_local),
        "length_scales_stack": np.ones((len(GP_DIM_NAMES), N_GP_INPUTS)),
        "sigma_f2_stack": np.zeros(len(GP_DIM_NAMES)),
        "alpha_stack": np.zeros((len(GP_DIM_NAMES), self._n_local)),
        "A_ell_stack": np.zeros((len(GP_DIM_NAMES), self._n_local, N_GP_INPUTS)),
        "sq_norms_stack": np.zeros((len(GP_DIM_NAMES), self._n_local)),
    }

    self._u_km1 = None      # control applied last cycle
    self._v_km1_meas = None  # measured velocity from the previous cycle, for u_km1_blend

    # Rolling history of (timestamp, vertex_id, x0, u_k, u_km1, v_km1_meas) tuples, one
    # appended per cycle, used ONLY to build training rows spaced ~self._dt apart in real
    # elapsed time -- NOT self._dt/cycle-count apart. The control loop itself runs at
    # control_period_ms (~0.1s here), far faster than self._dt (0.25s, deliberately kept
    # matching the cadence the rest of the GP/disturbance pipeline's data was collected
    # at -- see nominal_kinematic_model's dt param). Pairing x_k straight from consecutive
    # 0.1s-apart cycles against a model that assumes 0.25s of elapsed motion made the
    # nominal model overpredict forward displacement by ~2.5x every single training row,
    # which the GP then "learned" as a large, spurious, roughly velocity-proportional
    # negative x-disturbance -- see scripts/resample_training_data.py's docstring for the
    # full derivation (confirmed directly against logged timestamps: measured control loop
    # dt was ~0.1s dead on, matching control_period_ms, not self._dt). _log_training_row is
    # now built from this buffer by interpolating the pose ~self._dt seconds before now,
    # instead of from whatever the immediately preceding cycle happened to be.
    self._history = []
    # Seconds of history to retain -- a little more than self._dt so there's always a
    # bracketing pair to interpolate between; trimmed each cycle in compute_command.
    self._history_horizon = self._dt + 1.0
    # Accumulates time spent inside compute_gp_predicted_disturbance(_and_jac)
    # across one _solve_mpc call, for the "GPEval" timing-log breakdown --
    # reset at the start of each _solve_mpc, read/logged in compute_command.
    self._gp_eval_time_accum = 0.0
    self._U_prev = None     # warm-start control sequence (N, 2), shifted each cycle

    self.logger.info(
        f"[gp_mpc] init: gp_param_path='{self._gp_param_path}' "
        f"gp_data_path='{self._data_path}' n_local={self._n_local} "
        f"c_vertex={self._c_vertex} c_bin={self._c_bin} bin_resolution={self._bin_resolution} "
        f"min_vel={self._min_vel} disable_gp={self._disable_gp}")

    self._load_gp_from_previous_run()
    self._fit_gp_from_data()
    self._warm_gp_block_cache()

    timing_log_path = make_timing_log_path("~/vtr_timing_logs/GP_MPC/")
    self._timing_logger = TimingLogger(timing_log_path)
    self.logger.info(f"[gp_mpc] timing log: '{timing_log_path}'")

    # Diagnostic trajectory log: where does the controller believe the robot
    # is (path-frame x0, used by the solve) versus a continuous odometry-frame
    # pose (not vertex-relative, so it doesn't reset -- for visually judging
    # whether x0 tracks sane, continuous robot motion), plus the one-step-
    # ahead MPC prediction for the CURRENT cycle (so a zoomed-in single-step
    # comparison of predicted-vs-next-actual x0 is possible). See
    # scripts/plot_pose_trajectory.py.
    pose_log_path = make_timing_log_path("~/vtr_timing_logs/GP_MPC_pose/")
    self._pose_logger = RowLogger(pose_log_path, [
        "timestamp", "vertex_id",
        "x0_x", "x0_y", "x0_yaw",
        "odom_x", "odom_y", "odom_yaw",
        "pred_next_x", "pred_next_y", "pred_next_yaw",
        # Raw ingredients of pred_next (x0, u_k, u_km1, disturbance), logged
        # separately so pred_next can be recomputed offline under different
        # alpha_v/alpha_psi (or with the disturbance zeroed out) without
        # re-running the robot -- see scripts/plot_pose_trajectory.py's
        # --alpha-v override.
        "u_k_v", "u_k_psi", "u_km1_v", "u_km1_psi",
        "disturbance_x", "disturbance_y", "disturbance_yaw",
        # GP_INPUTS' v_k_m1 (measured previous velocity, distinct from
        # u_km1_v/psi which are commanded) and the k=0 lag-blend velocity
        # actually used by nominal_kinematic_model this cycle -- logged so a
        # run can directly confirm these differ from u_km1_v during e.g. a
        # deadman-inactive stretch, rather than just inferring it.
        "v_km1_meas_v", "v_km1_meas_psi", "u_km1_blend_v",
    ])
    self.logger.info(f"[gp_mpc] pose trajectory log: '{pose_log_path}'")

  # GP data management: (vertex, velocity)-bins, local window assembly, fitting

  def _add_experience(self, vertex_id, vbin, a_k, g_hat):
    key = (vertex_id, vbin)
    if key not in self._vertex_bins:
      self._vertex_bins[key] = deque(maxlen=self._c_bin)
    self._vertex_bins[key].append((a_k, g_hat))
    # New data invalidates any cached gp_block whose pooled window could
    # include this (vertex, vbin) -- i.e. every cached vertex within
    # c_vertex of it AT THIS SAME vbin, not just this exact key (see
    # _get_local_window's same-velocity-bin neighbor pooling). Precise (not
    # a blanket clear): _log_training_row calls this every compute_command
    # cycle, so clearing the whole cache here would defeat
    # _warm_gp_block_cache/_gp_block_cache entirely -- almost every entry
    # would miss on almost every cycle regardless of which one moved.
    for vid in range(vertex_id - self._c_vertex, vertex_id + self._c_vertex + 1):
      self._gp_block_cache.pop((vid, vbin), None)

  def _get_local_window(self, vertex_id, vbin):
    """Only ever called from _warm_gp_block_cache (bulk, at init/after a
    refit) -- never from the live control loop (see _precompute_gp_block's
    docstring: it's a pure cache lookup, no on-demand computation). Since
    there's no per-cycle query to rank candidates against here, a
    (vertex_id, vbin) window is only usable when every pooled candidate
    fits within n_local (exact=True); an overflowing window is skipped by
    the caller rather than trimmed by distance to some query."""
    pooled_a, pooled_g = [], []

    def pool_vertex(vid):
      bin_ = self._vertex_bins.get((vid, vbin))
      if bin_:
        for a, g in bin_:
          pooled_a.append(a)
          pooled_g.append(g)

    pool_vertex(vertex_id)
    radius = 0
    while len(pooled_a) < self._n_local and radius < self._c_vertex:
      radius += 1
      pool_vertex(vertex_id - radius)
      pool_vertex(vertex_id + radius)

    n_gp_dims = len(GP_DIM_NAMES)
    A_local = np.zeros((self._n_local, N_GP_INPUTS))
    G_local = np.zeros((self._n_local, n_gp_dims))
    valid_mask = np.zeros(self._n_local)

    # Whether every pooled candidate fit -- only then is the block safe to
    # cache by (vertex_id, vbin) alone (see _gp_block_cache); the caller
    # discards a non-exact result rather than trimming it down some way.
    exact = len(pooled_a) <= self._n_local

    if pooled_a and exact:
      pooled_a = np.array(pooled_a)
      pooled_g = np.array(pooled_g)
      n_take = len(pooled_a)
      A_local[:n_take] = pooled_a
      G_local[:n_take] = pooled_g
      valid_mask[:n_take] = 1.0

    return A_local, valid_mask, G_local, exact

  def _compute_gp_block(self, A_local, valid_mask, G_local):
    """The O(n_local^3) alpha solve + batching setup. Only ever called from
    _warm_gp_block_cache (bulk, at init/after a refit) -- see
    _precompute_gp_block's docstring."""
    n_dims = len(GP_DIM_NAMES)
    length_scales_stack = np.zeros((n_dims, N_GP_INPUTS))
    sigma_f2_stack = np.zeros(n_dims)
    alpha_stack = np.zeros((n_dims, self._n_local))
    for i, dim in enumerate(GP_DIM_NAMES):
      p = self._gp_hyperparams[dim]
      length_scales = np.atleast_1d(p["length_scales"])
      length_scales_stack[i] = length_scales
      sigma_f2_stack[i] = p["sigma_f2"]
      alpha_stack[i] = compute_gp_alpha(A_local, G_local[:, i], valid_mask,
                                         length_scales, p["sigma_f2"], p["sigma_n2"])

    # A_ell_stack/sq_norms_stack depend only on A_local and length_scales_stack,
    # both fixed for the whole _solve_mpc call -- precompute once here instead
    # of redoing them on every one of the O(N * max_nfev) per-step GP queries.
    A_ell_stack = A_local[None, :, :] / length_scales_stack[:, None, :]
    sq_norms_stack = np.sum(A_ell_stack ** 2, axis=2)

    return {
        "valid_mask": valid_mask,
        "length_scales_stack": length_scales_stack,
        "sigma_f2_stack": sigma_f2_stack,
        "alpha_stack": alpha_stack,
        "A_ell_stack": A_ell_stack,
        "sq_norms_stack": sq_norms_stack,
    }

  def _precompute_gp_block(self, vertex_id, vbin):
    """Pure cache lookup -- NEVER computes a gp_block on demand inside the
    control loop (that used to be an O(n_local^3) fallback on a cache miss,
    which showed up directly as a multi-hundred-ms PrecomputeGPBlock spike
    in the timing log). All (vertex_id, vbin) blocks are built ONLY in bulk
    by _warm_gp_block_cache, which runs at init/after each refit. A miss
    here means the vertex/vbin has no exact-fit cached block (not enough
    accumulated data yet, or (2*c_vertex+1)*c_bin > n_local for this key) --
    in either case the correct behavior is "no GP correction available this
    cycle", returned as _default_gp_block (all-invalid valid_mask, same
    n_local shape as a real block) rather than None, so the downstream
    gp_predict_mean_and_grad_batched call -- and therefore per-cycle MPC
    solve time -- costs the same whether or not a real block is cached.
    """
    if self._gp_hyperparams is None or self._disable_gp:
      return self._default_gp_block
    return self._gp_block_cache.get((vertex_id, vbin), self._default_gp_block)

  def _warm_gp_block_cache(self):
    """Precompute gp_blocks for every known (vertex_id, vbin) key, in bulk,
    at init/after each refit -- the ONLY place gp_blocks are ever computed
    (see _precompute_gp_block's docstring: the live control loop only ever
    looks the cache up, never computes into it). Only populates keys whose
    pooled window is exact (see _get_local_window) -- a key that overflows
    n_local is simply left uncached, meaning queries against it get no GP
    correction until a future refit (e.g. if c_bin/c_vertex/n_local change)
    makes it exact."""
    if self._gp_hyperparams is None or self._disable_gp:
      return
    n_cached = 0
    for vertex_id, vbin in list(self._vertex_bins.keys()):
      A_local, valid_mask, G_local, exact = self._get_local_window(vertex_id, vbin)
      if not exact or not np.any(valid_mask):
        continue
      self._gp_block_cache[(vertex_id, vbin)] = self._compute_gp_block(A_local, valid_mask, G_local)
      n_cached += 1
    self.logger.info(
        f"[gp_mpc] warmed gp_block cache for {n_cached}/{len(self._vertex_bins)} known (vertex, vbin) keys")

  def compute_gp_predicted_disturbance(self, gp_block, query_a):
    if gp_block is None:
      return np.zeros(len(GP_DIM_NAMES))
    t0 = time.perf_counter()
    mean, _ = gp_predict_mean_and_grad_batched(
        query_a, gp_block["A_ell_stack"], gp_block["sq_norms_stack"], gp_block["valid_mask"],
        gp_block["length_scales_stack"], gp_block["sigma_f2_stack"], gp_block["alpha_stack"])
    self._gp_eval_time_accum += time.perf_counter() - t0
    return mean

  def compute_gp_predicted_disturbance_and_jac(self, gp_block, query_a):
    n_dims = len(GP_DIM_NAMES)
    if gp_block is None:
      return np.zeros(n_dims), np.zeros((n_dims, N_GP_INPUTS))
    t0 = time.perf_counter()
    out, jac = gp_predict_mean_and_grad_batched(
        query_a, gp_block["A_ell_stack"], gp_block["sq_norms_stack"], gp_block["valid_mask"],
        gp_block["length_scales_stack"], gp_block["sigma_f2_stack"], gp_block["alpha_stack"])
    self._gp_eval_time_accum += time.perf_counter() - t0
    return out, jac

  def _load_gp_from_previous_run(self):
    if not self._gp_param_path or not os.path.exists(self._gp_param_path):
      self.logger.info(
          f"[gp_mpc] no previous GP params to load (gp_param_path='{self._gp_param_path}')")
      return
    with open(self._gp_param_path, "r", encoding="utf-8") as f:
      params_by_dim = yaml.safe_load(f) or {}
    if not all(dim in params_by_dim for dim in GP_DIM_NAMES):
      self.logger.info("[gp_mpc] previous GP param file missing one or more dims, ignoring")
      return
    self._gp_hyperparams = params_by_dim
    self.logger.info(f"[gp_mpc] loaded previous GP hyperparameters from '{self._gp_param_path}'")

  def _load_training_data_and_bins(self):
    if not self._data_path or not os.path.exists(self._data_path):
      return None
    df = pd.read_csv(self._data_path)
    if df.empty or "vertex_id" not in df.columns:
      return df if not df.empty else None

    X = df[GP_INPUTS].values
    y = df[OBSERVED_STATE].values
    x_k = df[["x_k[0]", "x_k[1]", "x_k[2]"]].values
    u_k = df[["u_k[0]", "u_k[1]"]].values
    u_km1 = df[["u_k_m1[0]", "u_k_m1[1]"]].values
    x_bar = np.array([
        nominal_kinematic_model(x, u, ukm1, self._dt, self._alpha_v, self._alpha_psi, self._wheelbase)
        for x, u, ukm1 in zip(x_k, u_k, u_km1)
    ])
    g_hat = y - x_bar
    g_hat[:, 2] = np.arctan2(np.sin(g_hat[:, 2]), np.cos(g_hat[:, 2]))

    u_k_0_idx = GP_INPUTS.index("u_k[0]")
    for i, vertex_id in enumerate(df["vertex_id"].values):
      vbin = velocity_bin(X[i, u_k_0_idx], self._bin_resolution)
      self._add_experience(int(vertex_id), vbin, X[i], g_hat[i])
    return df

  def _fit_gp_from_data(self):
    df = self._load_training_data_and_bins()
    if df is None:
      self.logger.info(f"[gp_mpc] skipping GP fit -- no usable data at '{self._data_path}'")
      return
    if self._disable_gp:
      self.logger.info("[gp_mpc] skipping GP fit -- disable_gp is set")
      return

    X = df[GP_INPUTS]
    x_k = df[["x_k[0]", "x_k[1]", "x_k[2]"]].values
    u_k = df[["u_k[0]", "u_k[1]"]].values
    u_km1 = df[["u_k_m1[0]", "u_k_m1[1]"]].values
    x_bar = np.array([
        nominal_kinematic_model(x, u, ukm1, self._dt, self._alpha_v, self._alpha_psi, self._wheelbase)
        for x, u, ukm1 in zip(x_k, u_k, u_km1)
    ])
    y = df[OBSERVED_STATE].values - x_bar
    y[:, 2] = np.arctan2(np.sin(y[:, 2]), np.cos(y[:, 2]))

    self.logger.info(f"[gp_mpc] fitting GP on {len(df)} rows from '{self._data_path}'")
    params_by_dim = {}
    with warnings.catch_warnings():
      warnings.simplefilter("ignore", category=ConvergenceWarning)
      warnings.simplefilter("ignore", category=UserWarning)
      for i, dim in enumerate(GP_DIM_NAMES):
        params_by_dim[dim] = self._fit_and_get_params(X, y[:, i])
    self._gp_hyperparams = params_by_dim
    self.logger.info(f"[gp_mpc] fit complete: {params_by_dim}")

    if self._gp_param_path:
      self._write_gp_model_params(params_by_dim, self._gp_param_path)
      self.logger.info(f"[gp_mpc] wrote GP hyperparameters to '{self._gp_param_path}'")

  def _fit_and_get_params(self, X, y):
    """sklearn kernel fitting, same recipe as fit_disturbance_gp.fitAndGetParams."""
    kernel = ConstantKernel(1.0, (1e-3, 1e3)) * RBF(length_scale=np.ones(X.shape[1]), length_scale_bounds=(1e-2, 1e2)) \
        + WhiteKernel(noise_level=1e-2, noise_level_bounds=(1e-5, 1e1))
    model = gp.GaussianProcessRegressor(n_restarts_optimizer=self._num_restarts, kernel=kernel, normalize_y=False)
    model.fit(X, y)

    kernel = model.kernel_
    product_term = kernel.k1
    noise_term = kernel.k2
    constant_kernel = product_term.k1
    rbf_kernel = product_term.k2
    return {
        "length_scales": rbf_kernel.length_scale,
        "sigma_f2": constant_kernel.constant_value,
        "sigma_n2": noise_term.noise_level,
    }

  def _write_gp_model_params(self, params_by_dim, path):
    def to_dict(p):
      return {
          "length_scales": np.atleast_1d(p["length_scales"]).tolist(),
          "sigma_f2": float(p["sigma_f2"]),
          "sigma_n2": float(p["sigma_n2"]),
      }
    out = {dim: to_dict(p) for dim, p in params_by_dim.items()}
    with open(path, "w", encoding="utf-8") as f:
      yaml.dump(out, f)

  def _log_training_row(self, vertex_id, x_k, v_km1, u_k, u_km1, x_k_p1):
    # Buffers into self._data_rows only -- NOT into _vertex_bins/_gp_block_cache.
    # An earlier version also called _add_experience() here, live-updating
    # the bins (and evicting that vertex's cache entry) on every single
    # cycle; since the GP is only ever refit from the flushed CSV at
    # _fit_gp_from_data() (init, on_stale, shutdown), that per-cycle bin
    # update did nothing but pay _gp_block_cache's O(n_local^3) recompute
    # cost every cycle for the vertex the robot happens to be at right now
    # -- exactly the vertex whose cached block a warm cache would otherwise
    # have served. Bins are rebuilt in bulk on the next refit instead.
    row = {
        "x_k[0]": x_k[0], "x_k[1]": x_k[1], "x_k[2]": x_k[2],
        "v_k_m1[0]": v_km1[0], "v_k_m1[1]": v_km1[1],
        "u_k[0]": u_k[0], "u_k[1]": u_k[1],
        "u_k_m1[0]": u_km1[0], "u_k_m1[1]": u_km1[1],
        "x_k_p1[0]": x_k_p1[0], "x_k_p1[1]": x_k_p1[1], "x_k_p1[2]": x_k_p1[2],
        "vertex_id": vertex_id,
    }
    self._data_rows.append(row)
    if self._verbose_logging:
      self.logger.info(f"[gp_mpc] buffered training row ({len(self._data_rows)} pending): {row}")

  def _history_lookup(self, t_target, vertex_id):
    """Finds the (vertex_id, x, u_k, u_km1, v_km1) history entry closest to
    t_target, linearly interpolating x between the bracketing pair of
    entries -- mirrors scripts/resample_training_data.py's
    interpolate_pose_at, but against the live self._history buffer instead
    of an already-flushed CSV. Returns None if t_target falls before the
    buffer's start, after its end, or the bracketing pair straddles a
    vertex_id change (x[0]/x[1] are trunk-vertex-relative, so interpolating
    across a vertex boundary would mix local frames -- same guard
    compute_command already applied to the old single-prior-cycle scheme).
    u_k/u_km1/v_km1 are taken from the entry immediately AT-or-before
    t_target (not interpolated -- they're discrete commanded/measured
    values, not a continuous pose)."""
    hist = self._history
    if not hist or t_target < hist[0][0] or t_target > hist[-1][0]:
      return None
    j = 0
    while j + 1 < len(hist) and hist[j + 1][0] <= t_target:
      j += 1
    if j + 1 >= len(hist):
      return None
    t0, vid0, x0, u_k0, u_km1_0, v_km1_0 = hist[j]
    t1, vid1, x1, _, _, _ = hist[j + 1]
    if vid0 != vertex_id or vid1 != vertex_id:
      return None
    if t1 <= t0:
      return None
    frac = (t_target - t0) / (t1 - t0)
    dyaw = np.arctan2(np.sin(x1[2] - x0[2]), np.cos(x1[2] - x0[2]))
    x_interp = x0 + frac * (x1 - x0)
    x_interp[2] = x0[2] + frac * dyaw
    return x_interp, u_k0, u_km1_0, v_km1_0

  def _write_gp_training_data(self):
    if not self._data_rows or not self._data_path:
      self.logger.info(
          f"[gp_mpc] nothing to write (pending_rows={len(self._data_rows)}, "
          f"gp_data_path='{self._data_path}')")
      return
    write_header = not os.path.exists(self._data_path)
    fieldnames = GP_INPUTS + OBSERVED_STATE + ["vertex_id"]
    with open(self._data_path, "a", newline="", encoding="utf-8") as f:
      writer = csv.DictWriter(f, fieldnames=fieldnames)
      if write_header:
        writer.writeheader()
      writer.writerows(self._data_rows)
    self.logger.info(
        f"[gp_mpc] wrote {len(self._data_rows)} training rows to '{self._data_path}' "
        f"(header={'written' if write_header else 'existing'})")

  def __del__(self):
    self.logger.info("[gp_mpc] shutting down -- flushing training data and re-fitting GP")
    self._write_gp_training_data()
    self._fit_gp_from_data()

  def on_stale(self):
    """See BaseController.on_stale -- flush buffered training rows so a
    crash/kill doesn't lose them, without waiting for __del__."""
    self.logger.warning(
        f"[gp_mpc] inputs stale -- flushing {len(self._data_rows)} "
        f"buffered training rows to '{self._data_path}'")
    self._write_gp_training_data()
    self._data_rows = []

  # MPC: rollout, residuals, solve (scipy.optimize.least_squares)

  def _rollout_with_gp(self, x0, U, u_km1_initial, v_km1_initial, gp_block, u_km1_blend=None):
    xs = [x0]
    x = x0
    u_prev = u_km1_initial
    v_prev = v_km1_initial
    for k in range(self._N):
      u_k = U[k]
      # At k=0, u_km1_blend (measured v, commanded psi) is used ONLY for the
      # nominal model's lag blend -- weighted_v should reflect the vehicle's
      # actual settled velocity from last cycle, not the commanded one (see
      # compute_command). The GP query below still uses u_prev (commanded),
      # matching Ostafew's ak=(xk, vk-1, uk, uk-1) with uk-1 as commanded.
      u_blend = u_km1_blend if (k == 0 and u_km1_blend is not None) else u_prev
      x_nom = nominal_kinematic_model(x, u_k, u_blend, self._dt, self._alpha_v, self._alpha_psi, self._wheelbase)
      query_a = np.concatenate([x, v_prev, u_k, u_prev])
      g = self.compute_gp_predicted_disturbance(gp_block, query_a)
      x = x_nom + g
      xs.append(x)
      v_prev = u_prev
      u_prev = u_k
    return np.array(xs)

  def _rollout_with_gp_and_jac(self, x0, U, u_km1_initial, v_km1_initial, gp_block, u_km1_blend=None):
    n_u = 2 * self._N
    xs = [x0]
    S_list = []  # S_list[k] = dx_{k+1}/dU, k=0..N-1

    x = x0
    u_prev, v_prev = u_km1_initial, v_km1_initial
    S_x = np.zeros((3, n_u))       # dx_k/dU
    S_u_prev = np.zeros((2, n_u))  # d(u_prev_k)/dU
    S_v_prev = np.zeros((2, n_u))  # d(v_prev_k)/dU

    for k in range(self._N):
      u_k = U[k]
      S_u_k = np.zeros((2, n_u))
      S_u_k[:, 2 * k:2 * k + 2] = np.eye(2)

      # See _rollout_with_gp's comment: u_km1_blend only replaces u_prev in
      # the nominal-model call at k=0, and since u_km1_blend is a constant
      # (not a decision variable), its Jacobian contribution is zero --
      # df_dukm1 computed here is simply unused for k=0 (S_u_prev is all-zero
      # at k=0 already, so the chain-rule term df_dukm1 @ S_u_prev vanishes
      # regardless of which u_prev df_dukm1 was evaluated at).
      u_blend = u_km1_blend if (k == 0 and u_km1_blend is not None) else u_prev
      x_nom, df_dx, df_du, df_dukm1 = nominal_kinematic_model_and_jac(
          x, u_k, u_blend, self._dt, self._alpha_v, self._alpha_psi, self._wheelbase)
      query_a = np.concatenate([x, v_prev, u_k, u_prev])
      g, dg_da = self.compute_gp_predicted_disturbance_and_jac(gp_block, query_a)
      # dg/d(query_a) split by query_a's 4 concatenated blocks: x(3), v_prev(2), u_k(2), u_prev(2).
      dg_dx, dg_dvprev, dg_duk, dg_dukm1_via_g = dg_da[:, 0:3], dg_da[:, 3:5], dg_da[:, 5:7], dg_da[:, 7:9]

      x = x_nom + g
      S_x_next = ((df_dx + dg_dx) @ S_x
                  + (df_du + dg_duk) @ S_u_k
                  + (df_dukm1 + dg_dukm1_via_g) @ S_u_prev
                  + dg_dvprev @ S_v_prev)

      xs.append(x)
      S_list.append(S_x_next)

      S_v_prev = S_u_prev
      S_u_prev = S_u_k
      S_x = S_x_next
      v_prev, u_prev = u_prev, u_k

    return np.array(xs), S_list

  def _residuals(self, U_flat, x0, ref_traj, u_km1_initial, v_km1_initial, gp_block, u_km1_blend=None):
    U = U_flat.reshape(self._N, 2)
    xs = self._rollout_with_gp(x0, U, u_km1_initial, v_km1_initial, gp_block, u_km1_blend)

    r = []
    for k in range(self._N):
      dx = xs[k + 1, 0] - ref_traj[k, 0]
      dy = xs[k + 1, 1] - ref_traj[k, 1]
      theta_ref = ref_traj[k, 2]
      e_lat = -np.sin(theta_ref) * dx + np.cos(theta_ref) * dy
      e_lon = np.cos(theta_ref) * dx + np.sin(theta_ref) * dy
      e_theta = so2_error(theta_ref, xs[k + 1, 2])

      # Acceleration-rate soft cost, matching Acc_R1/Acc_R2 in the CasADi
      # bicycle solvers: penalizes u_k - u_{k-1} against the previous cycle's
      # applied command at k=0, and against U[k-1] for k>=1.
      u_prev = u_km1_initial if k == 0 else U[k - 1]
      du = U[k] - u_prev

      r.extend([
          np.sqrt(self._q_lat) * e_lat,
          np.sqrt(self._q_lon) * e_lon,
          np.sqrt(self._q_theta) * e_theta,
          np.sqrt(self._r1) * U[k, 0],
          np.sqrt(self._r2) * U[k, 1],
          np.sqrt(self._acc_r1) * du[0],
          np.sqrt(self._acc_r2) * du[1],
      ])
    return np.array(r)

  def _residuals_jac(self, U_flat, x0, ref_traj, u_km1_initial, v_km1_initial, gp_block, u_km1_blend=None):
    U = U_flat.reshape(self._N, 2)
    n_u = 2 * self._N
    _, S_list = self._rollout_with_gp_and_jac(x0, U, u_km1_initial, v_km1_initial, gp_block, u_km1_blend)

    n_res_per_step = 7
    J = np.zeros((n_res_per_step * self._N, n_u))
    for k in range(self._N):
      theta_ref = ref_traj[k, 2]
      S_k = S_list[k]  # dx_{k+1}/dU, shape (3, n_u)

      d_elat = -np.sin(theta_ref) * S_k[0] + np.cos(theta_ref) * S_k[1]
      d_elon = np.cos(theta_ref) * S_k[0] + np.sin(theta_ref) * S_k[1]
      d_etheta = S_k[2]

      row = n_res_per_step * k
      J[row + 0] = np.sqrt(self._q_lat) * d_elat
      J[row + 1] = np.sqrt(self._q_lon) * d_elon
      J[row + 2] = np.sqrt(self._q_theta) * d_etheta
      J[row + 3, 2 * k] = np.sqrt(self._r1)
      J[row + 4, 2 * k + 1] = np.sqrt(self._r2)
      # d(du)/dU: +1 at U[k], and -1 at U[k-1] for k>=1 (k=0's u_prev is the
      # fixed u_km1_initial, a constant -- no derivative w.r.t. U).
      J[row + 5, 2 * k] = np.sqrt(self._acc_r1)
      J[row + 6, 2 * k + 1] = np.sqrt(self._acc_r2)
      if k > 0:
        J[row + 5, 2 * (k - 1)] = -np.sqrt(self._acc_r1)
        J[row + 6, 2 * (k - 1) + 1] = -np.sqrt(self._acc_r2)
    return J

  def _solve_mpc(self, x0, ref_traj, u_km1_initial, v_km1_initial, gp_block, u_km1_blend=None):
    if self._U_prev is not None:
      U0 = self._U_prev.flatten()
    else:
      U0 = np.tile(u_km1_initial, self._N)
    lb = np.tile([self._v_bounds[0], self._psi_bounds[0]], self._N)
    ub = np.tile([self._v_bounds[1], self._psi_bounds[1]], self._N)

    # Hard acceleration bound at k=0 only (see _lin_acc_max/_ang_acc_max
    # docstring in __init__): u_km1_initial is a fixed constant here, so
    # this is a true box bound, matching casadi_path_planners.cpp's
    # previous_vel +/- acc_max*DT treatment of the first step.
    lb[0] = max(lb[0], u_km1_initial[0] - self._lin_acc_max * self._dt)
    ub[0] = min(ub[0], u_km1_initial[0] + self._lin_acc_max * self._dt)
    lb[1] = max(lb[1], u_km1_initial[1] - self._ang_acc_max * self._dt)
    ub[1] = min(ub[1], u_km1_initial[1] + self._ang_acc_max * self._dt)

    U0 = np.clip(U0, lb, ub)

    result = least_squares(
        self._residuals, U0, jac=self._residuals_jac, method="trf", bounds=(lb, ub),
        args=(x0, ref_traj, u_km1_initial, v_km1_initial, gp_block, u_km1_blend),
        max_nfev=self._max_nfev,
        ftol=self._ftol, xtol=self._xtol, gtol=self._gtol,
    )
    return result.x.reshape(self._N, 2)

  def _build_reference_trajectory(self, path_msg, nearest_idx, v):
    path_poses = path_msg.poses
    xs = np.array([p.pose.position.x for p in path_poses])
    ys = np.array([p.pose.position.y for p in path_poses])
    yaws = np.array([yaw_from_quaternion(p.pose.orientation) for p in path_poses])

    tail_x, tail_y = xs[nearest_idx:], ys[nearest_idx:]
    seg_len = np.hypot(np.diff(tail_x), np.diff(tail_y))
    cum_arc = np.concatenate(([0.0], np.cumsum(seg_len)))

    ref = np.zeros((self._N, 3))
    for j in range(1, self._N + 1):
      ref[j - 1] = [xs[j-1], ys[j-1], yaws[j-1]]
    return ref

  def _nearest_index(self, path_msg, rx, ry):
    path_poses = path_msg.poses
    if len(path_poses) == 0:
      raise ValueError("Empty path passed to compute_command")
    dists = [(p.pose.position.x - rx) ** 2 + (p.pose.position.y - ry) ** 2 for p in path_poses]
    return int(np.argmin(dists))

  # Controller entry point

  def compute_command(self, path_msg, pose_msg, ref_vel=1.0, sid=-1,
                      linear_vel=None, angular_vel=None, odometry_pose=None) -> Twist:
    t_0 = time.perf_counter()
    command = Twist()

    rx = pose_msg.pose.pose.position.x
    ry = pose_msg.pose.pose.position.y
    robot_yaw = yaw_from_quaternion(pose_msg.pose.pose.orientation)
    x0 = np.array([rx, ry, robot_yaw])

    v = np.sqrt(linear_vel.x**2 + linear_vel.y**2 + linear_vel.z**2)
    w = angular_vel.z
    nearest_idx = self._nearest_index(path_msg, rx, ry)
    reference_trajectory = self._build_reference_trajectory(path_msg, nearest_idx, v)


    u_km1 = self._u_km1 if self._u_km1 is not None else np.array([v, 0.0])
    # v_km1_meas is GP_INPUTS' v_k_m1 -- per Ostafew et al.'s ak = (xk, vk-1,
    # uk, uk-1), this is meant to be the ACTUAL/measured previous velocity,
    # distinct from uk-1 (commanded). It was previously assigned from
    # self._u_km1 (commanded) at the end of every cycle, silently collapsing
    # v_k_m1 and u_k_m1 into the same commanded signal for the GP's entire
    # history -- e.g. unable to distinguish "commanded and moving" from
    # "commanded but stationary" (deadman inactive), which showed up as a
    # large, persistent one-step prediction error with disturbance=0 during
    # a deadman-inactive stretch (v, w measured here are the real fix).
    v_km1_meas = self._v_km1_meas if self._v_km1_meas is not None else np.array([v, w])

    # For the nominal model's k=0 lag blend ONLY (not the GP's u_k_m1 query,
    # nor the accel-bound anchor -- see _rollout_with_gp's u_km1_blend
    # comment): use the actually-measured linear velocity for "last cycle's
    # settled velocity" rather than the commanded one (there's no direct
    # steering-angle sensor, so psi stays commanded/u_km1's own value).
    u_km1_blend = np.array([v, u_km1[1]])

    if self._verbose_logging:
      self.logger.info(
          f"[gp_mpc] cur=({rx:.3f}, {ry:.3f}, {np.degrees(robot_yaw):.1f}deg) "
          f"vertex={sid} gp_active={self._gp_hyperparams is not None}")

    vbin0 = velocity_bin(u_km1[0], self._bin_resolution)
    t_precompute = time.perf_counter()
    gp_block = self._precompute_gp_block(sid, vbin0)
    self._timing_logger.log("PrecomputeGPBlock", time.perf_counter() - t_precompute)

    # _gp_eval_time_accum accumulates inside compute_gp_predicted_disturbance(_and_jac)
    # -- reset here so "GPEvalInSolve" below reflects only this solve's calls.
    self._gp_eval_time_accum = 0.0
    t_solve = time.perf_counter()
    U = self._solve_mpc(x0, reference_trajectory, u_km1, v_km1_meas, gp_block, u_km1_blend)
    self._timing_logger.log("SolveMPC", time.perf_counter() - t_solve)
    self._timing_logger.log("GPEvalInSolve", self._gp_eval_time_accum)
    u_k = U[0]
    v_cmd, psi_cmd = float(u_k[0]), float(u_k[1])
    psi_cmd = np.clip(psi_cmd, self._psi_bounds[0], self._psi_bounds[1])

    # Disturbance actually applied to the executed command (k=0 of the
    # accepted solve, using the real u_k/u_km1 rather than the solver's
    # initial guess) -- matches gp_fbl_mpc's "first-step GP disturbance" log.
    query_a_applied = np.concatenate([x0, v_km1_meas, u_k, u_km1])
    applied_disturbance = self.compute_gp_predicted_disturbance(gp_block, query_a_applied)
    if self._verbose_logging:
      self.logger.info(f"[gp_mpc] first-step GP disturbance: {applied_disturbance}")

    # One-step-ahead prediction for THIS cycle's x0 -> next-x0 transition
    # (nominal model + the disturbance actually applied above), logged
    # alongside x0 and a continuous odometry-frame pose so a next-cycle
    # comparison against the real next x0/odom can be zoomed into a single
    # step. See scripts/plot_pose_trajectory.py.
    pred_next = nominal_kinematic_model(
        x0, u_k, u_km1_blend, self._dt, self._alpha_v, self._alpha_psi, self._wheelbase) + applied_disturbance
    if odometry_pose is not None:
      odom_x = odometry_pose.position.x
      odom_y = odometry_pose.position.y
      odom_yaw = yaw_from_quaternion(odometry_pose.orientation)
    else:
      odom_x = odom_y = odom_yaw = float("nan")
    self._pose_logger.log(
        time.time(), sid,
        rx, ry, robot_yaw,
        odom_x, odom_y, odom_yaw,
        pred_next[0], pred_next[1], pred_next[2],
        float(u_k[0]), float(u_k[1]), float(u_km1[0]), float(u_km1[1]),
        float(applied_disturbance[0]), float(applied_disturbance[1]), float(applied_disturbance[2]),
        float(v_km1_meas[0]), float(v_km1_meas[1]), float(u_km1_blend[0]),
    )

    # Training rows are built from a lookback of ~self._dt seconds against
    # self._history (see _history_lookup's docstring for why: pairing x_k
    # straight from consecutive ~0.1s control cycles against a model that
    # assumes 0.25s of motion made the nominal model systematically
    # overpredict displacement). now_t/vertex_id here are the OBSERVED
    # x_k_p1 side of the pair; the historical x_k/u_k/u_km1/v_km1 side comes
    # from whatever _history_lookup finds ~self._dt seconds back.
    now_t = time.time()
    if v >= self._min_vel:
      looked_up = self._history_lookup(now_t - self._dt, sid)
      if looked_up is not None:
        x_k_hist, u_k_hist, u_km1_hist, v_km1_hist = looked_up
        self._log_training_row(sid, x_k_hist, v_km1_hist, u_k_hist, u_km1_hist, x0)
      else:
        self.logger.debug(
            f"[gp_mpc] skipping training row -- no {self._dt}s-old history entry "
            f"for vertex {sid} yet (buffer too short, vertex just changed, or "
            f"still starting up)")
    else:
      self.logger.debug(
          f"[gp_mpc] skipping training row -- measured v={v:.3f} < min_vel={self._min_vel} "
          f"(likely deadman inactive / stationary)")

    self._history.append((now_t, sid, x0, u_k, u_km1, v_km1_meas))
    while self._history and now_t - self._history[0][0] > self._history_horizon:
      self._history.pop(0)

    self._u_km1 = u_k
    self._v_km1_meas = np.array([v, w])
    self._U_prev = np.vstack([U[1:], U[-1]])

    command.linear.x = v_cmd
    command.angular.z = psi_cmd
    self._timing_logger.log("Solve", time.perf_counter() - t_0)
    return command
