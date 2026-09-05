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
GPFeedbackLinearizedBicycleController (gp_fbl_mpc.py), but with the
per-vertex local-GP-window + neighbor-lookup mechanism from gp_mpc.py
(HistoryLookupErrorPredictor/Ostafew et al.-style) instead of gp_fbl_mpc's
single GP fit once over all accumulated data.

Difference from gp_mpc.py's binning: experiences are binned by trunk
vertex ID ONLY (no commanded-velocity bin) -- gp_mpc.py added velocity
binning after finding that mixing widely different commanded-velocity
regimes at the same vertex caused bad GP extrapolation for its 9-input,
3-dim disturbance model. This controller's GP has a much lower-dimensional
input (5 inputs: z_km1[0], z_km1[1], v_k_m1, nu_k, nu_k_m1 -- see
GP_INPUTS) and 2 output dims (z_1, z_2 -- see GP_DIM_NAMES), so velocity
is already one of the GP's own input dimensions the kernel can weight
directly; only vertex-neighbor pooling was requested here.
"""

import os
import csv
import warnings
from collections import deque

import numpy as np
import pandas as pd
import yaml
from geometry_msgs.msg import Twist
import time
import sklearn.gaussian_process as gp
from sklearn.gaussian_process.kernels import ConstantKernel, RBF, WhiteKernel
from sklearn.exceptions import ConvergenceWarning

from vtr_standalone_controllers.controllers.base_controller import TimingLogger, make_timing_log_path
from vtr_standalone_controllers.controllers.fbl_mpc import BicycleFeedbackLinearizedMPCController, yaw_from_quaternion


GP_INPUTS = ["z_km1[0]", "z_km1[1]", "v_k_m1", "nu_k", "nu_k_m1"]
OBSERVED_STATE = ["z_km1_p1[0]", "z_km1_p1[1]"]
GP_DIM_NAMES = ["z_1", "z_2"]
N_GP_INPUTS = len(GP_INPUTS)


def compute_gp_alpha(A_local, g_local, valid_mask, length_scales, sigma_f2, sigma_n2):
  """alpha = K^-1 @ g_masked over a local (possibly zero-padded) window --
  identical recipe to gp_mpc.py's compute_gp_alpha."""
  A_ell = A_local / length_scales
  sq_norms = np.sum(A_ell ** 2, axis=1)
  K = sigma_f2 * np.exp(-0.5 * (sq_norms[:, None] + sq_norms[None, :] - 2 * A_ell @ A_ell.T))
  mask_outer = np.outer(valid_mask, valid_mask)
  K = K * mask_outer
  K = K + sigma_n2 * np.diag(valid_mask) + np.diag(1.0 - valid_mask)
  g_masked = g_local * valid_mask
  return np.linalg.solve(K, g_masked)


def gp_predict_mean_batched(a_query, A_ell_stack, sq_norms_stack, valid_mask,
                             length_scales_stack, sigma_f2_stack, alpha_stack):
  """Vectorized mean prediction over the leading (n_dims,) axis of the
  per-dim GP blocks -- same batching trick as gp_mpc.py's
  gp_predict_mean_and_grad_batched, mean-only (this controller's GP
  disturbance isn't differentiated w.r.t. the query, unlike gp_mpc.py's
  MPC rollout Jacobian)."""
  q_ell_stack = a_query[None, :] / length_scales_stack
  q_sq_norms = np.sum(q_ell_stack ** 2, axis=1)
  cross = np.sum(A_ell_stack * q_ell_stack[:, None, :], axis=2)
  k_star_stack = (sigma_f2_stack[:, None]
                  * np.exp(-0.5 * (q_sq_norms[:, None] + sq_norms_stack - 2 * cross))
                  * valid_mask[None, :])
  return np.sum(k_star_stack * alpha_stack, axis=1)


class GPNeighborFeedbackLinearizedBicycleController(BicycleFeedbackLinearizedMPCController):
  def __init__(self, params: dict, logger=None):
    super().__init__(params, logger=logger)
    self._gp_param_path = params.get("gp_param_path", "")
    self._data_path = params.get("gp_data_path", "")
    self._num_restarts = params.get("gp_num_restarts", 0)
    self._disable_gp = params.get("disable_gp", False)

    # Local-GP-window / vertex-binning parameters (see module docstring).
    self._n_local = params.get("n_local", 50)
    self._c_vertex = params.get("c_vertex", 5)   # +-vertices searched when a bin is sparse
    self._c_bin = params.get("c_bin", 4)         # max experiences kept per vertex bin (FIFO)

    # dict[dim -> {"length_scales", "sigma_f2", "sigma_n2"}], shared across
    # all vertices -- only the training data pooled per query is vertex-specific.
    self._gp_hyperparams = None
    # dict[vertex_id -> deque[(a_k, g_hat)]], each deque capped at c_bin.
    self._vertex_bins = {}
    # dict[vertex_id -> gp_block], memoizing the O(n_local^3) alpha solve.
    # Valid ONLY while (2*c_vertex+1)*c_bin <= n_local -- see gp_mpc.py's
    # _gp_block_cache docstring for the identical reasoning (this is a
    # direct port of that mechanism, vertex-only instead of (vertex, vbin)).
    self._gp_block_cache = {}

    # Fixed n_local-sized, all-invalid gp_block returned by _precompute_gp_block
    # whenever there's no real cached block (GP unfit, disabled, cache miss)
    # instead of None -- see gp_mpc.py's identical _default_gp_block for the
    # reasoning: an all-zero valid_mask predicts exactly zero disturbance but
    # runs through the same O(n_local) batched call as a real block, keeping
    # per-call cost constant across the GP's whole lifecycle. Particularly
    # relevant here since compute_gp_predicted_disturbance is called once per
    # neighbor in a loop, not just once per cycle.
    self._default_gp_block = {
        "valid_mask": np.zeros(self._n_local),
        "length_scales_stack": np.ones((len(GP_DIM_NAMES), N_GP_INPUTS)),
        "sigma_f2_stack": np.zeros(len(GP_DIM_NAMES)),
        "alpha_stack": np.zeros((len(GP_DIM_NAMES), self._n_local)),
        "A_ell_stack": np.zeros((len(GP_DIM_NAMES), self._n_local, N_GP_INPUTS)),
        "sq_norms_stack": np.zeros((len(GP_DIM_NAMES), self._n_local)),
    }

    self._z_km1m1 = None  # z_km1 from the previous cycle, to pair with nu_k_m1 -> z_km1 as a training example
    self._data_rows = []  # buffered training rows, flushed to self._data_path in __del__
    self._z_prev_v = None

    self._metrics_path = params.get("gp_metrics_path", "")
    self._metrics_log_period = params.get("gp_metrics_log_period", 100)
    self._gp_metric_abs_err_sum = np.zeros(2)
    self._gp_metric_sq_err_sum = np.zeros(2)
    self._gp_metric_count = 0

    self.logger.info(
        f"[gp_neighbor_fbl_mpc] init: gp_param_path='{self._gp_param_path}' "
        f"gp_data_path='{self._data_path}' n_local={self._n_local} "
        f"c_vertex={self._c_vertex} c_bin={self._c_bin} disable_gp={self._disable_gp}")

    self._load_gp_from_previous_run()
    self._fit_gp_from_data()
    self._warm_gp_block_cache()

    timing_log_path = make_timing_log_path("~/vtr_timing_logs/GP_NEIGHBOR_FBL/")
    self._timing_logger = self._timing = TimingLogger(timing_log_path)
    self.logger.info(f"[gp_neighbor_fbl_mpc] timing log: '{timing_log_path}'")

  # GP data management: per-vertex bins, local window assembly, fitting
  # (direct port of gp_mpc.py's mechanism, vertex-only key)

  def _add_experience(self, vertex_id, a_k, g_hat):
    if vertex_id not in self._vertex_bins:
      self._vertex_bins[vertex_id] = deque(maxlen=self._c_bin)
    self._vertex_bins[vertex_id].append((a_k, g_hat))
    # New data invalidates any cached gp_block whose pooled window could
    # include this vertex -- i.e. every cached vertex within c_vertex of
    # it, not just vertex_id itself (see _get_local_window's neighbor
    # pooling). Precise (not a blanket clear): this runs every
    # compute_command cycle via _log_gp_training_row, so clearing the
    # whole cache here would defeat _gp_block_cache entirely.
    for vid in range(vertex_id - self._c_vertex, vertex_id + self._c_vertex + 1):
      self._gp_block_cache.pop(vid, None)

  def _get_local_window(self, vertex_id):
    """Only ever called from _warm_gp_block_cache (bulk, at init/after a
    refit) -- never from the live control loop (see _precompute_gp_block's
    docstring: it's a pure cache lookup, no on-demand computation). Since
    there's no per-cycle query to rank candidates against here, a vertex's
    window is only usable when every pooled candidate fits within n_local
    (exact=True); an overflowing window is skipped by the caller rather
    than trimmed by distance to some query."""
    pooled_a, pooled_g = [], []

    def pool_vertex(vid):
      bin_ = self._vertex_bins.get(vid)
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
    # cache by vertex_id alone (see _gp_block_cache); the caller discards a
    # non-exact result rather than trimming it down some way.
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

  def _precompute_gp_block(self, vertex_id):
    """Pure cache lookup -- NEVER computes a gp_block on demand inside the
    control loop. All vertex blocks are built ONLY in bulk by
    _warm_gp_block_cache, which runs at init/after each refit. A miss here
    means the vertex has no exact-fit cached block (not enough accumulated
    data yet, or (2*c_vertex+1)*c_bin > n_local) -- in either case the
    correct behavior is "no GP correction available this cycle", returned
    as _default_gp_block (not None) so the downstream batched predict call
    -- and therefore per-call cost -- is identical whether or not a real
    block is cached (see gp_mpc.py's identical _precompute_gp_block)."""
    if self._gp_hyperparams is None or self._disable_gp:
      return self._default_gp_block
    return self._gp_block_cache.get(vertex_id, self._default_gp_block)

  def _warm_gp_block_cache(self):
    """Precompute gp_blocks for every known vertex, in bulk, at init/after
    each refit -- the ONLY place gp_blocks are ever computed (see
    _precompute_gp_block's docstring). Only populates vertices whose
    pooled window is exact (see _get_local_window) -- a vertex that
    overflows n_local is simply left uncached."""
    if self._gp_hyperparams is None or self._disable_gp:
      return
    n_cached = 0
    for vertex_id in list(self._vertex_bins.keys()):
      A_local, valid_mask, G_local, exact = self._get_local_window(vertex_id)
      if not exact or not np.any(valid_mask):
        continue
      self._gp_block_cache[vertex_id] = self._compute_gp_block(A_local, valid_mask, G_local)
      n_cached += 1
    self.logger.info(
        f"[gp_neighbor_fbl_mpc] warmed gp_block cache for {n_cached}/{len(self._vertex_bins)} known vertices")

  def compute_gp_predicted_disturbance(self, vertex_id, z_km1, v_km1, nu_k, nu_km1):
    query_a = np.array([z_km1[0], z_km1[1], v_km1, nu_k, nu_km1])
    gp_block = self._precompute_gp_block(vertex_id)
    return gp_predict_mean_batched(
        query_a, gp_block["A_ell_stack"], gp_block["sq_norms_stack"], gp_block["valid_mask"],
        gp_block["length_scales_stack"], gp_block["sigma_f2_stack"], gp_block["alpha_stack"])

  def _load_gp_from_previous_run(self):
    if not self._gp_param_path or not os.path.exists(self._gp_param_path):
      self.logger.info(
          f"[gp_neighbor_fbl_mpc] no previous GP params to load "
          f"(gp_param_path='{self._gp_param_path}')")
      return
    with open(self._gp_param_path, "r", encoding="utf-8") as f:
      params_by_dim = yaml.safe_load(f) or {}
    if not all(dim in params_by_dim for dim in GP_DIM_NAMES):
      self.logger.info("[gp_neighbor_fbl_mpc] previous GP param file missing one or more dims, ignoring")
      return
    self._gp_hyperparams = params_by_dim
    self.logger.info(f"[gp_neighbor_fbl_mpc] loaded previous GP hyperparameters from '{self._gp_param_path}'")

  def _reconstruct_target(self, df):
    z_km1 = df[["z_km1[0]", "z_km1[1]"]].values
    nu_k = df["nu_k"].values
    z_km1p1_bar = np.array([
        self.F @ z + self.G.flatten() * nu for z, nu in zip(z_km1, nu_k)
    ])
    g_hat = df[OBSERVED_STATE].values - z_km1p1_bar
    return g_hat

  def _load_training_data_and_bins(self):
    if not self._data_path or not os.path.exists(self._data_path):
      return None
    df = pd.read_csv(self._data_path)
    if df.empty or "vertex_id" not in df.columns:
      return df if not df.empty else None

    X = df[GP_INPUTS].values
    g_hat = self._reconstruct_target(df)

    for i, vertex_id in enumerate(df["vertex_id"].values):
      self._add_experience(int(vertex_id), X[i], g_hat[i])
    return df

  def _fit_gp_from_data(self):
    df = self._load_training_data_and_bins()
    if df is None:
      self.logger.info(f"[gp_neighbor_fbl_mpc] skipping GP fit -- no usable data at '{self._data_path}'")
      return
    if self._disable_gp:
      self.logger.info("[gp_neighbor_fbl_mpc] skipping GP fit -- disable_gp is set")
      return

    X = df[GP_INPUTS]
    y = self._reconstruct_target(df)

    self.logger.info(f"[gp_neighbor_fbl_mpc] fitting GP on {len(df)} rows from '{self._data_path}'")
    params_by_dim = {}
    with warnings.catch_warnings():
      warnings.simplefilter("ignore", category=ConvergenceWarning)
      warnings.simplefilter("ignore", category=UserWarning)
      for i, dim in enumerate(GP_DIM_NAMES):
        params_by_dim[dim] = self._fit_and_get_params(X, y[:, i])
    self._gp_hyperparams = params_by_dim
    self.logger.info(f"[gp_neighbor_fbl_mpc] fit complete: {params_by_dim}")

    if self._gp_param_path:
      self._write_gp_model_params(params_by_dim, self._gp_param_path)
      self.logger.info(f"[gp_neighbor_fbl_mpc] wrote GP hyperparameters to '{self._gp_param_path}'")

  def _fit_and_get_params(self, X, y):
    """sklearn kernel fitting, same recipe as gp_mpc.py/fit_disturbance_gp."""
    kernel = ConstantKernel(1.0, (1e-3, 1e3)) * RBF(length_scale=np.ones(X.shape[1]), length_scale_bounds=(1e-2, 1e2)) \
        + WhiteKernel(noise_level=1e-2, noise_level_bounds=(1e-3, 1e1))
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

  def on_stale(self):
    self.logger.warning(
        f"[gp_neighbor_fbl_mpc] inputs stale -- flushing {len(self._data_rows)} "
        f"buffered training rows to '{self._data_path}'")
    self._write_gp_training_data()
    self._write_gp_metrics()
    self._data_rows = []

  def compute_command(self, path_msg, pose_msg, ref_vel=1.0, sid=-1,
                      linear_vel=None, angular_vel=None, odometry_pose=None) -> Twist:
    t_0 = time.perf_counter()
    command = Twist()
    if ref_vel < 0.1:
        return command

    self._sid = sid
    self._linear_vel = linear_vel
    self._angular_vel = angular_vel
    self.logger.info(
        f"[gp_neighbor_fbl_mpc] sid={sid} linear_vel={linear_vel} angular_vel={angular_vel}")

    rx = pose_msg.pose.pose.position.x
    ry = pose_msg.pose.pose.position.y
    robot_yaw = yaw_from_quaternion(pose_msg.pose.pose.orientation)
    q_k = np.array([rx, ry, robot_yaw])

    nearest_idx, delta_l, delta_h = self._nearest_index_and_errors(path_msg, rx, ry, robot_yaw)
    v = np.sqrt(linear_vel.x**2 + linear_vel.y**2 + linear_vel.z**2)
    v_km1 = self._z_prev_v if self._z_prev_v is not None else v

    ref_pose = path_msg.poses[nearest_idx].pose
    ref_x, ref_y = ref_pose.position.x, ref_pose.position.y
    ref_yaw = yaw_from_quaternion(ref_pose.orientation)
    self.logger.info(
        f"[gp_neighbor_fbl_mpc] ref=({ref_x:.3f}, {ref_y:.3f}, {np.degrees(ref_yaw):.1f}deg) "
        f"cur=({rx:.3f}, {ry:.3f}, {np.degrees(robot_yaw):.1f}deg) "
        f"delta_l={delta_l:.3f} delta_h={np.degrees(delta_h):.1f}deg "
        f"vertex={sid} gp_active={self._gp_hyperparams is not None}"
    )

    self.update_z(delta_l, delta_h, v)

    dz = self._z - self._z_prev

    nu_km1 = self._nu[0]           # capture BEFORE shift -- the input actually applied last cycle
    self.shift_control_sequence()  # self._nu now holds u_{k-1}

    reference_trajectory = self._build_reference_trajectory(path_msg, nearest_idx, v)
    y_k = self.compute_y_k(q_k, delta_l, delta_h, self._nu, v, nu_km1, reference_trajectory, sid)

    delta_nu_seq = self.compute_delta_u_k(self._nu, dz, y_k)
    u_full = delta_nu_seq + self._nu
    nu_k = u_full[0]

    if self._gp_hyperparams is not None:
        first_step_disturbance = self.compute_gp_predicted_disturbance(sid, self._z, v_km1, nu_k, nu_km1)
        self.logger.info(f"[gp_neighbor_fbl_mpc] first-step GP disturbance: {first_step_disturbance}")

    if self._z_km1m1 is not None:
        self._log_gp_training_row(sid, self._z_km1m1, v_km1, nu_k, nu_km1, self._z)
        self._log_gp_prediction_error(sid, self._z_km1m1, v_km1, nu_k, nu_km1, self._z)

    psi_k = self.map_Nu_to_Psi(nu_k, v, delta_h)
    psi_k = np.clip(psi_k, -self._max_steering_angle, self._max_steering_angle)

    self._nu = u_full
    self._z_km1m1 = self._z.copy()
    self._z_prev_v = v

    command.linear.x = ref_vel
    command.angular.z = psi_k
    self._timing_logger.log("Solve", time.perf_counter() - t_0)
    return command

  def compute_y_k(self, q_k, delta_l_k, delta_h_k, u_prev_seq, v,
                 nu_previously_applied, reference_trajectory, vertex_id):
    # vertex_id is treated as constant across this one MPC horizon (matches
    # gp_mpc.py's own assumption -- the trunk vertex doesn't advance within
    # a single ~N-step lookahead at typical control rates/speeds).
    z = np.array([delta_l_k, v * np.sin(delta_h_k)])
    blocks = [z]
    q = np.array(q_k, dtype=float)
    eps_h = delta_h_k

    for j in range(self._N - 1):
        nu_j = u_prev_seq[j]
        omega_j = nu_j / (v * np.cos(eps_h))

        theta = q[2]
        q = q + self._dt * np.array([v * np.cos(theta), v * np.sin(theta), omega_j])

        x_d, y_d, theta_d = reference_trajectory[j]
        dx, dy = q[0] - x_d, q[1] - y_d
        eps_l = -np.sin(theta_d) * dx + np.cos(theta_d) * dy
        eps_h = np.arctan2(np.sin(q[2] - theta_d), np.cos(q[2] - theta_d))

        z_next = np.array([eps_l, v * np.sin(eps_h)])

        # Always evaluated (not gated on self._gp_hyperparams), so this
        # rollout's per-step cost is identical whether or not the GP has
        # been fit yet -- _precompute_gp_block returns _default_gp_block
        # (all-invalid valid_mask, predicts exactly zero) in that case,
        # rather than skipping the call and only paying the real N-1x
        # per-step cost once a fit exists.
        nu_km1 = u_prev_seq[j - 1] if j > 0 else nu_previously_applied
        z_d = self.compute_gp_predicted_disturbance(vertex_id, z, v, nu_j, nu_km1)
        z_next = z_next + z_d

        blocks.append(z_next)
        z = z_next

    return np.concatenate(blocks)

  def _log_gp_prediction_error(self, vertex_id, z_km1m1, v_km1, nu_k, nu_km1, z_km1):
    z_nominal = self.F @ z_km1m1 + self.G.flatten() * nu_k
    observed_residual = z_km1 - z_nominal

    if self._gp_hyperparams is None:
      self.logger.info(
          f"[gp_neighbor_fbl_mpc] observed_residual={observed_residual} (no GP model yet -- "
          f"nothing to compare against)")
      return

    predicted_residual = self.compute_gp_predicted_disturbance(vertex_id, z_km1m1, v_km1, nu_k, nu_km1)
    prediction_error = observed_residual - predicted_residual
    self.logger.info(
        f"[gp_neighbor_fbl_mpc] GP prediction check: predicted_residual={predicted_residual} "
        f"observed_residual={observed_residual} prediction_error={prediction_error}")

    self._gp_metric_abs_err_sum += np.abs(prediction_error)
    self._gp_metric_sq_err_sum += prediction_error ** 2
    self._gp_metric_count += 1
    if self._metrics_log_period > 0 and self._gp_metric_count % self._metrics_log_period == 0:
      mae, rmse = self._compute_gp_metrics()
      self.logger.info(
          f"[gp_neighbor_fbl_mpc] GP performance over last {self._gp_metric_count} samples: "
          f"MAE={mae} RMSE={rmse} (per z-dim: [delta_l, v*sin(delta_h)])")

  def _compute_gp_metrics(self):
    if self._gp_metric_count == 0:
      return np.zeros(2), np.zeros(2)
    mae = self._gp_metric_abs_err_sum / self._gp_metric_count
    rmse = np.sqrt(self._gp_metric_sq_err_sum / self._gp_metric_count)
    return mae, rmse

  def _write_gp_metrics(self):
    if self._gp_metric_count == 0:
      self.logger.info("[gp_neighbor_fbl_mpc] no GP prediction-error samples collected, skipping metrics write")
      return
    if not self._metrics_path:
      self.logger.info("[gp_neighbor_fbl_mpc] gp_metrics_path not set, skipping metrics write")
      return

    mae, rmse = self._compute_gp_metrics()
    out = {
        "sample_count": int(self._gp_metric_count),
        "mae": {"z_1": float(mae[0]), "z_2": float(mae[1])},
        "rmse": {"z_1": float(rmse[0]), "z_2": float(rmse[1])},
    }
    with open(self._metrics_path, "w", encoding="utf-8") as f:
      yaml.dump(out, f)
    self.logger.info(f"[gp_neighbor_fbl_mpc] wrote GP performance metrics to '{self._metrics_path}': {out}")

  def _log_gp_training_row(self, vertex_id, z_km1m1, v_km1, nu_k, nu_km1, z_km1):
    # Buffers into self._data_rows only -- NOT into _vertex_bins/_gp_block_cache.
    # An earlier version also called _add_experience() here, live-updating
    # the bins (and evicting that vertex's cache entry) on every single
    # cycle; since the GP is only ever refit from the flushed CSV at
    # _fit_gp_from_data() (init, shutdown), that per-cycle bin update did
    # nothing but pay _gp_block_cache's O(n_local^3) recompute cost every
    # cycle for the vertex the robot happens to be at right now -- exactly
    # the vertex whose cached block a warm cache would otherwise have
    # served (see gp_mpc.py's identical fix). Bins are rebuilt in bulk on
    # the next refit instead.
    row = {
        "z_km1[0]": z_km1m1[0],
        "z_km1[1]": z_km1m1[1],
        "v_k_m1": v_km1,
        "nu_k": nu_k,
        "nu_k_m1": nu_km1,
        "z_km1_p1[0]": z_km1[0],
        "z_km1_p1[1]": z_km1[1],
        "vertex_id": vertex_id,
    }
    self._data_rows.append(row)
    self.logger.info(
        f"[gp_neighbor_fbl_mpc] buffered training row ({len(self._data_rows)} pending): {row}")

  def _write_gp_training_data(self):
    if not self._data_rows or not self._data_path:
      self.logger.info(
          f"[gp_neighbor_fbl_mpc] nothing to write "
          f"(pending_rows={len(self._data_rows)}, gp_data_path='{self._data_path}')")
      return

    write_header = not os.path.exists(self._data_path)
    fieldnames = GP_INPUTS + OBSERVED_STATE + ["vertex_id"]
    with open(self._data_path, "a", newline="", encoding="utf-8") as f:
      writer = csv.DictWriter(f, fieldnames=fieldnames)
      if write_header:
        writer.writeheader()
      writer.writerows(self._data_rows)
    self.logger.info(
        f"[gp_neighbor_fbl_mpc] wrote {len(self._data_rows)} training rows to '{self._data_path}' "
        f"(header={'written' if write_header else 'existing'})")

  def __del__(self):
    self.logger.info("[gp_neighbor_fbl_mpc] shutting down -- flushing training data and re-fitting GP")
    self._write_gp_training_data()
    self._write_gp_metrics()
    self._fit_gp_from_data()
