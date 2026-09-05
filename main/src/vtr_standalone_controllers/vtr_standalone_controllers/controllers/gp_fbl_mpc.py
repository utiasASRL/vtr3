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

import os
import csv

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
import warnings
from sklearn.exceptions import ConvergenceWarning



GP_INPUTS = ["z_km1[0]", "z_km1[1]", "v_k_m1", "nu_k", "nu_k_m1"]
OBSERVED_STATE = ["z_km1_p1[0]", "z_km1_p1[1]"]
GP_DIM_NAMES = ["z_1", "z_2"]


class GPFeedbackLinearizedBicycleController(BicycleFeedbackLinearizedMPCController):
  def __init__(self, params: dict, logger=None):
    super().__init__(params, logger=logger)
    self._gp_models = None  # dict of dim -> fitted GaussianProcessRegressor, once available
    self._gp_param_path = params.get("gp_param_path", "")  # Path to GP model parameters (read on startup)
    self._data_path = params.get("gp_data_path", "")  # Path to GP training data log (written during operation)
    self._num_restarts = params.get("gp_num_restarts", 0)  # Optimizer restarts when fitting on shutdown
    self._gp_hyperparams = params.get("gp_hyperparams", {})  # GP hyperparameters, if pre-fit

    self._z_km1m1 = None  # z_km1 from the previous cycle, to pair with nu_k_m1 -> z_km1 as a training example
    self._data_rows = []  # buffered training rows, flushed to self._data_path in __del__
    self._z_prev_v = None
    self._disable_gp = params.get("disable_gp", False)

    self._metrics_path = params.get("gp_metrics_path", "")
    self._metrics_log_period = params.get("gp_metrics_log_period", 100)
    self._gp_metric_abs_err_sum = np.zeros(2)
    self._gp_metric_sq_err_sum = np.zeros(2)
    self._gp_metric_count = 0

    self.logger.info(
        f"[gp_fbl_mpc] init: gp_param_path='{self._gp_param_path}' "
        f"gp_data_path='{self._data_path}' gp_num_restarts={self._num_restarts} "
        f"disable_gp={self._disable_gp}")

    self._load_gp_from_previous_run()
    self._fit_gp_from_data()

    timing_log_path = make_timing_log_path("~/vtr_timing_logs/GP/")
    self._timing_logger = self._timing = TimingLogger(timing_log_path)
    self.logger.info(f"[gp_fbl_mpc] timing log: '{timing_log_path}'")

  def _load_gp_from_previous_run(self):
    if not self._gp_param_path or not os.path.exists(self._gp_param_path):
      self.logger.debug(
          f"[gp_fbl_mpc] no previous GP params to load "
          f"(gp_param_path='{self._gp_param_path}')")
      return
    if not self._data_path or not os.path.exists(self._data_path):
      self.logger.debug(
          f"[gp_fbl_mpc] no training data to load previous GP against "
          f"(gp_data_path='{self._data_path}')")
      return

    with open(self._gp_param_path, "r", encoding="utf-8") as f:
      params_by_dim = yaml.safe_load(f) or {}

    df = pd.read_csv(self._data_path)
    if df.empty:
      self.logger.debug("[gp_fbl_mpc] training data file is empty, skipping previous-GP load")
      return

    X,  y = self._reconstruct_target(df)

    for dim_idx, dim in enumerate(GP_DIM_NAMES):
      if dim not in params_by_dim:
        continue
      self._fit_fixed_model(X, y[:, dim_idx], dim, params_by_dim[dim])
    self.logger.info(
        f"[gp_fbl_mpc] loaded previous GP params for dims {list(params_by_dim.keys())} "
        f"using {len(df)} rows from '{self._data_path}'")

  def _reconstruct_target(self, df):
    X = df[GP_INPUTS]
    z_km1 = df[["z_km1[0]", "z_km1[1]"]].values
    nu_k = df["nu_k"].values
    z_km1p1_bar = np.array([
              self.F @ z + self.G.flatten() * nu for z, nu in zip(z_km1, nu_k)
              ])
    y = df[OBSERVED_STATE].values - z_km1p1_bar
    return X, y

  def _fit_fixed_model(self, X, y, dim, params):
    length_scales = np.atleast_1d(params["length_scales"])
    kernel = ConstantKernel(1.0, (1e-3, 1e3)) * RBF(length_scale=np.ones(X.shape[1]), length_scale_bounds=(1e-2, 1e2)) \
       + WhiteKernel(noise_level=1e-2, noise_level_bounds=(1e-3, 1e1))   # was (1e-5, 1e1)
    model = gp.GaussianProcessRegressor(kernel=kernel, optimizer=None, normalize_y=False)
    model.fit(X, y)

    if self._gp_models is None:
      self._gp_models = {}
    self._gp_models[dim] = model

  def on_stale(self):
    self.logger.warning(
        f"[gp_fbl_mpc] inputs stale -- flushing {len(self._data_rows)} "
        f"buffered training rows to '{self._data_path}'")
    self._write_gp_training_data()
    self._write_gp_metrics()
    self._data_rows = []

  def compute_command(self, path_msg, pose_msg, ref_vel=1.0, sid=-1,
                      linear_vel=None, angular_vel=None) -> Twist:
    t_0 = time.perf_counter()
    command = Twist()
    if ref_vel < 0.1:
        return command

    self._sid = sid
    self._linear_vel = linear_vel
    self._angular_vel = angular_vel
    self.logger.debug(
        f"[gp_fbl_mpc] sid={sid} linear_vel={linear_vel} angular_vel={angular_vel}")

    rx = pose_msg.pose.pose.position.x
    ry = pose_msg.pose.pose.position.y
    robot_yaw = yaw_from_quaternion(pose_msg.pose.pose.orientation)
    q_k = np.array([rx, ry, robot_yaw])

    nearest_idx, delta_l, delta_h = self._nearest_index_and_errors(path_msg, rx, ry, robot_yaw)
    v = ref_vel
    v_km1 = self._z_prev_v if self._z_prev_v is not None else v

    ref_pose = path_msg.poses[nearest_idx].pose
    ref_x, ref_y = ref_pose.position.x, ref_pose.position.y
    ref_yaw = yaw_from_quaternion(ref_pose.orientation)
    self.logger.debug(
        f"[gp_fbl_mpc] ref=({ref_x:.3f}, {ref_y:.3f}, {np.degrees(ref_yaw):.1f}deg) "
        f"cur=({rx:.3f}, {ry:.3f}, {np.degrees(robot_yaw):.1f}deg) "
        f"delta_l={delta_l:.3f} delta_h={np.degrees(delta_h):.1f}deg "
        f"gp_active={self._gp_models is not None}"
    )

    self.update_z(delta_l, delta_h, v)

    dz = self._z - self._z_prev

    nu_km1 = self._nu[0]           # capture BEFORE shift -- the input actually applied last cycle
    self.shift_control_sequence()  # self._nu now holds u_{k-1}

    # path_msg IS the MPC reference -- built internally, same as the base class fix
    reference_trajectory = self._build_reference_trajectory(path_msg, nearest_idx, v)
    y_k = self.compute_y_k(q_k, delta_l, delta_h, self._nu, v, nu_km1, reference_trajectory)

    delta_nu_seq = self.compute_delta_u_k(self._nu, dz, y_k)
    u_full = delta_nu_seq + self._nu
    nu_k = u_full[0]

    if self._gp_models is not None:
        first_step_disturbance = self.compute_gp_predicted_disturbance(self._z, v_km1, nu_k, nu_km1)
        self.logger.debug(f"[gp_fbl_mpc] first-step GP disturbance: {first_step_disturbance}")

    if self._z_km1m1 is not None:
        self._log_gp_training_row(self._z_km1m1, v_km1, nu_k, nu_km1, self._z)
        self._log_gp_prediction_error(self._z_km1m1, v_km1, nu_k, nu_km1, self._z)

    meas_vel = np.sqrt(linear_vel.x**2 + linear_vel.y**2 + linear_vel.z**2)

    psi_k = self.map_Nu_to_Psi(nu_k, meas_vel, delta_h)
    psi_k = np.clip(psi_k, -self._max_steering_angle, self._max_steering_angle)

    self._nu = u_full
    self._z_km1m1 = self._z.copy()
    self._z_prev_v = v

    command.linear.x = v
    command.angular.z = psi_k
    self._timing_logger.log("Solve", time.perf_counter() - t_0)
    return command

  def compute_y_k(self, q_k, delta_l_k, delta_h_k, u_prev_seq, v,
                 nu_previously_applied, reference_trajectory):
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

        if self._gp_models is not None:
            nu_km1 = u_prev_seq[j - 1] if j > 0 else nu_previously_applied
            z_d = self.compute_gp_predicted_disturbance(z, v, nu_j, nu_km1)
            if z_d is not None:
                z_next = z_next + z_d

        blocks.append(z_next)
        z = z_next

    return np.concatenate(blocks)

  def compute_gp_predicted_disturbance(self, z_km1, v_km1, nu_k, nu_km1):
    if not self._gp_models:
        return None

    x_query = np.array([z_km1[0], z_km1[1], v_km1, nu_k, nu_km1])
    out = np.zeros(len(self._gp_models))
    for i, model in enumerate(self._gp_models.values()):
        out[i] = self._fast_predict_mean(model, x_query)
    return out

  def _fast_predict_mean(self, model, x_query):
    kernel = model.kernel_
    rbf = kernel.k1.k2          # ConstantKernel * RBF
    sf2 = kernel.k1.k1.constant_value
    ell = rbf.length_scale
    X_train = model.X_train_.values if hasattr(model.X_train_, "values") else model.X_train_
    alpha = model.alpha_        # precomputed K^-1 y from fit time

    diff = (X_train - x_query) / ell
    sq_dist = np.sum(diff ** 2, axis=1)
    k_star = sf2 * np.exp(-0.5 * sq_dist)
    return float(k_star @ alpha) + model._y_train_mean  # add back if normalize_y was used

  def _log_gp_prediction_error(self, z_km1m1, v_km1, nu_k, nu_km1, z_km1):
    z_nominal = self.F @ z_km1m1 + self.G.flatten() * nu_k
    observed_residual = z_km1 - z_nominal

    if self._gp_models is None:
      self.logger.debug(
          f"[gp_fbl_mpc] observed_residual={observed_residual} (no GP model yet -- "
          f"nothing to compare against)")
      return

    predicted_residual = self.compute_gp_predicted_disturbance(z_km1m1, v_km1, nu_k, nu_km1)
    prediction_error = observed_residual - predicted_residual
    self.logger.debug(
        f"[gp_fbl_mpc] GP prediction check: predicted_residual={predicted_residual} "
        f"observed_residual={observed_residual} prediction_error={prediction_error}")

    self._gp_metric_abs_err_sum += np.abs(prediction_error)
    self._gp_metric_sq_err_sum += prediction_error ** 2
    self._gp_metric_count += 1
    if self._metrics_log_period > 0 and self._gp_metric_count % self._metrics_log_period == 0:
      mae, rmse = self._compute_gp_metrics()
      self.logger.info(
          f"[gp_fbl_mpc] GP performance over last {self._gp_metric_count} samples: "
          f"MAE={mae} RMSE={rmse} (per z-dim: [delta_l, v*sin(delta_h)])")

  def _compute_gp_metrics(self):
    if self._gp_metric_count == 0:
      return np.zeros(2), np.zeros(2)
    mae = self._gp_metric_abs_err_sum / self._gp_metric_count
    rmse = np.sqrt(self._gp_metric_sq_err_sum / self._gp_metric_count)
    return mae, rmse

  def _write_gp_metrics(self):
    if self._gp_metric_count == 0:
      self.logger.debug("[gp_fbl_mpc] no GP prediction-error samples collected, skipping metrics write")
      return
    if not self._metrics_path:
      self.logger.debug("[gp_fbl_mpc] gp_metrics_path not set, skipping metrics write")
      return

    mae, rmse = self._compute_gp_metrics()
    out = {
        "sample_count": int(self._gp_metric_count),
        "mae": {"z_1": float(mae[0]), "z_2": float(mae[1])},
        "rmse": {"z_1": float(rmse[0]), "z_2": float(rmse[1])},
    }
    with open(self._metrics_path, "w", encoding="utf-8") as f:
      yaml.dump(out, f)
    self.logger.info(f"[gp_fbl_mpc] wrote GP performance metrics to '{self._metrics_path}': {out}")

  def _log_gp_training_row(self, z_km1m1, v_km1, nu_k, nu_km1, z_km1):
    row = {
        "z_km1[0]": z_km1m1[0],
        "z_km1[1]": z_km1m1[1],
        "v_k_m1": v_km1,
        "nu_k": nu_k,
        "nu_k_m1": nu_km1,
        "z_km1_p1[0]": z_km1[0],
        "z_km1_p1[1]": z_km1[1],
    }
    self._data_rows.append(row)
    self.logger.debug(
        f"[gp_fbl_mpc] buffered training row ({len(self._data_rows)} pending): {row}")

  def _write_gp_training_data(self):
    if not self._data_rows or not self._data_path:
      self.logger.debug(
          f"[gp_fbl_mpc] nothing to write "
          f"(pending_rows={len(self._data_rows)}, gp_data_path='{self._data_path}')")
      return

    write_header = not os.path.exists(self._data_path)
    fieldnames = GP_INPUTS + OBSERVED_STATE
    with open(self._data_path, "a", newline="", encoding="utf-8") as f:
      writer = csv.DictWriter(f, fieldnames=fieldnames)
      if write_header:
        writer.writeheader()
      writer.writerows(self._data_rows)
    self.logger.info(
        f"[gp_fbl_mpc] wrote {len(self._data_rows)} training rows to '{self._data_path}' "
        f"(header={'written' if write_header else 'existing'})")

  def _fit_gp_from_data(self):
    if not self._data_path or not os.path.exists(self._data_path):
      self.logger.debug(
          f"[gp_fbl_mpc] skipping GP fit -- no data file at '{self._data_path}'")
      return
    if self._disable_gp:
      self.logger.debug("[gp_fbl_mpc] skipping GP fit -- disable_gp is set")
      return

    df = pd.read_csv(self._data_path)
    self.logger.info(f"[gp_fbl_mpc] fitting GP on {len(df)} rows from '{self._data_path}'")

    X, y = self._reconstruct_target(df)

    params_by_dim = {
        GP_DIM_NAMES[0]: self._fit_and_get_params(X, y[:, 0], GP_DIM_NAMES[0]),
        GP_DIM_NAMES[1]: self._fit_and_get_params(X, y[:, 1], GP_DIM_NAMES[1]),
    }
    self.logger.info(f"[gp_fbl_mpc] fit complete: {params_by_dim}")

    if self._gp_param_path:
      self._write_gp_model_params(params_by_dim, self._gp_param_path)
      self.logger.info(f"[gp_fbl_mpc] wrote GP hyperparameters to '{self._gp_param_path}'")

  def _fit_and_get_params(self, X, y, dim: str = ""):
    # Suppress only within this block
    with warnings.catch_warnings():
      warnings.simplefilter("ignore", category=ConvergenceWarning)
      warnings.simplefilter("ignore", category=UserWarning)
      kernel = ConstantKernel(1.0, (1e-3, 1e3)) * RBF(length_scale=np.ones(X.shape[1]), length_scale_bounds=(1e-2, 1e2)) \
             + WhiteKernel(noise_level=1e-2, noise_level_bounds=(1e-3, 1e1))
      model = gp.GaussianProcessRegressor(n_restarts_optimizer=self._num_restarts, kernel=kernel, normalize_y=False)
      model.fit(X, y)

    if self._gp_models is None:
      self._gp_models = {}
    self._gp_models[dim] = model

    kernel = model.kernel_
    product_term = kernel.k1      # ConstantKernel * RBF
    noise_term = kernel.k2        # WhiteKernel
    constant_kernel = product_term.k1    # ConstantKernel
    rbf_kernel = product_term.k2         # RBF

    return {
        "length_scales": rbf_kernel.length_scale,
        "sigma_f2": constant_kernel.constant_value,
        "sigma_n2": noise_term.noise_level,
    }

  def _write_gp_model_params(self, params_by_dim, path):
    def to_dict(params):
      return {
          "length_scales": np.atleast_1d(params["length_scales"]).tolist(),
          "sigma_f2": float(params["sigma_f2"]),
          "sigma_n2": float(params["sigma_n2"]),
      }

    out = {dim: to_dict(p) for dim, p in params_by_dim.items()}
    with open(path, "w", encoding="utf-8") as f:
      yaml.dump(out, f)
