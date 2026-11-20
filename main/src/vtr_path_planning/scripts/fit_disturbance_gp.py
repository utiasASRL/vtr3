import sys
sys.dont_write_bytecode = True
import sklearn.gaussian_process as gp
from sklearn.gaussian_process.kernels import ConstantKernel, RBF, WhiteKernel
import numpy as np
import os
import argparse
import pandas as pd
from numpy import cos, sin, tan
import yaml

# Must match lbnmpc::FeatIdx / kGpInputs in the tracker, following extract_disturbance_dependencies()
# in the original implementation: distance along the path, measured speed, previous steering and
# speed commands, heading and lateral error to the path vertex ahead (x_k is expressed relative to
# that vertex). Left out on purpose (see features() in gp.hpp):
#  - the current input u_k: under a smooth feedback controller it is almost fully determined by
#    u_k_m1 and v_k_m1, so its separate effect is not identifiable and the GP's slope in u_k cancels
#    or inverts the nominal steering response.
#  - the measured yaw rate v_k_m1[1]: the yaw target is close to (measured - nominal yaw rate), so the
#    GP passes it through, which halves the steering response over the horizon.
GP_INPUTS = ["s_k", "v_k_m1[0]", "u_k_m1[1]", "u_k_m1[0]", "x_k[2]", "x_k[1]"]
OBSERVED_STATE = ["x_k_p1[0]", "x_k_p1[1]", "x_k_p1[2]"]

def kinematicModel(x, u, u_km1, dt, alpha=[0.4, 0.9], L=0.65):
  weighted_v = alpha[0]*u_km1[0] + (1-alpha[0])*u[0]
  weighted_psi = alpha[1]*u_km1[1] + (1-alpha[1])*u[1]
  theta = x[2]
  dx_kp1_bar = dt * np.array([weighted_v*cos(theta), weighted_v*sin(theta), weighted_v/L * tan(weighted_psi)])
  return  x + dx_kp1_bar

def constructInputTargetsPairs(data, L, alpha):
  # Targets are model error rates in the robot frame at x_k, with the nominal model integrated over
  # each sample's measured dt (compute_disturbance_from_state in the original; residual() in gp.hpp)
  X = data[GP_INPUTS]
  x_ks = data[['x_k[0]', 'x_k[1]', 'x_k[2]']].values
  u_ks = data[['u_k[0]', 'u_k[1]']].values
  u_k_m1s = data[['u_k_m1[0]', 'u_k_m1[1]']].values
  dts = data['dt'].values
  x_nxt_bar = np.array([
      kinematicModel(x, u_k, u_km1, dt, alpha=alpha, L=L) for x, u_k, u_km1, dt in zip(x_ks, u_ks, u_k_m1s, dts)
  ])
  r = data[OBSERVED_STATE].values - x_nxt_bar
  r[:, 2] = np.arctan2(np.sin(r[:, 2]), np.cos(r[:, 2]))
  c, s = np.cos(x_ks[:, 2]), np.sin(x_ks[:, 2])
  y = np.c_[c * r[:, 0] + s * r[:, 1], -s * r[:, 0] + c * r[:, 1], r[:, 2]] / dts[:, None]

  return X, y

def fitAndGetParams(X, y, num_restarts=0, sf2_max_ratio=2.0, sn2_min_ratio=1e-2, ls_min=0.1, ls_max=20.0):
  # Residuals are typically mm-scale per step, so scale the signal / noise variance
  # initial values and bounds to the data rather than using fixed O(1) bounds.
  # sigma_f2 is capped near var(y): with a large signal variance and long length scales the SE
  # kernel turns into a steep, near-global linear model whose input slopes cancel the nominal
  # model's steering response once the MPC moves off the logged data.
  var_y = max(float(np.var(y)), 1e-12)
  # ls_min keeps the GP from resolving structure below the localization noise (cm / 0.01 rad scales),
  # which only fits noise and injects large spurious gradients into the MPC's Jacobians
  ls_bounds = (ls_min, ls_max)
  kernel = ConstantKernel(min(var_y, sf2_max_ratio * var_y), (1e-3 * var_y, sf2_max_ratio * var_y)) \
         * RBF(length_scale=np.ones(X.shape[1]), length_scale_bounds=ls_bounds) \
         + WhiteKernel(noise_level=0.1 * var_y, noise_level_bounds=(sn2_min_ratio * var_y, var_y))
  model= gp.GaussianProcessRegressor(n_restarts_optimizer=num_restarts, kernel=kernel, normalize_y=False)
  model.fit(X, y)
  kernel = model.kernel_
  
  product_term = kernel.k1      # ConstantKernel * RBF
  noise_term = kernel.k2        # WhiteKernel
  
  constant_kernel = product_term.k1    # ConstantKernel
  rbf_kernel = product_term.k2         # RBF
  
  sigma_f2 = constant_kernel.constant_value      # scalar, output/signal variance
  length_scales = rbf_kernel.length_scale        # array of shape (p,) if ARD, scalar if isotropic
  sigma_n2 = noise_term.noise_level              # scalar, measurement noise variancekernel_

  # Flag hyperparameters that ended on a bound (other than irrelevant inputs at the length-scale cap)
  if np.isclose(sigma_f2, sf2_max_ratio * var_y, rtol=1e-3):
    print(f"  WARNING: sigma_f2 at its upper bound ({sf2_max_ratio} * var(y))")
  if np.isclose(sigma_n2, sn2_min_ratio * var_y, rtol=1e-3):
    print(f"  WARNING: sigma_n2 at its lower bound ({sn2_min_ratio} * var(y))")
  if np.any(np.atleast_1d(length_scales) <= ls_bounds[0] * (1 + 1e-3)):
    print("  WARNING: a length scale is at its lower bound")

  return  {
        "length_scales": length_scales,
        "sigma_f2": sigma_f2,
        "sigma_n2": sigma_n2,
  }

def paramsToDict(params):
    return {
        "length_scales": np.atleast_1d(params["length_scales"]).tolist(),
        "sigma_f2":      float(params["sigma_f2"]),
        "sigma_n2":      float(params["sigma_n2"]),
    }

def writeModelParams(params_by_dim, path):
    out = {dim: paramsToDict(p) for dim, p in params_by_dim.items()}
    # The tracker refuses hyperparameters fit on different inputs
    out["inputs"] = list(GP_INPUTS)
    with open(path, "w", encoding="utf-8") as f:
        yaml.dump(out, f)

def fitAllDimensions(X, y, **fit_kwargs):
  out = {}
  for dim, name in enumerate(["x", "y", "yaw"]):
    print(f"Fitting {name}")
    out[name] = fitAndGetParams(X, y[:, dim], **fit_kwargs)
  return out

def gpMeanAndGrad(X_train, y_train, X_query, params):
  # Posterior mean and its gradient for the SE kernel, as evaluated in gp.hpp
  ell = np.atleast_1d(params["length_scales"])
  def k(A, B):
    D = (A[:, None, :] - B[None, :, :]) / ell
    return params["sigma_f2"] * np.exp(-0.5 * (D ** 2).sum(-1))
  alpha = np.linalg.solve(k(X_train, X_train) + params["sigma_n2"] * np.eye(len(X_train)), y_train)
  Ks = k(X_query, X_train)
  mu = Ks @ alpha
  grad = -np.einsum("qn,qnd->qd", Ks * alpha[None, :], (X_query[:, None, :] - X_train[None, :, :]) / ell ** 2)
  return mu, grad

def evalSteeringSensitivity(data, y, params_by_dim, dt, L, alpha, horizon=15, max_rows=1000, seed=0):
  # The MPC relies on how yaw responds to steering. Compare the nominal model's response with the
  # GP-augmented one on the logged data; a learned model that cancels or flips it degrades tracking.
  rng = np.random.default_rng(seed)
  idx = rng.permutation(len(data))[:max_rows]
  rows = data.iloc[idx]
  Z = rows[GP_INPUTS].values
  _, grad = gpMeanAndGrad(Z, y[idx, 2], Z, params_by_dim["yaw"])
  v = alpha[0] * rows["u_k_m1[0]"].values + (1 - alpha[0]) * rows["u_k[0]"].values
  psi = alpha[1] * rows["u_k_m1[1]"].values + (1 - alpha[1]) * rows["u_k[1]"].values
  dyaw_dpsi = dt * v / (L * np.cos(psi) ** 2)
  nom_u, nom_up = (1 - alpha[1]) * dyaw_dpsi, alpha[1] * dyaw_dpsi
  # g is a rate added as dt * g, so its effect on the next yaw is dt * dg/du
  gp_up = nom_up + dt * grad[:, GP_INPUTS.index("u_k_m1[1]")]
  print("Steering sensitivity of next-step yaw (median over logged data):")
  print(f"  d/du_k[1]:   nominal {np.median(nom_u):+.4f}  (g does not depend on u_k)")
  print(f"  d/du_k-1[1]: nominal {np.median(nom_up):+.4f}  with GP {np.median(gp_up):+.4f}")

  # What the MPC actually optimizes: the response over the horizon, with v_{k-1} for later steps
  # taken from finite differences of the predicted poses (as in gn_mpc.hpp)
  nom_h, gp_h = horizonSteeringResponse(rows, y[idx], params_by_dim, dt, L, alpha, horizon)
  print(f"Steering response over the horizon (d yaw_k / d steering held constant, median):")
  for k in sorted({0, 1, 2, 4, horizon // 2, horizon - 1}):
    print(f"  step {k + 1:2d}: nominal {np.median(nom_h[k]):+.4f}  with GP {np.median(gp_h[k]):+.4f}")
  h_ratio = np.median(gp_h[-1]) / np.median(nom_h[-1])
  print(f"  ratio at step {horizon}: {h_ratio:.2f}; rows where the GP flips its sign: {np.mean(gp_h[-1] * nom_h[-1] < 0):.1%}")
  if np.any(np.median(gp_h, axis=1) * np.median(nom_h, axis=1) < 0):
    print("  WARNING: the GP inverts the steering response at some horizon step; do not run closed loop.")
  elif h_ratio < 0.5 or h_ratio > 2.0:
    print("  WARNING: the GP changes the horizon steering response by more than 2x; check before running closed loop.")

def horizonSteeringResponse(rows, y, params_by_dim, dt, L, alpha, horizon, delta=1e-3):
  # Roll out f + dt R(theta) g from each logged state with the steering command held at u_k[1]
  # (+ delta), mirroring GaussNewtonMpc::evaluate. Path errors stay relative to the starting
  # vertex and the distance along the path advances with the along-track motion.
  # Returns the per-step yaw sensitivities, shape (horizon, rows).
  Z = rows[GP_INPUTS].values
  # Posterior weights per output, computed once
  ells, alphas = [], []
  for dim, name in enumerate(["x", "y", "yaw"]):
    p = params_by_dim[name]
    ell = np.atleast_1d(p["length_scales"])
    D = (Z[:, None, :] - Z[None, :, :]) / ell
    K = p["sigma_f2"] * np.exp(-0.5 * (D ** 2).sum(-1))
    ells.append(ell)
    alphas.append(np.linalg.solve(K + p["sigma_n2"] * np.eye(len(Z)), y[:, dim]))
  def g(feat):
    out = np.zeros((len(feat), 3))
    for dim, name in enumerate(["x", "y", "yaw"]):
      D = (feat[:, None, :] - Z[None, :, :]) / ells[dim]
      out[:, dim] = (params_by_dim[name]["sigma_f2"] * np.exp(-0.5 * (D ** 2).sum(-1))) @ alphas[dim]
    return out
  def rollout(steer_offset, use_gp):
    x = rows[["x_k[0]", "x_k[1]", "x_k[2]"]].values.copy()
    s0, x0 = rows["s_k"].values, x[:, 0].copy()
    x_prev = None
    m = rows[["v_k_m1[0]", "v_k_m1[1]"]].values.copy()
    u = rows[["u_k[0]", "u_k[1]"]].values.copy(); u[:, 1] += steer_offset
    up = rows[["u_k_m1[0]", "u_k_m1[1]"]].values.copy()
    yaws = []
    for k in range(horizon):
      if k > 0:
        c, s = np.cos(x_prev[:, 2]), np.sin(x_prev[:, 2])
        m = np.c_[(c * (x[:, 0] - x_prev[:, 0]) + s * (x[:, 1] - x_prev[:, 1])) / dt,
                  np.arctan2(np.sin(x[:, 2] - x_prev[:, 2]), np.cos(x[:, 2] - x_prev[:, 2])) / dt]
      x_next = np.array([kinematicModel(xi, ui, upi, dt, alpha=alpha, L=L) for xi, ui, upi in zip(x, u, up)])
      if use_gp:
        cols = {"s_k": s0 + x[:, 0] - x0, "x_k[1]": x[:, 1], "x_k[2]": x[:, 2],
                "v_k_m1[0]": m[:, 0], "v_k_m1[1]": m[:, 1],
                "u_k_m1[0]": up[:, 0], "u_k_m1[1]": up[:, 1]}
        gk = g(np.column_stack([cols[c] for c in GP_INPUTS]))
        c, s = np.cos(x[:, 2]), np.sin(x[:, 2])
        x_next = x_next + dt * np.c_[c * gk[:, 0] - s * gk[:, 1], s * gk[:, 0] + c * gk[:, 1], gk[:, 2]]
      x_prev, x = x, x_next
      up = u.copy()
      yaws.append(x[:, 2].copy())
    return np.array(yaws)
  nom = (rollout(delta, False) - rollout(0.0, False)) / delta
  with_gp = (rollout(delta, True) - rollout(0.0, True)) / delta
  return nom, with_gp

def parse_args():
  parser = argparse.ArgumentParser(description="Fit a Gaussian Process model to disturbance data - one per dimensions (x, y, yaw)")
  parser.add_argument("--data_file", type=str, required=True, help="Path to the CSV file containing disturbance data")
  parser.add_argument("--dt", type=float, required=True, help="Model step (s), must match dist_model.dt; used by --eval (targets use each sample's measured dt)")
  parser.add_argument("--wheelbase", type=float, required=True, help="Wheelbase (m) of the nominal model; must match the tracker's mpc.wheelbase")
  parser.add_argument("--alpha-v", type=float, default=0.4, help="First-order lag on speed in the nominal model; must match dist_model.alpha_v")
  parser.add_argument("--alpha-psi", type=float, default=0.9, help="First-order lag on steering in the nominal model; must match dist_model.alpha_psi")
  parser.add_argument("--num-restarts", type=int, default=0, help="Number of runs to perform to find optimal hyperparams")
  parser.add_argument("--output-file", type=str, default="./gp_hyperparams.yaml")
  parser.add_argument("--sf2-max-ratio", type=float, default=2.0, help="Upper bound on sigma_f2 as a multiple of var(y)")
  parser.add_argument("--sn2-min-ratio", type=float, default=1e-2, help="Lower bound on sigma_n2 as a multiple of var(y)")
  parser.add_argument("--ls-min", type=float, default=0.1, help="Lower bound on the ARD length scales")
  parser.add_argument("--ls-max", type=float, default=20.0, help="Upper bound on the ARD length scales")
  parser.add_argument("--eval", action='store_true', help="Check the fitted model's steering sensitivity against the nominal model")
  parser.add_argument("--horizon", type=int, default=15, help="MPC horizon length N used by --eval")
  return parser.parse_args()

if __name__ == '__main__':
  args = parse_args()

  df = pd.read_csv(args.data_file)
  print(df.columns)
  print(df.describe())

  X, y = constructInputTargetsPairs(df, args.wheelbase, [args.alpha_v, args.alpha_psi])
  params_by_dim = fitAllDimensions(X.values, y, num_restarts=args.num_restarts,
                                   sf2_max_ratio=args.sf2_max_ratio, sn2_min_ratio=args.sn2_min_ratio,
                                   ls_min=args.ls_min, ls_max=args.ls_max)

  writeModelParams(params_by_dim, args.output_file)

  if args.eval:
    evalSteeringSensitivity(df, y, params_by_dim, args.dt, args.wheelbase, [args.alpha_v, args.alpha_psi], horizon=args.horizon)
