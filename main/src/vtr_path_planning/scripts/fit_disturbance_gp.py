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

GP_INPUTS = ["x_k[0]", "x_k[1]", "x_k[2]", "v_k_m1[0]", "v_k_m1[1]", "u_k[0]", "u_k[1]", "u_k_m1[0]", "u_k_m1[1]"]
OBSERVED_STATE = ["x_k_p1[0]", "x_k_p1[1]", "x_k_p1[2]"]

def kinematicModel(x, u, u_km1, dt, alpha=[0.4, 0.9], L=0.65):
  weighted_v = alpha[0]*u_km1[0] + (1-alpha[0])*u[0]
  weighted_psi = alpha[1]*u_km1[1] + (1-alpha[1])*u[1]
  theta = x[2]
  dx_kp1_bar = dt * np.array([weighted_v*cos(theta), weighted_v*sin(theta), weighted_v/L * tan(weighted_psi)])
  return  x + dx_kp1_bar

def constructInputTargetsPairs(data, dt, L, alpha):
  X = data[GP_INPUTS]

  # construct expected state from nominal model
  x_ks = data[['x_k[0]', 'x_k[1]', 'x_k[2]']].values
  u_ks = data[['u_k[0]', 'u_k[1]']].values
  u_k_m1s = data[['u_k_m1[0]', 'u_k_m1[1]']].values
  x_nxt_bar = np.array([
      kinematicModel(x, u_k, u_km1, dt, alpha=alpha, L=L) for x, u_k, u_km1 in zip(x_ks, u_ks, u_k_m1s)
  ])
  x_nxt_true = data[OBSERVED_STATE].values
  y = x_nxt_true - x_nxt_bar     # shape (N, 3)
  y[:, 2] = np.arctan2(np.sin(y[:, 2]), np.cos(y[:, 2]))

  return X, y

def fitAndGetParams(X, y, num_restarts=0):
  # Residuals are typically mm-scale per step, so scale the signal / noise variance
  # initial values and bounds to the data rather than using fixed O(1) bounds
  var_y = max(float(np.var(y)), 1e-12)
  kernel = ConstantKernel(var_y, (1e-4 * var_y, 1e2 * var_y)) * RBF(length_scale=np.ones(X.shape[1]), length_scale_bounds=(1e-2, 1e2)) \
         + WhiteKernel(noise_level=0.1 * var_y, noise_level_bounds=(1e-6 * var_y, 1e1 * var_y))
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
    with open(path, "w", encoding="utf-8") as f:
        yaml.dump(out, f)

def fitAllDimensions(X, y, num_restarts=0):
  return {
      "x":   fitAndGetParams(X, y[:, 0], num_restarts=num_restarts),
      "y":   fitAndGetParams(X, y[:, 1], num_restarts=num_restarts),
      "yaw": fitAndGetParams(X, y[:, 2], num_restarts=num_restarts),
  }

def parse_args():
  parser = argparse.ArgumentParser(description="Fit a Gaussian Process model to disturbance data - one per dimensions (x, y, yaw)")
  parser.add_argument("--data_file", type=str, required=True, help="Path to the CSV file containing disturbance data")
  parser.add_argument("--dt", type=float, required=True, help="Control period (s) the data was logged at, for the nominal model's discrete-time integration")
  parser.add_argument("--wheelbase", type=float, required=True, help="Wheelbase (m) of the nominal model; must match the tracker's mpc.wheelbase")
  parser.add_argument("--alpha-v", type=float, default=0.4, help="First-order lag on speed in the nominal model; must match dist_model.alpha_v")
  parser.add_argument("--alpha-psi", type=float, default=0.9, help="First-order lag on steering in the nominal model; must match dist_model.alpha_psi")
  parser.add_argument("--num-restarts", type=int, default=0, help="Number of runs to perform to find optimal hyperparams")
  parser.add_argument("--output-file", type=str, default="./gp_hyperparams.yaml")
  parser.add_argument("--eval", action='store_true', help="Whether to run evaluation and plotting for manual verification after fitting")
  return parser.parse_args()

if __name__ == '__main__':
  args = parse_args()

  df = pd.read_csv(args.data_file)
  print(df.columns)
  print(df.describe())

  X, y = constructInputTargetsPairs(df, args.dt, args.wheelbase, [args.alpha_v, args.alpha_psi])
  params_by_dim = fitAllDimensions(X, y, num_restarts=args.num_restarts)

  writeModelParams(params_by_dim, args.output_file)
