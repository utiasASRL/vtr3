import argparse
import warnings
from time import time
import casadi as ca
import numpy as np
import matplotlib.pyplot as plt
from sklearn.exceptions import ConvergenceWarning
warnings.filterwarnings("ignore", category=ConvergenceWarning)
from .simulation_code import simulate_path_tracking

from bicycle_gp_dist_solver_pt import (
    solver, motion_model, alpha, alpha_v, N, step_horizon, n_states, n_controls,
    n_local, input_size, gp_mean_x, gp_mean_y, gp_mean_yaw, compute_gp_alpha,
)
from fit_disturbance_gp import kinematicModel, fitAllDimensions


def parse_args():
    parser = argparse.ArgumentParser(description="Multi-trial GP-MPC sim demonstrating learning-over-trials")
    parser.add_argument("--bias-v", type=float, default=0.0,
                         help="Constant additive bias on realized linear velocity (m/s)")
    parser.add_argument("--bias-w", type=float, default=0.0,
                         help="Constant additive bias on realized angular velocity (rad/s)")
    parser.add_argument("--bias-x", type=float, default=0.0,
                         help="Constant additive drift on x per step (m)")
    parser.add_argument("--bias-y", type=float, default=0.0,
                         help="Constant additive drift on y per step (m)")
    parser.add_argument("--bias-theta", type=float, default=0.0,
                         help="Constant additive drift on theta per step (rad)")
    parser.add_argument("--noise-std-v", type=float, default=0.0,
                         help="Stddev of zero-mean Gaussian noise on realized linear velocity")
    parser.add_argument("--noise-std-w", type=float, default=0.0,
                         help="Stddev of zero-mean Gaussian noise on realized angular velocity")
    parser.add_argument("--patch-x-start", type=float, default=None,
                         help="Start x (m) of a path-correlated disturbance patch: a smooth "
                              "raised-cosine bump added to realized x-drift per step over "
                              "[patch-x-start, patch-x-end], zero outside it. Models a "
                              "localized real-world effect (e.g. a patch of rough terrain) "
                              "the GP should learn to associate with that stretch of the path.")
    parser.add_argument("--patch-x-end", type=float, default=None,
                         help="End x (m) of the disturbance patch (see --patch-x-start)")
    parser.add_argument("--patch-magnitude", type=float, default=0.05,
                         help="Peak per-step x-drift (m) at the patch's center")
    parser.add_argument("--seed", type=int, default=None,
                         help="RNG seed for reproducible noise")
    parser.add_argument("--num-trials", type=int, default=6,
                         help="Number of trials to run, refitting the GP between each")
    parser.add_argument("--num-restarts", type=int, default=0,
                         help="Optimizer restarts used when refitting the GP between trials")
    parser.add_argument("--max-dataset-size", type=int, default=2000,
                         help="Cap on total accumulated (a_k, g_hat_k) samples kept across trials")
    parser.add_argument("--plot-each-trial", action='store_true',
                         help="Show the path-tracking animation after every trial (default: only summary plots)")
    parser.add_argument("--debug-gp", action='store_true',
                         help="Print fitted hyperparameters and evaluate the GP mean at a few query points "
                              "right after each refit, to sanity-check the block before the next trial's solve")
    return parser.parse_args()


args_cli = parse_args()
rng = np.random.default_rng(args_cli.seed)

v_max = 4.0
v_min = 0.0
w_max = 0.339
w_min = -0.339
v_ref = 0.25 * v_max
wheel_base = 0.6

lin_acc_max = 2.0
ang_acc_max = 0.85

Q_lat = 60
Q_lon = 60
Q_theta = 5

R1 = 0.0
R2 = 0.0

Acc_R1 = 0.0
Acc_R2 = 0

sim_time = 100

# Add localized disturbances
def path_patch_disturbance(x):
    x0, x1 = args_cli.patch_x_start, args_cli.patch_x_end
    if x0 is None or x1 is None or not (x0 <= x <= x1):
        return 0.0
    t = (x - x0) / (x1 - x0)
    return args_cli.patch_magnitude * 0.5 * (1 - np.cos(2 * np.pi * t))

def shift_timestep(step, t0, state_init, u, f, last_u):
    v_cmd, w_cmd = float(u[0, 0]), float(u[1, 0])

    v_realized = v_cmd + args_cli.bias_v + rng.normal(0.0, args_cli.noise_std_v)
    w_realized = w_cmd + args_cli.bias_w + rng.normal(0.0, args_cli.noise_std_w)
    u_realized = ca.DM([v_realized, w_realized])

    f_value = f(state_init, u_realized, last_u, wheel_base)
    next_state = state_init + (step * f_value)

    next_state[0] += args_cli.bias_x + path_patch_disturbance(float(state_init[0]))
    next_state[1] += args_cli.bias_y
    next_state[2] += args_cli.bias_theta

    t0 = t0 + step
    u0 = ca.horzcat(u[:, 1:], ca.reshape(u[:, -1], -1, 1))

    return t0, next_state, u0


def DM2Arr(dm):
    return np.array(dm.full())


# Remove duplicate rows from DS - stops oversaturation with numerous repeats
# Unncessary for T&R approach
def dedup_dataset(a_hist, g_hist, tol=1e-3):
    if a_hist.shape[0] == 0:
        return a_hist, g_hist

    keys = np.round(a_hist / tol).astype(np.int64)
    _, first_idx = np.unique(keys[::-1], axis=0, return_index=True)
    kept = np.sort(a_hist.shape[0] - 1 - first_idx)  # back to chronological order

    return a_hist[kept], {dim: g_hist[dim][kept] for dim in g_hist}


def build_zero_gp_block():
    A_local = ca.DM.zeros(n_local, input_size).reshape((-1, 1))
    valid_mask = ca.DM.zeros(n_local, 1)
    alpha_zero = ca.DM.zeros(n_local, 1)  # valid_mask all-zero makes k_star all-zero regardless of alpha
    ell = ca.DM.ones(input_size, 1)
    sf2 = ca.DM(1.0)

    block = ca.vertcat(A_local, valid_mask)
    for _ in range(3):
        block = ca.vertcat(block, alpha_zero, ell, sf2)
    return block


def build_gp_block(a_hist, g_hist, params_by_dim, query_state=None):
    n_have = a_hist.shape[0]
    n_take = min(n_have, n_local)

    A_local = np.zeros((n_local, input_size))
    g_local = {"x": np.zeros(n_local), "y": np.zeros(n_local), "yaw": np.zeros(n_local)}
    valid_mask = np.zeros(n_local)

    if n_take > 0:
        if query_state is not None:
            dists = np.linalg.norm(a_hist[:, :2] - np.asarray(query_state)[:2], axis=1)
            take_idx = np.argsort(dists)[:n_take]
        else:
            take_idx = np.arange(n_have - n_take, n_have)

        A_local[:n_take] = a_hist[take_idx]
        valid_mask[:n_take] = 1.0
        for dim in ("x", "y", "yaw"):
            g_local[dim][:n_take] = g_hist[dim][take_idx]

    block = ca.vertcat(
        ca.DM(A_local).reshape((-1, 1)),
        ca.DM(valid_mask),
    )
    for dim in ("x", "y", "yaw"):
        p = params_by_dim[dim]
        length_scales = np.atleast_1d(p["length_scales"])
        alpha_dim = compute_gp_alpha(A_local, g_local[dim], valid_mask,
                                      length_scales, p["sigma_f2"], p["sigma_n2"])
        block = ca.vertcat(
            block,
            ca.DM(alpha_dim),
            ca.DM(length_scales),
            ca.DM(p["sigma_f2"]),
        )
    return block


path_x = np.linspace(0, 30, 10000)
path_y = 0.5 * path_x + np.sin(2 * np.pi * path_x / 10)
path_mat = np.zeros((np.size(path_x), 3))
path_mat[:, 0] = path_x
path_mat[:, 1] = path_y
path_mat[:, 2] = np.arctan2(np.gradient(path_y), np.gradient(path_x))
path_p = np.zeros_like(path_x)
for i in range(1, np.size(path_p)):
    path_p[i] = path_p[i - 1] + np.hypot(path_x[i] - path_x[i - 1], path_y[i] - path_y[i - 1]) \
                + 0.25 * np.abs(path_mat[i, 2] - path_mat[i - 1, 2])

x_init, y_init, theta_init = path_mat[0, :]

lbx = ca.DM.zeros((n_states * (N + 1) + n_controls * N, 1))
ubx = ca.DM.zeros((n_states * (N + 1) + n_controls * N, 1))

lbx[0: n_states * (N + 1): n_states] = -ca.inf
lbx[1: n_states * (N + 1): n_states] = -ca.inf
lbx[2: n_states * (N + 1): n_states] = -ca.inf

ubx[0: n_states * (N + 1): n_states] = ca.inf
ubx[1: n_states * (N + 1): n_states] = ca.inf
ubx[2: n_states * (N + 1): n_states] = ca.inf

lbx[n_states * (N + 1)::2] = v_min
ubx[n_states * (N + 1)::2] = v_max
lbx[n_states * (N + 1) + 1::2] = w_min
ubx[n_states * (N + 1) + 1::2] = w_max

lbg = ca.DM.zeros((n_states * (N + 1) + N + (N - 1) * n_controls, 1))
ubg = ca.DM.zeros((n_states * (N + 1) + N + (N - 1) * n_controls, 1))

lbg[n_states * (N + 1):n_states * (N + 1) + N] = -ca.inf
ubg[n_states * (N + 1):n_states * (N + 1) + N] = ca.inf

lbg[n_states * (N + 1) + N:-1:2] = -lin_acc_max * step_horizon
ubg[n_states * (N + 1) + N:-1:2] = lin_acc_max * step_horizon
lbg[n_states * (N + 1) + N + 1:-1:2] = -ang_acc_max * step_horizon
ubg[n_states * (N + 1) + N + 1:-1:2] = ang_acc_max * step_horizon

args = {'lbg': lbg, 'ubg': ubg, 'lbx': lbx, 'ubx': ubx}


def run_trial(a_dataset, g_dataset, params_by_dim):
    state_init = ca.DM([x_init, y_init, theta_init])
    t0 = 0
    t = ca.DM(t0)

    u0 = 0.1 * ca.DM.ones((n_controls, N))
    X0 = ca.repmat(state_init, 1, N + 1)

    mpc_iter = 0
    cat_states = DM2Arr(X0)
    cat_controls = DM2Arr(u0[:, 0])
    times = np.array([[0]])
    last_u = u0[:, 0]
    state_target = path_mat[-1, :]
    p_state = 0

    a_log = []
    g_log = {"x": [], "y": [], "yaw": []}
    lat_errors = []
    patch_lat_errors = []  # subset of lat_errors while x is inside the disturbance patch, if any
    predict_errs = []  # (in_patch, actual_next - solver_predicted_next) per step, for --debug-gp

    reached_path_end = False

    main_loop = time()
    while (ca.norm_2(state_init - state_target) > 2e-1) and (mpc_iter * step_horizon < sim_time) \
            and not reached_path_end:
        t1 = time()

        if params_by_dim is None:
            gp_block = build_zero_gp_block()
        else:
            gp_block = build_gp_block(a_dataset, g_dataset, params_by_dim,
                                       query_state=DM2Arr(state_init).flatten())

        args['p'] = ca.vertcat(state_init)

        horizon_weights = np.ones(N)
        beyond_end_steps = []
        for i in range(1, N + 1):
            p_target = p_state + v_ref * step_horizon * i
            beyond_end = p_target > path_p[-1]
            p_idx = np.argmin(np.abs(path_p - p_target))
            args['p'] = ca.vertcat(args['p'], ca.DM(path_mat[p_idx, :]))
            if beyond_end:
                horizon_weights[i - 1] = 0.0
                beyond_end_steps.append(i - 1)

        state_target = ca.DM(path_mat[p_idx, :])

        args['p'] = ca.vertcat(args['p'], ca.DM(last_u))
        args['p'] = ca.vertcat(args['p'], ca.DM(horizon_weights))
        args['p'] = ca.vertcat(args['p'], ca.DM(wheel_base))
        args['p'] = ca.vertcat(args['p'], ca.DM(Q_lat))
        args['p'] = ca.vertcat(args['p'], ca.DM(Q_lon))
        args['p'] = ca.vertcat(args['p'], ca.DM(Q_theta))
        args['p'] = ca.vertcat(args['p'], ca.DM(R1))
        args['p'] = ca.vertcat(args['p'], ca.DM(R2))
        args['p'] = ca.vertcat(args['p'], ca.DM(Acc_R1))
        args['p'] = ca.vertcat(args['p'], ca.DM(Acc_R2))

        args['p'] = ca.vertcat(args['p'], gp_block)

        expected_p_size = solver.size_in('p')[0]
        assert args['p'].numel() == expected_p_size, (
            f"Constructed p has {args['p'].numel()} elements, "
            f"solver expects {expected_p_size} -- check ordering against P in bicycle_gp_dist_solver_pt.py"
        )

        args['x0'] = ca.vertcat(
            ca.reshape(X0, n_states * (N + 1), 1),
            ca.reshape(u0, n_controls * N, 1)
        )

        sol = solver(
            x0=args['x0'], lbx=args['lbx'], ubx=args['ubx'],
            lbg=args['lbg'], ubg=args['ubg'], p=args['p']
        )
        if not solver.stats()["success"]:
            print(f"  solver failed at step {mpc_iter}: {solver.stats()['return_status']}")
            break

        u = ca.reshape(sol['x'][n_states * (N + 1):], n_controls, N)
        X0 = ca.reshape(sol['x'][: n_states * (N + 1)], n_states, N + 1)

        if args_cli.debug_gp and (mpc_iter < 5 or mpc_iter % 50 == 0):
            print(f"  [debug-gp] step {mpc_iter}: state_init={DM2Arr(state_init).flatten()} "
                  f"u[:,0]={DM2Arr(u[:, 0]).flatten()} p_state={p_state:.3f}")

        cat_states = np.dstack((cat_states, DM2Arr(X0)))
        cat_controls = np.hstack((cat_controls, DM2Arr(u[:, 0])))
        t = np.vstack((t, t0))

        state_before = state_init
        con_applied = u[:, 0]
        u_km1 = last_u

        solver_predicted_next = DM2Arr(X0[:, 1]).flatten()

        t0, state_next, u0 = shift_timestep(step_horizon, t0, state_init, u, motion_model, last_u)

        if args_cli.debug_gp:
            predict_err = DM2Arr(state_next).flatten() - solver_predicted_next
            x_now = float(state_before[0])
            in_patch = (args_cli.patch_x_start is not None and args_cli.patch_x_end is not None
                        and args_cli.patch_x_start <= x_now <= args_cli.patch_x_end)
            predict_errs.append((in_patch, predict_err))

        x_nom = np.array(kinematicModel(
            DM2Arr(state_before).flatten(),
            DM2Arr(con_applied).flatten(),
            DM2Arr(u_km1).flatten(),
            step_horizon,
            alpha=[alpha_v, alpha],
            L=wheel_base,
        ))
        g_hat = DM2Arr(state_next).flatten() - x_nom
        g_hat[2] = np.arctan2(np.sin(g_hat[2]), np.cos(g_hat[2]))

        a_k = np.concatenate([
            DM2Arr(state_before).flatten(),
            DM2Arr(u_km1).flatten(),
            DM2Arr(con_applied).flatten(),
            DM2Arr(u_km1).flatten(),
        ])
        a_log.append(a_k)
        g_log["x"].append(g_hat[0])
        g_log["y"].append(g_hat[1])
        g_log["yaw"].append(g_hat[2])

        state_init = state_next
        last_u = ca.vertcat(u[0, 0], (1 - alpha) * last_u[1] + alpha * u[1, 0])

        state_init_np = DM2Arr(state_init).flatten()
        closest_idx = np.argmin(np.linalg.norm(path_mat - state_init_np, axis=1))
        p_state = path_p[closest_idx]
        reached_path_end = closest_idx == len(path_p) - 1
        step_lat_error = np.linalg.norm(path_mat[closest_idx, :2] - state_init_np[:2])
        lat_errors.append(step_lat_error)
        if args_cli.patch_x_start is not None and args_cli.patch_x_end is not None \
                and args_cli.patch_x_start <= state_init_np[0] <= args_cli.patch_x_end:
            patch_lat_errors.append(step_lat_error)

        X0 = ca.horzcat(X0[:, 1:], ca.reshape(X0[:, -1], -1, 1))

        t2 = time()
        times = np.vstack((times, t2 - t1))
        mpc_iter += 1

    main_loop_time = time()
    ss_error = float(ca.norm_2(state_init - state_target))
    mean_tracking_error = float(np.mean(lat_errors)) if lat_errors else float('nan')
    mean_patch_error = float(np.mean(patch_lat_errors)) if patch_lat_errors else float('nan')

    patch_str = f", patch-region error: {mean_patch_error:.4f} ({len(patch_lat_errors)} steps)" \
        if patch_lat_errors else ""
    print(f"  trial time: {main_loop_time - main_loop:.2f}s, "
          f"avg iter: {np.array(times).mean() * 1000:.1f}ms, "
          f"final error: {ss_error:.3f}, mean tracking error: {mean_tracking_error:.4f}{patch_str}")

    a_log_arr = np.array(a_log) if a_log else np.zeros((0, input_size))

    return {
        "cat_states": cat_states,
        "cat_controls": cat_controls,
        "times": times,
        "final_error": ss_error,
        "mean_tracking_error": mean_tracking_error,
        "mean_patch_error": mean_patch_error,
        "a_log": a_log_arr,
        "g_log": {k: np.array(v) for k, v in g_log.items()},
    }


###############################################################################

if __name__ == '__main__':
    a_dataset = np.zeros((0, input_size))
    g_dataset = {"x": np.zeros(0), "y": np.zeros(0), "yaw": np.zeros(0)}
    params_by_dim = None  # trial 0 runs with the all-zero GP block

    trial_mean_errors = []
    trial_final_errors = []
    trial_patch_errors = []
    last_result = None

    for trial in range(args_cli.num_trials):
        print(f"Trial {trial}: dataset size = {a_dataset.shape[0]}")

        if args_cli.debug_gp and params_by_dim is not None:
            print(f"  [debug-gp] refit on {a_dataset.shape[0]} samples:")
            for dim, p in params_by_dim.items():
                print(f"    {dim}: sigma_f2={p['sigma_f2']:.6g} sigma_n2={p['sigma_n2']:.6g} "
                      f"length_scales={np.round(np.atleast_1d(p['length_scales']), 3)}")

            def debug_query(label, query_state):
                n_take = min(a_dataset.shape[0], n_local)
                dists = np.linalg.norm(a_dataset[:, :2] - query_state[:2], axis=1)
                nearest_idx = np.argsort(dists)[:n_take]
                print(f"    nearest-neighbor distances to {label}: {np.round(np.sort(dists)[:n_take], 3)}")
                neighbor_x = a_dataset[nearest_idx, 0]
                print(f"    nearest-neighbor x-range: [{neighbor_x.min():.3f}, {neighbor_x.max():.3f}] "
                      f"(n_local={n_local}; capped/clustered here means the local window can't "
                      f"see the full disturbance region if it's wider than this span)")

                a_query = np.concatenate([query_state, np.zeros(6)])
                preds = {}
                for dim, fn in (("x", gp_mean_x), ("y", gp_mean_y), ("yaw", gp_mean_yaw)):
                    p = params_by_dim[dim]
                    length_scales = np.atleast_1d(p["length_scales"])
                    A_local_dbg = np.zeros((n_local, input_size))
                    A_local_dbg[:n_take] = a_dataset[nearest_idx]
                    valid_mask_dbg = np.zeros(n_local)
                    valid_mask_dbg[:n_take] = 1.0
                    g_local_dbg = np.zeros(n_local)
                    g_local_dbg[:n_take] = g_dataset[dim][nearest_idx]
                    alpha_dbg = compute_gp_alpha(A_local_dbg, g_local_dbg, valid_mask_dbg,
                                                  length_scales, p["sigma_f2"], p["sigma_n2"])
                    out = fn(
                        a_query=ca.DM(a_query),
                        A_local=ca.DM(A_local_dbg),
                        valid_mask=ca.DM(valid_mask_dbg),
                        length_scales=ca.DM(length_scales),
                        sigma_f2=ca.DM(p["sigma_f2"]),
                        alpha=ca.DM(alpha_dbg),
                    )["mean"]
                    preds[dim] = float(out)
                    print(f"    predicted mean at {label}, dim {dim}: {float(out):.6f}")
                return preds

            debug_query("trial start", np.array([x_init, y_init, theta_init]))

            if args_cli.patch_x_start is not None and args_cli.patch_x_end is not None:
                patch_center_x = 0.5 * (args_cli.patch_x_start + args_cli.patch_x_end)
                patch_idx = np.argmin(np.abs(path_x - patch_center_x))
                patch_query_state = path_mat[patch_idx, :]
                debug_query(f"patch center (x={patch_center_x:.1f})", patch_query_state)

        result = run_trial(a_dataset, g_dataset, params_by_dim)
        last_result = result

        trial_mean_errors.append(result["mean_tracking_error"])
        trial_final_errors.append(result["final_error"])
        trial_patch_errors.append(result["mean_patch_error"])

        if args_cli.plot_each_trial:
            simulate_path_tracking(result["cat_states"], result["cat_controls"],
                                    result["times"], step_horizon, N, path_mat, save=False)

        # Fold this trial's samples into the running dataset, then refit
        a_dataset = np.vstack([a_dataset, result["a_log"]])
        for dim in ("x", "y", "yaw"):
            g_dataset[dim] = np.concatenate([g_dataset[dim], result["g_log"][dim]])

        n_before_dedup = a_dataset.shape[0]
        a_dataset, g_dataset = dedup_dataset(a_dataset, g_dataset)
        if args_cli.debug_gp and a_dataset.shape[0] < n_before_dedup:
            print(f"  [debug-gp] dedup: {n_before_dedup} -> {a_dataset.shape[0]} samples")

        if a_dataset.shape[0] > args_cli.max_dataset_size:
            a_dataset = a_dataset[-args_cli.max_dataset_size:]
            for dim in ("x", "y", "yaw"):
                g_dataset[dim] = g_dataset[dim][-args_cli.max_dataset_size:]

        if trial < args_cli.num_trials - 1:
            y_stack = np.stack([g_dataset["x"], g_dataset["y"], g_dataset["yaw"]], axis=1)
            if args_cli.debug_gp:
                for i, dim in enumerate(("x", "y", "yaw")):
                    print(f"  [debug-gp] g_hat[{dim}] mean={y_stack[:, i].mean():.6f} "
                          f"std={y_stack[:, i].std():.6f} min={y_stack[:, i].min():.6f} "
                          f"max={y_stack[:, i].max():.6f}")
            params_by_dim = fitAllDimensions(a_dataset, y_stack, num_restarts=args_cli.num_restarts)

    print('\n\n')
    print('mean tracking error per trial:', trial_mean_errors)
    print('final error per trial:', trial_final_errors)
    if args_cli.patch_x_start is not None and args_cli.patch_x_end is not None:
        print('mean patch-region error per trial:', trial_patch_errors)

    fig, axes = plt.subplots(1, 2, figsize=(10, 4))
    axes[0].plot(range(args_cli.num_trials), trial_mean_errors, marker='o')
    axes[0].set_xlabel('Trial')
    axes[0].set_ylabel('Mean tracking error (m)')
    axes[0].set_title('Learning curve: mean tracking error')

    axes[1].plot(range(args_cli.num_trials), trial_final_errors, marker='o')
    axes[1].set_xlabel('Trial')
    axes[1].set_ylabel('Final error (m)')
    axes[1].set_title('Learning curve: final error')

    fig.tight_layout()
    plt.show()

    if last_result is not None:
        simulate_path_tracking(last_result["cat_states"], last_result["cat_controls"],
                                last_result["times"], step_horizon, N, path_mat, save=False)
