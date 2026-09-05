"""
Multi-trial simulation harness for GPFeedbackLinearizedBicycleController.

Unlike fbl_mpc_sim.py (single trial, no learning), this harness runs
--n-trials repeated episodes against a *fixed* injected disturbance,
constructing a fresh controller instance each trial and persisting the
GP training log / fitted hyperparameters to disk between trials -- this
exercises the actual __init__-time load / shutdown-time fit-and-save
mechanism the controller relies on, rather than bypassing it.

The result is a learning curve: tracking error per trial should shrink
as the GP accumulates experience of the (fixed) disturbance across
trials, mirroring the iterative-learning result from Ostafew et al. and
Wang et al.

Usage:
    python3 gp_fbl_mpc_sim.py --bias-psi 0.05 --n-trials 15
    python3 gp_fbl_mpc_sim.py --bias-psi 0.05 --n-trials 15 --clear-state
"""
import argparse
import os
import sys
import time

import numpy as np
import matplotlib.pyplot as plt

try:
    import rclpy
except ImportError:
    rclpy = None

from vtr_standalone_controllers.controllers.gp_fbl_mpc import (
    GPFeedbackLinearizedBicycleController,
)



# --------------------------------------------------------------------------
# Minimal duck-typed message stand-ins -- same as fbl_mpc_sim.py, duplicated
# here to keep this harness fully standalone (no dependency on that file's
# exact location).
# --------------------------------------------------------------------------
class _Vector3:
    def __init__(self, x, y, z=0.0):
        self.x, self.y, self.z = x, y, z


class _Quaternion:
    def __init__(self, x, y, z, w):
        self.x, self.y, self.z, self.w = x, y, z, w


def quaternion_from_yaw(yaw):
    return _Quaternion(0.0, 0.0, np.sin(yaw / 2.0), np.cos(yaw / 2.0))


class _Pose:
    def __init__(self, x, y, yaw):
        self.position = _Vector3(x, y)
        self.orientation = quaternion_from_yaw(yaw)


class _PoseStamped:
    def __init__(self, x, y, yaw):
        self.pose = _Pose(x, y, yaw)


class _PoseWithCovariance:
    def __init__(self, x, y, yaw):
        self.pose = _Pose(x, y, yaw)


class MockPath:
    def __init__(self, xs, ys, yaws):
        self.poses = [_PoseStamped(x, y, yaw) for x, y, yaw in zip(xs, ys, yaws)]


class MockOdometry:
    def __init__(self, x, y, yaw):
        self.pose = _PoseWithCovariance(x, y, yaw)


def build_reference_path(length=15.0, n_points=500):
    path_x = np.linspace(0, length, n_points)
    path_y = 0.5 * np.sin(2 * np.pi * path_x / 10)
    path_yaw = np.arctan2(np.gradient(path_y), np.gradient(path_x))
    return path_x, path_y, path_yaw


def bicycle_step(state, v, psi, wheelbase, dt):
    x, y, theta = state
    x += dt * v * np.cos(theta)
    y += dt * v * np.sin(theta)
    theta += dt * (v / wheelbase) * np.tan(psi)
    return np.array([x, y, theta])


def parse_args():
    p = argparse.ArgumentParser(description="GP-FBL-MPC multi-trial learning-curve harness")
    p.add_argument("--dt", type=float, default=0.1)
    p.add_argument("--wheelbase", type=float, default=2.0)
    p.add_argument("--N", type=int, default=15)
    p.add_argument("--q-lat", type=float, default=1.0)
    p.add_argument("--q-head", type=float, default=1.0)
    p.add_argument("--r", type=float, default=1.0)
    p.add_argument("--max-steering-angle-deg", type=float, default=30.0)
    p.add_argument("--ref-vel", type=float, default=1.0)
    p.add_argument("--n-steps", type=int, default=300)
    p.add_argument("--init-lateral-offset", type=float, default=0.06)

    # Fixed, systematic disturbance -- held constant across all trials, so
    # the learning curve reflects the GP progressively correcting for it.
    p.add_argument("--bias-v", type=float, default=0.0)
    p.add_argument("--bias-psi", type=float, default=0.2,
                    help="Constant steering bias, applied every trial -- "
                         "the thing the GP is expected to learn to correct")
    p.add_argument("--noise-std-v", type=float, default=0.02)
    p.add_argument("--noise-std-psi", type=float, default=0.02)
    p.add_argument("--seed", type=int, default=0)

    p.add_argument("--n-trials", type=int, default=15)
    p.add_argument("--collect-trials", type=int, default=0,
                    help="Run this many trials FIRST with GP correction "
                         "forcibly disabled -- just accumulating raw "
                         "disturbance data (with the configured noise) "
                         "without fitting anything. After this many "
                         "trials, a single fit is done on the full "
                         "accumulated dataset, and normal learning "
                         "(fit-every-trial) resumes for the remainder of "
                         "--n-trials. Larger, more diverse datasets before "
                         "the first fit make the GP hyperparameter "
                         "optimization much less prone to the "
                         "near-zero-noise / pinned-lengthscale instability "
                         "seen with small, narrow-coverage datasets.")
    p.add_argument("--gp-data-path", type=str, default="/tmp/gp_fbl_mpc_sim_data.csv")
    p.add_argument("--gp-param-path", type=str, default="/tmp/gp_fbl_mpc_sim_params.yaml")
    p.add_argument("--gp-num-restarts", type=int, default=0)
    p.add_argument("--clear-state", action="store_true",
                    help="Delete any existing data/param files before starting, "
                         "for a clean from-scratch learning run")
    p.add_argument("--no-plot", action="store_true")
    p.add_argument("--learning-curve-path", type=str,
                    default="./outputs/gp/gp_fbl_mpc_learning_curve.png",
                    help="Where to save the RMS/max-error-vs-trial plot")
    p.add_argument("--final-trial-path", type=str,
                    default="./outputs/gp/gp_fbl_mpc_final_trial.png",
                    help="Where to save the final-trial detail plot")
    return p.parse_args()


def build_controller(args, disable_gp=False):
    params = {
        "dt": args.dt,
        "L": args.wheelbase,
        "N": args.N,
        "q_lat": args.q_lat,
        "q_head": args.q_head,
        "r": args.r,
        "max_steering_angle": np.radians(args.max_steering_angle_deg),
        "gp_data_path": args.gp_data_path,
        "gp_param_path": args.gp_param_path,
        "gp_num_restarts": args.gp_num_restarts,
        "disable_gp": disable_gp
    }
    controller = GPFeedbackLinearizedBicycleController(params)
    if disable_gp:
        # Force no correction even if a prior fit exists on disk -- used
        # during the data-collection-only phase, where we want raw
        # experience under the *uncorrected* controller, not a partially
        # (possibly badly) fit one influencing what gets collected.
        controller._gp_models = None
    return controller


def run_one_trial(args, path, seed, disable_gp=False, skip_fit=False):
    """
    Runs a single simulated episode with a *freshly constructed* controller
    (so __init__'s _load_gp_from_previous_run actually exercises whatever
    was persisted by the previous trial), then explicitly triggers the
    write/fit/save sequence at the end -- this bypasses relying on __del__,
    which isn't reliably called at a deterministic point, especially when
    running many trials in one process.

    disable_gp: force no GP correction this trial, regardless of what's
        on disk -- used for the data-collection-only phase.
    skip_fit: log data but don't refit/save at the end of this trial --
        also used for the collection phase, so the (possibly unstable)
        small-dataset fit never happens until collection is complete.

    NOTE: this calls the controller's underscore-prefixed methods directly
    (_write_gp_training_data, _fit_gp_from_data). That's a sign the
    controller class would benefit from a public save()/shutdown() method
    exposing this sequence -- worth adding there rather than relying on a
    test harness reaching into "private" methods long-term.
    """
    rng = np.random.default_rng(seed)
    controller = build_controller(args, disable_gp=disable_gp)

    path_x, path_y, path_yaw = path
    path_msg = MockPath(path_x, path_y, path_yaw)

    state = np.array([0.0, args.init_lateral_offset, 0.0])
    xs, ys = [state[0]], [state[1]]
    lateral_errors, heading_errors, psi_cmds = [], [], []
    step_times = []

    # Measured body-frame velocity, as a real odometry.twist.twist would
    # report it -- updated at the end of each step from that step's
    # realized (bias+noise-affected) motion, so at step k it reflects what
    # was actually measured up through step k-1, not the not-yet-computed
    # command for step k. angular_vel.z is the realized yaw rate implied
    # by the bicycle model (v*tan(psi)/L), not the commanded psi itself.
    linear_vel = _Vector3(0.0, 0.0, 0.0)
    angular_vel = _Vector3(0.0, 0.0, 0.0)

    for step in range(args.n_steps):
        odom_msg = MockOdometry(state[0], state[1], state[2])

        t0 = time.perf_counter()
        command = controller.compute_command(
            path_msg, odom_msg, ref_vel=args.ref_vel,
            linear_vel=linear_vel, angular_vel=angular_vel)
        step_times.append(time.perf_counter() - t0)
        v_cmd = command.linear.x
        psi_cmd = command.angular.z
        psi_cmds.append(psi_cmd)

        delta_l, delta_h = controller.compute_state_mapping(path_msg, odom_msg)
        lateral_errors.append(delta_l)
        heading_errors.append(delta_h)

        v_realized = v_cmd + args.bias_v + rng.normal(0.0, args.noise_std_v)
        psi_realized = psi_cmd + args.bias_psi + rng.normal(0.0, args.noise_std_psi)
        psi_realized = np.clip(
            psi_realized,
            -np.radians(args.max_steering_angle_deg),
            np.radians(args.max_steering_angle_deg),
        )
        linear_vel = _Vector3(v_realized, 0.0, 0.0)
        angular_vel = _Vector3(0.0, 0.0, (v_realized / args.wheelbase) * np.tan(psi_realized))

        state = bicycle_step(state, v_realized, psi_realized, args.wheelbase, args.dt)
        xs.append(state[0])
        ys.append(state[1])

        if state[0] >= path_x[-1]:
            break

    # Explicitly persist this trial's experience, rather than relying on
    # __del__ / garbage collection timing. Fitting is skipped during the
    # collection-only phase -- data still gets written, just not fit yet.
    controller._write_gp_training_data()
    if not skip_fit:
        controller._fit_gp_from_data()

    lateral_errors = np.array(lateral_errors)
    heading_errors = np.array(heading_errors)
    step_times = np.array(step_times)

    return {
        "path_x": path_x, "path_y": path_y,
        "xs": np.array(xs), "ys": np.array(ys),
        "lateral_errors": lateral_errors,
        "heading_errors": heading_errors,
        "psi_cmds": np.array(psi_cmds),
        "rms_lat": float(np.sqrt(np.mean(lateral_errors ** 2))),
        "max_lat": float(np.max(np.abs(lateral_errors))),
        "used_gp": controller._gp_models is not None,
        "mean_step_time_ms": float(np.mean(step_times) * 1000),
        "max_step_time_ms": float(np.max(step_times) * 1000),
        "p95_step_time_ms": float(np.percentile(step_times, 95) * 1000),
    }


def plot_learning_curve(rms_history, max_history, gp_active_history, out_path):
    fig, ax = plt.subplots(figsize=(8, 5))
    trials = np.arange(1, len(rms_history) + 1)

    ax.plot(trials, rms_history, "o-", label="RMS lateral error")
    ax.plot(trials, max_history, "s--", label="Max lateral error", alpha=0.7)

    # Mark the first trial where a fitted GP was actually available and
    # used for correction (trial 1 always runs uncorrected, since there's
    # no prior data yet).
    first_gp_trial = next((i + 1 for i, used in enumerate(gp_active_history) if used), None)
    if first_gp_trial is not None:
        ax.axvline(first_gp_trial, color="gray", linestyle=":", linewidth=1,
                   label=f"GP correction active from trial {first_gp_trial}")

    ax.set_xlabel("Trial")
    ax.set_ylabel("Lateral error [m]")
    ax.set_title("Tracking error vs. trial (learning curve)")
    ax.legend()
    ax.grid(alpha=0.3)
    plt.tight_layout()
    os.makedirs(os.path.dirname(out_path) or ".", exist_ok=True)
    plt.savefig(out_path, dpi=150)
    print(f"Saved learning curve to {out_path}")


def plot_final_trial(result, out_path):
    fig, axes = plt.subplots(2, 2, figsize=(11, 8))

    axes[0, 0].plot(result["path_x"], result["path_y"], "k--", label="reference path")
    axes[0, 0].plot(result["xs"], result["ys"], "b-", label="robot trajectory")
    axes[0, 0].set_xlabel("x [m]")
    axes[0, 0].set_ylabel("y [m]")
    axes[0, 0].legend()
    axes[0, 0].set_title("Final trial trajectory")
    axes[0, 0].axis("equal")

    axes[0, 1].plot(result["lateral_errors"])
    axes[0, 1].set_title("Lateral error (Delta_L), final trial")
    axes[0, 1].set_xlabel("step")
    axes[0, 1].set_ylabel("m")

    axes[1, 0].plot(np.degrees(result["heading_errors"]))
    axes[1, 0].set_title("Heading error (Delta_H), final trial")
    axes[1, 0].set_xlabel("step")
    axes[1, 0].set_ylabel("deg")

    axes[1, 1].plot(np.degrees(result["psi_cmds"]))
    axes[1, 1].set_title("Commanded steering angle (psi), final trial")
    axes[1, 1].set_xlabel("step")
    axes[1, 1].set_ylabel("deg")

    plt.tight_layout()
    os.makedirs(os.path.dirname(out_path) or ".", exist_ok=True)
    plt.savefig(out_path, dpi=150)
    print(f"Saved final-trial detail plot to {out_path}")


def main():
    args = parse_args()

    if rclpy is not None:
        try:
            rclpy.init(args=[])
        except Exception:
            pass

    if args.clear_state:
        for path in (args.gp_data_path, args.gp_param_path):
            if os.path.exists(path):
                os.remove(path)
                print(f"Removed existing state file: {path}")

    try:
        build_controller(args)
    except Exception as e:
        print(f"Failed to construct controller: {e}", file=sys.stderr)
        sys.exit(1)

    path = build_reference_path()

    rms_history, max_history, gp_active_history = [], [], []
    final_result = None

    if args.collect_trials > 0:
        print(f"--- Collection phase: {args.collect_trials} trial(s), "
              f"GP correction disabled, no fitting ---")
        for trial in range(args.collect_trials):
            seed = args.seed + trial
            result = run_one_trial(args, path, seed, disable_gp=True, skip_fit=True)
            rms_history.append(result["rms_lat"])
            max_history.append(result["max_lat"])
            gp_active_history.append(False)
            final_result = result
            print(f"Collect {trial + 1:3d}/{args.collect_trials}  "
                  f"RMS lat = {result['rms_lat']:.4f} m  "
                  f"max lat = {result['max_lat']:.4f} m  "
                  f"(GP disabled)")

        # One fit on the full accumulated (larger, more diverse) dataset
        # before any learning-phase trial ever uses a GP correction.
        print("--- Fitting GP on accumulated collection-phase data ---")
        bootstrap_controller = build_controller(args)
        bootstrap_controller._fit_gp_from_data()

    print(f"--- Learning phase: {args.n_trials} trial(s) ---")
    for trial in range(args.n_trials):
        seed = args.seed + args.collect_trials + trial  # distinct noise realizations
        result = run_one_trial(args, path, seed)
        rms_history.append(result["rms_lat"])
        max_history.append(result["max_lat"])
        gp_active_history.append(result["used_gp"])
        final_result = result

        print(f"Trial {trial + 1:3d}/{args.n_trials}  "
              f"RMS lat = {result['rms_lat']:.4f} m  "
              f"max lat = {result['max_lat']:.4f} m  "
              f"GP active: {result['used_gp']}  "
              f"mean step = {result['mean_step_time_ms']:.2f} ms  "
              f"p95 step = {result['p95_step_time_ms']:.2f} ms")

    if not args.no_plot:
        plot_learning_curve(rms_history, max_history, gp_active_history,
                             args.learning_curve_path)
        if final_result is not None:
            plot_final_trial(final_result, args.final_trial_path)


if __name__ == "__main__":
    main()
