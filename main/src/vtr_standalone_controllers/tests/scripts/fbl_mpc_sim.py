"""
Standalone simulation harness for BicycleFeedbackLinearizedMPCController.

Simulates a bicycle-kinematic robot tracking a synthetic reference path,
using duck-typed stand-ins for nav_msgs/Path and nav_msgs/Odometry so this
can run without a live ROS2 node or message package installed. The real
controller is imported and driven exactly as it would be in the actual
stack -- this file does not reimplement or bypass any controller logic.

Usage:
    python3 fbl_mpc_sim.py
    python3 fbl_mpc_sim.py --bias-psi 0.05 --noise-std-v 0.02 --seed 1
"""
import argparse
import sys

import numpy as np
import matplotlib.pyplot as plt

try:
    import rclpy
except ImportError:
    rclpy = None

from vtr_standalone_controllers.controllers.fbl_mpc import (
    BicycleFeedbackLinearizedMPCController,
)


# --------------------------------------------------------------------------
# Minimal duck-typed message stand-ins.
#
# These match the attribute paths the controller actually reads:
#   pose_msg.pose.pose.position.{x,y}
#   pose_msg.pose.pose.orientation.{x,y,z,w}
#   path_msg.poses[i].pose.position.{x,y}
#   path_msg.poses[i].pose.orientation.{x,y,z,w}
#
# Quaternion is built directly for a planar (yaw-only) rotation --
# avoids taking a tf_transformations dependency in the harness itself,
# even though the controller under test still uses it internally.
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


# --------------------------------------------------------------------------
# Reference path: same sine-on-a-line shape used in the earlier CasADi sim,
# for rough comparability between the two controller implementations.
# --------------------------------------------------------------------------
def build_reference_path(length=30.0, n_points=2000):
    path_x = np.linspace(0, length, n_points)
    path_y = 0.5 * np.sin(2 * np.pi * path_x / 10)
    path_yaw = np.arctan2(np.gradient(path_y), np.gradient(path_x))
    return path_x, path_y, path_yaw


def bicycle_step(state, v, psi, wheelbase, dt):
    """True plant propagation. state = (x, y, theta)."""
    x, y, theta = state
    x += dt * v * np.cos(theta)
    y += dt * v * np.sin(theta)
    theta += dt * (v / wheelbase) * np.tan(psi)
    return np.array([x, y, theta])


def parse_args():
    p = argparse.ArgumentParser(description="FBL-MPC sim/test harness")
    p.add_argument("--dt", type=float, default=0.1)
    p.add_argument("--wheelbase", type=float, default=2.0)
    p.add_argument("--N", type=int, default=15)
    p.add_argument("--q-lat", type=float, default=1.0)
    p.add_argument("--q-head", type=float, default=1.0)
    p.add_argument("--r", type=float, default=1.0)
    p.add_argument("--max-steering-angle-deg", type=float, default=30.0)
    p.add_argument("--ref-vel", type=float, default=1.0)
    p.add_argument("--n-steps", type=int, default=400)

    # Unmodelled disturbance injection, applied only to the *simulated
    # plant* -- the controller's internal model never sees these, so any
    # resulting tracking error is genuine unmodelled mismatch.
    p.add_argument("--bias-v", type=float, default=0.0,
                    help="Constant additive bias on realized linear velocity")
    p.add_argument("--bias-psi", type=float, default=0.0,
                    help="Constant additive bias on realized steering angle")
    p.add_argument("--noise-std-v", type=float, default=0.0)
    p.add_argument("--noise-std-psi", type=float, default=0.0)
    p.add_argument("--seed", type=int, default=None)

    p.add_argument("--init-lateral-offset", type=float, default=0.3,
                    help="Initial y-offset from the path, to give the "
                         "controller something to correct from the start")
    p.add_argument("--no-plot", action="store_true")
    return p.parse_args()


def main():
    args = parse_args()
    rng = np.random.default_rng(args.seed)

    # Some BaseController implementations expect an active rclpy context
    # (e.g. to grab a clock or logger). Attempt init defensively; if the
    # controller doesn't need it, this is a harmless no-op.
    if rclpy is not None:
        try:
            rclpy.init(args=[])
        except Exception:
            pass

    params = {
        "dt": args.dt,
        "L": args.wheelbase,
        "N": args.N,
        "q_lat": args.q_lat,
        "q_head": args.q_head,
        "r": args.r,
        "max_steering_angle": np.radians(args.max_steering_angle_deg),
    }

    try:
        controller = BicycleFeedbackLinearizedMPCController(params)
    except Exception as e:
        print(f"Failed to construct controller: {e}", file=sys.stderr)
        print(
            "If this is due to BaseController requiring a live ROS2 node, "
            "either run with an initialized rclpy context, or temporarily "
            "stub BaseController.__init__ for isolated testing.",
            file=sys.stderr,
        )
        sys.exit(1)

    path_x, path_y, path_yaw = build_reference_path()
    path_msg = MockPath(path_x, path_y, path_yaw)

    state = np.array([0.0, args.init_lateral_offset, 0.0])

    xs, ys, thetas = [state[0]], [state[1]], [state[2]]
    lateral_errors, heading_errors, psi_cmds = [], [], []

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

        command = controller.compute_command(
            path_msg, odom_msg, ref_vel=args.ref_vel,
            linear_vel=linear_vel, angular_vel=angular_vel)
        v_cmd = command.linear.x
        psi_cmd = command.angular.z
        psi_cmds.append(psi_cmd)

        # Record the same error terms the controller itself computes,
        # purely for plotting/diagnostics.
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
        thetas.append(state[2])

        if state[0] >= path_x[-1]:
            break

    lateral_errors = np.array(lateral_errors)
    heading_errors = np.array(heading_errors)

    rms_lat = np.sqrt(np.mean(lateral_errors ** 2))
    max_lat = np.max(np.abs(lateral_errors))
    print(f"Steps run:          {len(lateral_errors)}")
    print(f"RMS lateral error:  {rms_lat:.4f} m")
    print(f"Max lateral error:  {max_lat:.4f} m")
    print(f"Final lateral err:  {lateral_errors[-1]:.4f} m")

    if not args.no_plot:
        fig, axes = plt.subplots(2, 2, figsize=(11, 8))

        axes[0, 0].plot(path_x, path_y, "k--", label="reference path")
        axes[0, 0].plot(xs, ys, "b-", label="robot trajectory")
        axes[0, 0].set_xlabel("x [m]")
        axes[0, 0].set_ylabel("y [m]")
        axes[0, 0].legend()
        axes[0, 0].set_title("Trajectory")
        axes[0, 0].axis("equal")

        axes[0, 1].plot(lateral_errors)
        axes[0, 1].set_title("Lateral error (Delta_L)")
        axes[0, 1].set_xlabel("step")
        axes[0, 1].set_ylabel("m")

        axes[1, 0].plot(np.degrees(heading_errors))
        axes[1, 0].set_title("Heading error (Delta_H)")
        axes[1, 0].set_xlabel("step")
        axes[1, 0].set_ylabel("deg")

        axes[1, 1].plot(np.degrees(psi_cmds))
        axes[1, 1].axhline(args.max_steering_angle_deg, color="r", linestyle="--", linewidth=0.8)
        axes[1, 1].axhline(-args.max_steering_angle_deg, color="r", linestyle="--", linewidth=0.8)
        axes[1, 1].set_title("Commanded steering angle (psi)")
        axes[1, 1].set_xlabel("step")
        axes[1, 1].set_ylabel("deg")

        plt.tight_layout()
        plt.savefig("./outputs/fbl_mpc_sim_result.png", dpi=150)
        print("Saved plot to fbl_mpc_sim_result.png")


if __name__ == "__main__":
    main()
