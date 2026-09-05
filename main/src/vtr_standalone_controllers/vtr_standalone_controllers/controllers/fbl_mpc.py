import numpy as np
from numpy.linalg import inv
import time
import scipy.linalg
from vtr_standalone_controllers.controllers.base_controller import BaseController, TimingLogger, make_timing_log_path 
import rclpy
from geometry_msgs.msg import Twist

def yaw_from_quaternion(q):
    """Extract yaw from a quaternion, assuming zero roll/pitch (planar motion)."""
    siny_cosp = 2 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
    return np.arctan2(siny_cosp, cosy_cosp)


class BicycleFeedbackLinearizedMPCController(BaseController):
    def __init__(self, params: dict, logger=None):
        super().__init__(params, logger=logger)
        self._dt = params.get("dt", 0.1)  # Time step
        self._wheelbase = params.get("L", 2.0)    # Wheelbase length
        self._N = params.get("N", 15)     # Prediction horizon
        self._q_lat = params.get("q_lat", 1.0)  # Lateral error weight
        self._q_head = params.get("q_head", 1.0)  # Heading
        self._r = params.get("r", 1.0)  # Control effort weight
        self._max_steering_angle = params.get("max_steering_angle", np.radians(30))  # Max steering angle in radians
        self._L = self.constructL(self.F)
        self._M = self.constructM(self.F, self.G)
        self._MQM_p_R_inv = -np.linalg.inv(self.M.T @ self.Q @ self.M + self.R)
        self._MQ = self.M.T @ self.Q
        self._z = np.zeros(2)
        self._nu = np.zeros(self._N,)
        self._z_prev = np.zeros(2)
        timing_log_path = make_timing_log_path("~/vtr_timing_logs/FBL/")
        self._timing_logger = self._timing = TimingLogger(timing_log_path)
        self.logger.info(f"[fbl_mpc] timing log: '{timing_log_path}'")

    def _build_reference_trajectory(self, path_msg, nearest_idx, v):
        path_poses = path_msg.poses
        xs = np.array([p.pose.position.x for p in path_poses])
        ys = np.array([p.pose.position.y for p in path_poses])
        yaws = np.array([yaw_from_quaternion(p.pose.orientation) for p in path_poses])
    
        tail_x, tail_y = xs[nearest_idx:], ys[nearest_idx:]
        seg_len = np.hypot(np.diff(tail_x), np.diff(tail_y))
        cum_arc = np.concatenate(([0.0], np.cumsum(seg_len)))
    
        ref = np.zeros((self._N - 1, 3))
        for j in range(1, self._N):
            target_s = j * v * self._dt
            offset = int(np.searchsorted(cum_arc, target_s))
            idx = min(nearest_idx + offset, len(path_poses) - 1)
            ref[j - 1] = [xs[idx], ys[idx], yaws[idx]]
        return ref

    def compute_command(self, path_msg, pose_msg, ref_vel=1, sid=-1,
                        linear_vel=None, angular_vel=None, odometry_pose=None) -> Twist:
        t_0 = time.perf_counter()
        command = Twist()
        if ref_vel < 0.1:
            return command

        # Made available from the node's "trunk_vertex_id"/"odometry"
        # subscriptions for future use (e.g. as additional GP/model inputs)
        # -- not yet consumed by the control law below.
        self._sid = sid
        self._linear_vel = linear_vel
        self._angular_vel = angular_vel

        rx = pose_msg.pose.pose.position.x
        ry = pose_msg.pose.pose.position.y
        robot_yaw = yaw_from_quaternion(pose_msg.pose.pose.orientation)
        q_k = np.array([rx, ry, robot_yaw])
    
        nearest_idx, delta_l, delta_h = self._nearest_index_and_errors(path_msg, rx, ry, robot_yaw)
        v = ref_vel

        ref_pose = path_msg.poses[nearest_idx].pose
        ref_x, ref_y = ref_pose.position.x, ref_pose.position.y
        ref_yaw = yaw_from_quaternion(ref_pose.orientation)
        print(
            f"[fbl_mpc] ref=({ref_x:.3f}, {ref_y:.3f}, {np.degrees(ref_yaw):.1f}deg) "
            f"cur=({rx:.3f}, {ry:.3f}, {np.degrees(robot_yaw):.1f}deg) "
            f"delta_l={delta_l:.3f} delta_h={np.degrees(delta_h):.1f}deg"
        )

        self.update_z(delta_l, delta_h, v)
    
        dz_k = self._z - self._z_prev
    
        self.shift_control_sequence()
        reference_trajectory = self._build_reference_trajectory(path_msg, nearest_idx, v)
        y_k = self.compute_y_k(q_k, delta_l, delta_h, self._nu, v, reference_trajectory)
    
        delta_nu_seq = self.compute_delta_u_k(self._nu, dz_k, y_k)
        u_full = delta_nu_seq + self._nu
        nu_k = u_full[0]
    
        psi_k = self.map_Nu_to_Psi(nu_k, v, delta_h)
        psi_k = np.clip(psi_k, -self._max_steering_angle, self._max_steering_angle)
    
        self._nu = u_full
    
        command.linear.x = v
        command.angular.z = psi_k
        self._timing_logger.log("Solve", time.perf_counter() - t_0)
        return command

    def _nearest_index_and_errors(self, path_msg, rx, ry, robot_yaw):
        path_poses = path_msg.poses
        if len(path_poses) == 0:
            raise ValueError("Empty path passed to compute_state_mapping")

        dists = [
            (p.pose.position.x - rx) ** 2 + (p.pose.position.y - ry) ** 2
            for p in path_poses
        ]
        nearest_idx = int(np.argmin(dists))
        nearest_pose = path_poses[nearest_idx]

        path_yaw = yaw_from_quaternion(nearest_pose.pose.orientation)
        dx = rx - nearest_pose.pose.position.x
        dy = ry - nearest_pose.pose.position.y
        delta_l = -np.sin(path_yaw) * dx + np.cos(path_yaw) * dy
        delta_h = np.arctan2(np.sin(robot_yaw - path_yaw), np.cos(robot_yaw - path_yaw))

        return nearest_idx, delta_l, delta_h


    def compute_state_mapping(self, path_msg, pose_msg) -> tuple[float, float]:
        rx = pose_msg.pose.pose.position.x
        ry = pose_msg.pose.pose.position.y
        robot_yaw = yaw_from_quaternion(pose_msg.pose.pose.orientation)
        _, delta_l, delta_h = self._nearest_index_and_errors(path_msg, rx, ry, robot_yaw)
        return delta_l, delta_h

    def update_z(self, delta_l, delta_h, v):
        self._z_prev = self._z.copy()
        self._z = np.array([delta_l, v *np.sin(delta_h)])
    
    def map_Nu_to_Psi(self, Nu_k, v, eps_h):
        denom = v*v * np.cos(eps_h)
        numer = self._wheelbase * Nu_k 

        return np.arctan2(numer, denom)

    def compute_y_k(self, q_k, delta_l_k, delta_h_k, u_prev_seq, v, reference_trajectory):
        z = np.array([delta_l_k, v * np.sin(delta_h_k)])
        blocks = [z]
        q = np.array(q_k, dtype=float)
        eps_h = delta_h_k
    
        for j in range(self._N - 1):
            omega_j = u_prev_seq[j] / (v * np.cos(eps_h))
    
            theta = q[2]
            q = q + self._dt * np.array([v * np.cos(theta), v * np.sin(theta), omega_j])
    
            x_d, y_d, theta_d = reference_trajectory[j]
            dx, dy = q[0] - x_d, q[1] - y_d
            eps_l = -np.sin(theta_d) * dx + np.cos(theta_d) * dy
            eps_h = np.arctan2(np.sin(q[2] - theta_d), np.cos(q[2] - theta_d))
    
            z = np.array([eps_l, v * np.sin(eps_h)])
            blocks.append(z)
    
        return np.concatenate(blocks)

    def shift_control_sequence(self):
        self._nu[:-1] = self._nu[1:]
 
    @property
    def F(self):
        # State transition matrix for the linearized system
        return np.array([[1, self._dt], [0, 1]])
    
    @property
    def G(self):
        # Control input matrix for the linearized system
        # Double integrator, so this works out the same as marshall 2023
        return np.array([[(self._dt**2) / 2], [self._dt]])

    @property
    def Q(self):
        return np.kron(np.eye(self._N), np.diag([self._q_lat, self._q_head]))

    @property
    def R(self):
        return self._r * np.eye(self._N)

    @property
    def M(self):
        return self._M

    @property
    def L(self):
        return self._L

    def constructL(self, F):
        # Vector of F - dynamics of FL system w.r.t. the virtual state vector z_k
        # | F  |
        # | F^2|
        # | .  |
        # | F^p|
        L = np.zeros((self._N * F.shape[0], F.shape[1]))
        for i in range(self._N):
            L[i * F.shape[0]:(i + 1) * F.shape[0], :] = np.linalg.matrix_power(F, i+1)
        return L
    
    def constructM(self, F, G):
        # Vector of G - Lower triangular matrix of G - dynamics of FL system w.r.t. the virtual input vector nu_k
        # | G   0 ... 0 0 |
        # | FG  G ... 0 0 |
        # | . . . . . . . |
        # F^(p-1)G F^(p-2)G ... FG 0 |
        M = np.zeros((self._N * F.shape[0], self._N * G.shape[1]))
        for i in range(self._N):
            for j in range(i + 1):
                M[i * F.shape[0]:(i + 1) * F.shape[0], j * G.shape[1]:(j + 1) * G.shape[1]] = np.linalg.matrix_power(F, i - j) @ G
        return M

    def compute_delta_u_k(self, u_k_m1, dz_k, y_k):
        L = self.L
        R = self.R

        delta_nu_k = self._MQM_p_R_inv @(self._MQ @(y_k + L @ dz_k) + R @ u_k_m1)

        return delta_nu_k
