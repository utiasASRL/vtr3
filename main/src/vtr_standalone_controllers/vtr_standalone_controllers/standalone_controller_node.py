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

import traceback

import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseArray, PoseStamped, Pose
from nav_msgs.msg import Path, Odometry
from std_msgs.msg import Float64, UInt64

from vtr_standalone_controllers.controllers.passthrough_controller import PassthroughController
from vtr_standalone_controllers.controllers.fbl_mpc import BicycleFeedbackLinearizedMPCController
from vtr_standalone_controllers.controllers.gp_fbl_mpc import GPFeedbackLinearizedBicycleController
from vtr_standalone_controllers.controllers.gp_neighbor_fbl_mpc import GPNeighborFeedbackLinearizedBicycleController
from vtr_standalone_controllers.controllers.gp_mpc import GPMPCBicycleController


class _PoseWithCovariance:
  """Duck-typed stand-in for nav_msgs/Odometry's pose.pose accessor."""
  def __init__(self, pose: Pose):
    self.pose = pose


class _OdometryLike:
  """Wraps a bare geometry_msgs/PoseStamped so it satisfies the
  odometry_msg.pose.pose.{position,orientation} access pattern the
  controllers already use, without changing their interface."""
  def __init__(self, pose_stamped: PoseStamped):
    self.header = pose_stamped.header
    self.pose = _PoseWithCovariance(pose_stamped.pose)

# Map of controller "type" param -> controller class. Register new
# controller implementations here as they are added.
CONTROLLER_TYPES = {
  'passthrough': PassthroughController,
  'bicycle_fl_mpc': BicycleFeedbackLinearizedMPCController,
  'gp_fl_mpc': GPFeedbackLinearizedBicycleController,
  'gp_neighbor_fbl_mpc': GPNeighborFeedbackLinearizedBicycleController,
  'gp_mpc': GPMPCBicycleController,
}


class StandaloneControllerNode(Node):
  """Standalone (non-VTR-plugin) path-following controller node.

  Subscribes to VTR's local reference-pose array and the robot's pose in
  that same frame, runs a pluggable control law at a fixed rate, and
  publishes a Twist command. Namespace, topics, control rate and
  controller-specific parameters are all set via YAML.
  """

  def __init__(self):
    # controller_params.* is a free-form map whose keys depend on
    # controller_type (see base_controller.yaml for per-type examples),
    # so it's declared from YAML overrides rather than known up front.
    super().__init__(
        'standalone_controller',
        automatically_declare_parameters_from_overrides=True)

    self._declare_if_needed('controller_type', 'passthrough')
    self._declare_if_needed('control_period_ms', 100)
    self._declare_if_needed('path_topic', 'local_mpc_ref_pose_array')
    self._declare_if_needed('robot_pose_topic', 'robot_pose_in_path_frame')
    self._declare_if_needed('command_topic', 'command')
    # VTR's MPC reference forward velocity (vtr_path_planning's "ref_vel").
    self._declare_if_needed('ref_vel_topic', 'ref_vel')
    # vtr_tactic's RvizTacticCallback publishes real measured body-frame
    # linear/angular velocity on "odometry" (twist.twist) -- used here only
    # for that velocity, not for pose/frame purposes (robot_pose_topic
    # above already covers that, in the correct trunk-vertex frame).
    self._declare_if_needed('odometry_topic', 'odometry')
    # Current trunk vertex ID (topological map node), from
    # BaseReferenceAdjustmentMPCPathTracker's "trunk_vertex_id".
    self._declare_if_needed('sid_topic', 'trunk_vertex_id')
    self._declare_if_needed('max_input_age_s', 0.5)
    self._declare_if_needed('long_stale_threshold_s', 10.0)

    controller_type = self.get_parameter('controller_type').value
    control_period_ms = self.get_parameter('control_period_ms').value
    path_topic = self.get_parameter('path_topic').value
    ref_vel_topic = self.get_parameter('ref_vel_topic').value
    robot_pose_topic = self.get_parameter('robot_pose_topic').value
    odometry_topic = self.get_parameter('odometry_topic').value
    sid_topic = self.get_parameter('sid_topic').value
    command_topic = self.get_parameter('command_topic').value
    self._max_input_age_s = self.get_parameter('max_input_age_s').value
    self._long_stale_threshold_s = self.get_parameter('long_stale_threshold_s').value

    if controller_type not in CONTROLLER_TYPES:
      raise ValueError(
          f"Unknown controller_type '{controller_type}', "
          f"expected one of {list(CONTROLLER_TYPES.keys())}")

    controller_params = self._declare_and_get_controller_params()
    self.get_logger().info(
        f"Constructing '{controller_type}' with controller_params: {controller_params}")
    self._controller = CONTROLLER_TYPES[controller_type](controller_params, logger=self.get_logger())

    self._latest_path = None
    self._latest_robot_pose = None
    self._latest_ref_vel = 1.0
    self._latest_linear_vel = None
    self._latest_angular_vel = None
    self._latest_odometry_pose = None  # msg.pose.pose from "odometry" -- continuous (non-vertex-resetting) frame, for logging/plotting only
    self._latest_sid = -1
    self._waiting_for_inputs_logged = False
    self._stale_logged = False
    self._stale_onstale_fired = False
    # Wall-clock receive times (node clock), used for staleness checks --
    # independent of whether upstream publishers stamp their headers.
    self._path_received_time = None
    self._robot_pose_received_time = None

    self._path_sub = self.create_subscription(
        PoseArray, path_topic, self._path_callback, 10)
    self._robot_pose_sub = self.create_subscription(
        PoseStamped, robot_pose_topic, self._robot_pose_callback, 10)
    self._ref_vel_sub = self.create_subscription(
        Float64, ref_vel_topic, self._ref_vel_callback, 10)
    self._odometry_sub = self.create_subscription(
        Odometry, odometry_topic, self._odometry_callback, 10)
    self._sid_sub = self.create_subscription(
        UInt64, sid_topic, self._sid_callback, 10)
    self._command_pub = self.create_publisher(Twist, command_topic, 10)

    self._control_timer = self.create_timer(
        control_period_ms / 1000.0, self._control_loop)

    self.get_logger().info(
        f"Standalone controller '{controller_type}' started "
        f"(path: {path_topic}, robot_pose: {robot_pose_topic}, "
        f"odometry: {odometry_topic}, sid: {sid_topic}, "
        f"command: {command_topic})")

  def _declare_if_needed(self, name, default_value):
    if not self.has_parameter(name):
      self.declare_parameter(name, default_value)

  def _declare_and_get_controller_params(self) -> dict:
    """Collect controller-specific parameters from the 'controller_params' YAML map, e.g.:
        controller_params:
          dt: 0.1
          L: 0.65
          gp_data_path: /path/to/data.csv
    """
    return {
        name: param.value
        for name, param in self.get_parameters_by_prefix('controller_params').items()
    }

  def _path_callback(self, msg: PoseArray):
    self.get_logger().debug(f"Received path message: {msg}")
    # msg poses are already in the trunk-vertex ("path") frame that
    # robot_pose_in_path_frame is also expressed in -- pass them through
    # unchanged into a Path-shaped wrapper for the controllers, no frame
    # composition needed (see the comment in __init__).
    if self._latest_path is None:
      self.get_logger().info(f"Received first path message ({len(msg.poses)} poses).")
    self._latest_path = self._pose_array_to_path(msg)
    self._path_received_time = self.get_clock().now()

  def _pose_array_to_path(self, pose_array: PoseArray) -> Path:
    path = Path()
    path.header = pose_array.header
    for pose in pose_array.poses:
      pose_stamped = PoseStamped()
      pose_stamped.header = pose_array.header
      pose_stamped.pose = pose
      path.poses.append(pose_stamped)
    return path

  def _robot_pose_callback(self, msg: PoseStamped):
    self.get_logger().debug(f"Received robot pose message: {msg}")
    if self._latest_robot_pose is None:
      self.get_logger().info("Received first robot pose message.")
    self._latest_robot_pose = _OdometryLike(msg)
    self._robot_pose_received_time = self.get_clock().now()

  def _ref_vel_callback(self, msg: Float64):
    self.get_logger().debug(f"Received ref_vel message: {msg}")
    self._latest_ref_vel = msg.data

  def _odometry_callback(self, msg: Odometry):
    self.get_logger().debug(f"Received odometry message: {msg}")
    self._latest_linear_vel = msg.twist.twist.linear
    self._latest_angular_vel = msg.twist.twist.angular
    self._latest_odometry_pose = msg.pose.pose

  def _sid_callback(self, msg: UInt64):
    self.get_logger().debug(f"Received sid message: {msg}")
    self._latest_sid = msg.data

  def _control_loop(self):
    # Controllers other than passthrough assume both are already populated
    # (e.g. they index into path_msg.poses / read the pose directly),
    # so skip ticks until the first message on each has arrived.
    if self._latest_path is None or self._latest_robot_pose is None:
      if not self._waiting_for_inputs_logged:
        self.get_logger().warning(
            "Waiting for path and robot pose before starting control "
            f"(path: {'ok' if self._latest_path is not None else 'missing'}, "
            f"robot_pose: {'ok' if self._latest_robot_pose is not None else 'missing'}).")
        self._waiting_for_inputs_logged = True
      self._command_pub.publish(Twist())
      return
    if self._waiting_for_inputs_logged:
      self.get_logger().info("Path and robot pose received -- control loop is now active.")
      self._waiting_for_inputs_logged = False

    now = self.get_clock().now()
    path_age_s = (now - self._path_received_time).nanoseconds / 1e9
    robot_pose_age_s = (now - self._robot_pose_received_time).nanoseconds / 1e9
    if path_age_s > self._max_input_age_s or robot_pose_age_s > self._max_input_age_s:
      if not self._stale_logged:
        self.get_logger().warning(
            f"Stale inputs (max age {self._max_input_age_s}s) -- "
            f"path age: {path_age_s:.3f}s, robot_pose age: {robot_pose_age_s:.3f}s. "
            "Publishing zero command until fresh messages arrive.")
        self._stale_logged = True

      max_age_s = max(path_age_s, robot_pose_age_s)
      if max_age_s > self._long_stale_threshold_s and not self._stale_onstale_fired:
        self.get_logger().warning(
            f"Inputs stale for over {self._long_stale_threshold_s}s "
            f"(max age {max_age_s:.3f}s) -- notifying controller via on_stale().")
        try:
          self._controller.on_stale()
        except Exception:
          self.get_logger().error(
              f"controller.on_stale() raised an exception:\n{traceback.format_exc()}")
        self._stale_onstale_fired = True

      self._command_pub.publish(Twist())
      return
    if self._stale_logged:
      self.get_logger().info("Inputs are fresh again -- resuming control.")
      self._stale_logged = False
      self._stale_onstale_fired = False

    try:
      command = self._controller.compute_command(
          self._latest_path, self._latest_robot_pose,
          ref_vel=self._latest_ref_vel, sid=self._latest_sid,
          linear_vel=self._latest_linear_vel, angular_vel=self._latest_angular_vel,
          odometry_pose=self._latest_odometry_pose)
    except Exception:
      self.get_logger().error(
          f"compute_command() raised an exception:\n{traceback.format_exc()}")
      self._command_pub.publish(Twist())
      return
    self._command_pub.publish(command)


def main(args=None):
  rclpy.init(args=args)
  node = StandaloneControllerNode()
  try:
    rclpy.spin(node)
  finally:
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
  main()
