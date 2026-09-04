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
from geometry_msgs.msg import Twist, PoseArray, PoseStamped, Quaternion
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Float64

from vtr_standalone_controllers.controllers.passthrough_controller import PassthroughController
from vtr_standalone_controllers.controllers.fbl_mpc import BicycleFeedbackLinearizedMPCController
from vtr_standalone_controllers.controllers.gp_fbl_mpc import GPFeedbackLinearizedBicycleController


def yaw_from_quaternion(q):
  """Extract yaw from a quaternion, assuming zero roll/pitch (planar motion)."""
  siny_cosp = 2 * (q.w * q.z + q.x * q.y)
  cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
  return np.arctan2(siny_cosp, cosy_cosp)


def yaw_to_quaternion(yaw):
  q = Quaternion()
  q.z = np.sin(yaw / 2.0)
  q.w = np.cos(yaw / 2.0)
  return q

# Map of controller "type" param -> controller class. Register new
# controller implementations here as they are added.
CONTROLLER_TYPES = {
  'passthrough': PassthroughController,
  'bicycle_fl_mpc': BicycleFeedbackLinearizedMPCController,
  'gp_fl_mpc': GPFeedbackLinearizedBicycleController,
}


class StandaloneControllerNode(Node):
  """Standalone (non-VTR-plugin) path-following controller node.

  Subscribes to a path and odometry topic, runs a pluggable control law
  at a fixed rate, and publishes a Twist command. Namespace, topics,
  control rate and controller-specific parameters are all set via YAML.
  """

  def __init__(self):
    # controller_params.* is a free-form map whose keys depend on
    # controller_type (see base_controller.yaml for per-type examples),
    # so it's declared from YAML overrides rather than known up front.
    super().__init__(
        'standalone_controller',
        automatically_declare_parameters_from_overrides=True)

    # automatically_declare_parameters_from_overrides above already declared
    # any of these that the params file provides -- only fill in defaults
    # for the ones it didn't, to avoid ParameterAlreadyDeclaredException.
    self._declare_if_needed('controller_type', 'passthrough')
    self._declare_if_needed('control_period_ms', 100)
    # VTR publishes the MPC's rolled-out reference trajectory as a PoseArray
    # in the robot-local frame (vtr_path_planning's "local_mpc_ref_pose_array").
    self._declare_if_needed('path_topic', 'local_mpc_ref_pose_array')
    self._declare_if_needed('odometry_topic', 'odometry')
    self._declare_if_needed('command_topic', 'command')
    # VTR's MPC reference forward velocity (vtr_path_planning's "ref_vel").
    self._declare_if_needed('ref_vel_topic', 'ref_vel')
    # Max age (wall-clock, since this node received the message) before
    # path/odometry are considered stale and control is paused.
    self._declare_if_needed('max_input_age_s', 0.5)

    controller_type = self.get_parameter('controller_type').value
    control_period_ms = self.get_parameter('control_period_ms').value
    path_topic = self.get_parameter('path_topic').value
    ref_vel_topic = self.get_parameter('ref_vel_topic').value
    odometry_topic = self.get_parameter('odometry_topic').value
    command_topic = self.get_parameter('command_topic').value
    self._max_input_age_s = self.get_parameter('max_input_age_s').value

    if controller_type not in CONTROLLER_TYPES:
      raise ValueError(
          f"Unknown controller_type '{controller_type}', "
          f"expected one of {list(CONTROLLER_TYPES.keys())}")

    controller_params = self._declare_and_get_controller_params()
    self.get_logger().info(
        f"Constructing '{controller_type}' with controller_params: {controller_params}")
    self._controller = CONTROLLER_TYPES[controller_type](controller_params)

    self._latest_path = None
    self._latest_odometry = None
    self._latest_ref_vel = 1.0
    self._waiting_for_inputs_logged = False
    self._stale_logged = False
    # Wall-clock receive times (node clock), used for staleness checks --
    # independent of whether upstream publishers stamp their headers.
    self._path_received_time = None
    self._odometry_received_time = None

    self._path_sub = self.create_subscription(
        PoseArray, path_topic, self._path_callback, 10)
    self._odometry_sub = self.create_subscription(
        Odometry, odometry_topic, self._odometry_callback, 10)
    self._ref_vel_sub = self.create_subscription(
        Float64, ref_vel_topic, self._ref_vel_callback, 10)
    self._command_pub = self.create_publisher(Twist, command_topic, 10)

    self._control_timer = self.create_timer(
        control_period_ms / 1000.0, self._control_loop)

    self.get_logger().info(
        f"Standalone controller '{controller_type}' started "
        f"(path: {path_topic}, odometry: {odometry_topic}, "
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
    # msg poses are robot-local (frame_id "path", relative to the robot at
    # publish time) -- compose each with the latest odometry pose so the
    # result lives in the same frame as odometry_msg, which is what
    # compute_state_mapping()/compute_command() expect for path_msg.
    if self._latest_odometry is None:
      self.get_logger().debug(
          "Received path message but no odometry yet -- dropping until odometry arrives.")
      return
    if self._latest_path is None:
      self.get_logger().info(f"Received first path message ({len(msg.poses)} poses).")
    self._latest_path = self._local_poses_to_odom_frame(msg)
    self._path_received_time = self.get_clock().now()

  def _local_poses_to_odom_frame(self, local_poses: PoseArray) -> Path:
    odom_pose = self._latest_odometry.pose.pose
    rx = odom_pose.position.x
    ry = odom_pose.position.y
    robot_yaw = yaw_from_quaternion(odom_pose.orientation)
    cos_yaw, sin_yaw = np.cos(robot_yaw), np.sin(robot_yaw)

    path = Path()
    path.header = local_poses.header
    for local_pose in local_poses.poses:
      lx, ly = local_pose.position.x, local_pose.position.y
      local_yaw = yaw_from_quaternion(local_pose.orientation)

      pose_stamped = PoseStamped()
      pose_stamped.header = local_poses.header
      pose_stamped.pose.position.x = rx + cos_yaw * lx - sin_yaw * ly
      pose_stamped.pose.position.y = ry + sin_yaw * lx + cos_yaw * ly
      pose_stamped.pose.position.z = local_pose.position.z
      pose_stamped.pose.orientation = yaw_to_quaternion(robot_yaw + local_yaw)
      path.poses.append(pose_stamped)

    return path

  def _odometry_callback(self, msg: Odometry):
    self.get_logger().debug(f"Received odometry message: {msg}")
    if self._latest_odometry is None:
      self.get_logger().info("Received first odometry message.")
    self._latest_odometry = msg
    self._odometry_received_time = self.get_clock().now()

  def _ref_vel_callback(self, msg: Float64):
    self.get_logger().debug(f"Received ref_vel message: {msg}")
    self._latest_ref_vel = msg.data

  def _control_loop(self):
    # Controllers other than passthrough assume both are already populated
    # (e.g. they index into path_msg.poses / read odometry_msg.pose directly),
    # so skip ticks until the first message on each has arrived.
    if self._latest_path is None or self._latest_odometry is None:
      if not self._waiting_for_inputs_logged:
        self.get_logger().warning(
            "Waiting for path and odometry before starting control "
            f"(path: {'ok' if self._latest_path is not None else 'missing'}, "
            f"odometry: {'ok' if self._latest_odometry is not None else 'missing'}).")
        self._waiting_for_inputs_logged = True
      self._command_pub.publish(Twist())
      return
    if self._waiting_for_inputs_logged:
      self.get_logger().info("Path and odometry received -- control loop is now active.")
      self._waiting_for_inputs_logged = False

    now = self.get_clock().now()
    path_age_s = (now - self._path_received_time).nanoseconds / 1e9
    odometry_age_s = (now - self._odometry_received_time).nanoseconds / 1e9
    if path_age_s > self._max_input_age_s or odometry_age_s > self._max_input_age_s:
      if not self._stale_logged:
        self.get_logger().warning(
            f"Stale inputs (max age {self._max_input_age_s}s) -- "
            f"path age: {path_age_s:.3f}s, odometry age: {odometry_age_s:.3f}s. "
            "Publishing zero command until fresh messages arrive.")
        self._stale_logged = True
      self._command_pub.publish(Twist())
      return
    if self._stale_logged:
      self.get_logger().info("Inputs are fresh again -- resuming control.")
      self._stale_logged = False

    try:
      command = self._controller.compute_command(
          self._latest_path, self._latest_odometry,
          ref_vel=self._latest_ref_vel)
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
