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

    controller_type = self.get_parameter('controller_type').value
    control_period_ms = self.get_parameter('control_period_ms').value
    path_topic = self.get_parameter('path_topic').value
    ref_vel_topic = self.get_parameter('ref_vel_topic').value
    odometry_topic = self.get_parameter('odometry_topic').value
    command_topic = self.get_parameter('command_topic').value

    if controller_type not in CONTROLLER_TYPES:
      raise ValueError(
          f"Unknown controller_type '{controller_type}', "
          f"expected one of {list(CONTROLLER_TYPES.keys())}")

    controller_params = self._declare_and_get_controller_params()
    self._controller = CONTROLLER_TYPES[controller_type](controller_params)

    self._latest_path = None
    self._latest_odometry = None
    self._latest_ref_vel = 1.0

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
    # msg poses are robot-local (frame_id "path", relative to the robot at
    # publish time) -- compose each with the latest odometry pose so the
    # result lives in the same frame as odometry_msg, which is what
    # compute_state_mapping()/compute_command() expect for path_msg.
    if self._latest_odometry is None:
      return
    self._latest_path = self._local_poses_to_odom_frame(msg)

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
    self._latest_odometry = msg

  def _ref_vel_callback(self, msg: Float64):
    self._latest_ref_vel = msg.data

  def _control_loop(self):
    # Controllers other than passthrough assume both are already populated
    # (e.g. they index into path_msg.poses / read odometry_msg.pose directly),
    # so skip ticks until the first message on each has arrived.
    if self._latest_path is None or self._latest_odometry is None:
      return
    command = self._controller.compute_command(
        self._latest_path, self._latest_odometry,
        ref_vel=self._latest_ref_vel)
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
