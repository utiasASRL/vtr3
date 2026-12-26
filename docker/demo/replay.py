#!/usr/bin/env python3
"""Run one teach or one repeat of VT&R3 on a recorded FoMo session.

Starts the vtr_navigation node, gives it the same mission commands as the FoMo
wrapper of the authors (https://github.com/utiasASRL/fomo_rtr_wrapper), and
publishes the radar scans and the gyro in the order of their time stamps. The
next scan is held back while the odometry of an earlier one is missing, so the
result does not depend on the speed of the computer.

usage: replay.py teach|repeat <session folder> <graph folder> <config.yaml>
"""
import json
import os
import pathlib
import signal
import subprocess
import sys
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from navtech_msgs.msg import RadarBScanMsg
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, Imu
from tf2_msgs.msg import TFMessage
from vtr_navigation_msgs.msg import GoalHandle, MissionCommand
from vtr_navigation_msgs.srv import GraphState

MAX_BACKLOG = 2  # scans sent whose odometry has not come back yet
SCAN_TIMEOUT = 5.0  # s, go on when a scan never gives an odometry message


def scan_key(nanoseconds):
  """The node passes time stamps through a double, which changes some ns."""
  return round(nanoseconds / 1e5)


def to_stamp(message_time, nanoseconds):
  message_time.sec = int(nanoseconds // 1_000_000_000)
  message_time.nanosec = int(nanoseconds % 1_000_000_000)


class Player:

  def __init__(self, session, teach):
    self.session = session
    self.teach = teach
    self.node = rclpy.create_node("fomo_player")
    self.done = {}
    reliable = QoSProfile(depth=500, reliability=ReliabilityPolicy.RELIABLE)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    self.scan_pub = self.node.create_publisher(RadarBScanMsg, "/navtech/b_scan_msg", reliable)
    self.gyro_pub = self.node.create_publisher(Imu, "/vectornav/data_raw", reliable)
    self.clock_pub = self.node.create_publisher(Clock, "/clock", 10)
    self.tf_pub = self.node.create_publisher(TFMessage, "/tf_static", latched)
    self.command_pub = self.node.create_publisher(MissionCommand, "/vtr/mission_command", 10)
    self.graph_client = self.node.create_client(GraphState, "/vtr/graph_state_srv")
    self.node.create_subscription(Odometry, "/vtr/odometry", self.on_odometry, 100)

    self.scans = sorted((session / "navtech").glob("*.png"))
    gyro = np.loadtxt(session / "vectornav.csv", delimiter=",", skiprows=1)
    self.gyro_time = (gyro[:, 0].astype(np.int64)) * 1000
    # Constant bias of the calibration file (older versions of the node have no
    # parameter for it).
    bias = json.loads((session / "calib" / "imu.json").read_text())
    bias = bias["vectornav"]["angular_velocity"]
    self.gyro_rate = gyro[:, 1:4] - np.array([bias[axis] for axis in "xyz"])
    self.now = int(self.scans[0].stem) * 1000 - 1_000_000_000

  def on_odometry(self, message):
    stamp = message.header.stamp
    self.done[scan_key(stamp.sec * 1_000_000_000 + stamp.nanosec)] = time.monotonic()

  def spin(self, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
      rclpy.spin_once(self.node, timeout_sec=0.01)

  def publish_clock(self):
    clock = Clock()
    to_stamp(clock.clock, self.now)
    self.clock_pub.publish(clock)

  def publish_transforms(self):
    message = TFMessage()
    text = (self.session / "calib" / "transforms.json").read_text()
    for entry in json.loads(text):
      tf = TransformStamped()
      to_stamp(tf.header.stamp, self.now)
      tf.header.frame_id = entry["from"]
      tf.child_frame_id = entry["to"]
      for axis in "xyz":
        setattr(tf.transform.translation, axis, entry["position"][axis])
      for axis in "xyzw":
        setattr(tf.transform.rotation, axis, entry["orientation"][axis])
      message.transforms.append(tf)
    self.tf_pub.publish(message)

  def command(self, kind, **fields):
    message = MissionCommand()
    message.type = kind
    for name, value in fields.items():
      setattr(message, name, value)
    self.command_pub.publish(message)
    self.spin(0.5)

  def start_mission(self):
    """Same commands as fomo_rtr_wrapper/start_repeat.py."""
    end = time.monotonic() + 60
    while not self.graph_client.service_is_ready():
      if time.monotonic() > end:
        raise RuntimeError("the VT&R3 node did not start")
      self.publish_clock()
      self.spin(0.2)
    future = self.graph_client.call_async(GraphState.Request())
    rclpy.spin_until_future_complete(self.node, future, timeout_sec=30)
    routes = future.result().graph_state.fixed_routes
    goal = GoalHandle()
    if self.teach:
      goal.type = GoalHandle.TEACH
    else:
      vertices = sorted(routes[0].ids)
      print(f"[replay] teach route with {len(vertices)} vertices", flush=True)
      goal.type = GoalHandle.REPEAT
      goal.waypoints = [vertices[-1]]
      self.command(MissionCommand.LOCALIZE, vertex=vertices[0])
    self.command(MissionCommand.ADD_GOAL, goal_handle=goal)
    self.command(MissionCommand.BEGIN_GOALS)
    self.spin(2.0)

  def send_gyro(self, index):
    message = Imu()
    self.now = int(self.gyro_time[index])
    to_stamp(message.header.stamp, self.now)
    message.header.frame_id = "vectornav"
    rate = self.gyro_rate[index]
    message.angular_velocity.x = float(rate[0])
    message.angular_velocity.y = float(rate[1])
    message.angular_velocity.z = float(rate[2])
    self.gyro_pub.publish(message)

  def read_scan(self, path):
    """Oxford/FoMo polar image: 8 byte time, 2 byte encoder, 1 empty column."""
    image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
    times = image[:, :8].copy().view(np.int64).ravel()
    encoder = image[:, 8:10].copy().view(np.uint16).ravel()
    power = image[:, 11:]
    message = RadarBScanMsg()
    message.b_scan_img = Image(height=power.shape[0], width=power.shape[1], encoding="8UC1", step=power.shape[1])
    message.b_scan_img.data = power.tobytes()
    stamp = int(path.stem) * 1000
    to_stamp(message.b_scan_img.header.stamp, stamp)
    message.b_scan_img.header.frame_id = "navtech"
    message.encoder_values = encoder.tolist()
    message.timestamps = times.tolist()
    return message, stamp, int(times.max()) * 1000

  def play(self):
    gyro_index = int(np.searchsorted(self.gyro_time, self.now))
    waiting, sent, lost = {}, {}, 0
    for number, path in enumerate(self.scans):
      message, stamp, end = self.read_scan(path)
      # The driver delivers a scan when its last azimuth has been measured.
      while gyro_index < len(self.gyro_time) and self.gyro_time[gyro_index] <= end:
        self.send_gyro(gyro_index)
        gyro_index += 1
        rclpy.spin_once(self.node, timeout_sec=0)
      self.now = end
      self.publish_clock()
      self.spin(0.01)
      self.scan_pub.publish(message)
      key = scan_key(stamp)
      sent[key] = waiting[key] = time.monotonic()
      while len(waiting) >= MAX_BACKLOG:
        rclpy.spin_once(self.node, timeout_sec=0.01)
        for key in list(waiting):
          if key in self.done:
            del waiting[key]
          elif time.monotonic() - waiting[key] > SCAN_TIMEOUT:
            del waiting[key]
            lost += 1
      if number % 100 == 0:
        print(f"[replay] scan {number}/{len(self.scans)}", flush=True)
    self.spin(5.0)
    delays = [self.done[k] - sent[k] for k in sent if k in self.done]
    print(
        f"[replay] scans {len(self.scans)}, with odometry {len(delays)}, "
        f"timeouts {lost}, median delay {1000 * np.median(delays):.0f} ms, "
        f"95 % {1000 * np.percentile(delays, 95):.0f} ms",
        flush=True)


def main():
  if len(sys.argv) != 5 or sys.argv[1] not in ("teach", "repeat"):
    sys.exit(__doc__)
  teach = sys.argv[1] == "teach"
  session, output = pathlib.Path(sys.argv[2]), pathlib.Path(sys.argv[3])
  output.mkdir(parents=True, exist_ok=True)
  overrides = {
      "data_dir": str(output),
      "start_new_graph": str(teach).lower(),
      "use_sim_time": "true",
      "path_planning.type": "stationary",
      "gyro_bias.z": "0.0",
      "queue_size": "500",
      "robot_frame": "base_link",
      "radar_frame": "navtech",
      "radar_topic": "/navtech/b_scan_msg",
      "gyro_frame": "vectornav",
      "gyro_topic": "/vectornav/data_raw",
      "log_debug": "false",
      "log_enabled": "[mission.state_machine, pose_graph, tactic, navigation, "
                     "radar.odometry_icp, radar.localization_icp]",
  }
  command = [
      "ros2", "run", "vtr_navigation", "vtr_navigation", "--ros-args", "-r", "__ns:=/vtr", "--params-file", sys.argv[4]
  ]
  for module in ("preprocessing.filtering", "odometry.icp", "localization.icp"):
    overrides[module + ".num_threads"] = os.environ.get("VTR_THREADS", "3")
  for name, value in overrides.items():
    command += ["-p", f"{name}:={value}"]

  rclpy.init()
  player = Player(session, teach)
  player.publish_transforms()
  log_path = output / f"node_{sys.argv[1]}_{session.name}.log"
  with open(log_path, "w", encoding="utf-8") as log:
    node = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
    try:
      player.start_mission()
      player.play()
      code = node.poll()
    finally:
      subprocess.run(["pkill", "-INT", "-f", "lib/vtr_navigation/vtr_navigation"], check=False)
      try:
        node.wait(60)
      except subprocess.TimeoutExpired:
        node.send_signal(signal.SIGKILL)
  rclpy.shutdown()
  if code is not None:
    sys.exit(f"[replay] the VT&R3 node ended early with code {code}")


if __name__ == "__main__":
  main()
