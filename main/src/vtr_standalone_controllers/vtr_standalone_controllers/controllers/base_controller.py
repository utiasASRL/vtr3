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

from geometry_msgs.msg import Twist
import csv
import os
import time
from datetime import datetime


def make_timing_log_path(base_dir="~/vtr_timing_logs"):
    # Always resolve to an absolute path -- a relative base_dir (e.g.
    # "./timing_logs/GP/") would otherwise land wherever the node's
    # process happened to have as its working directory at launch time
    # (e.g. VTRTEMP from a tmuxp session), which is not a predictable or
    # discoverable location.
    base_dir = os.path.abspath(os.path.expanduser(base_dir))
    os.makedirs(base_dir, exist_ok=True)
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    return os.path.join(base_dir, f"timing_{timestamp}.csv")

class TimingLogger:
    """Appends (timestamp, label, duration_ms) rows to a CSV, one write per
    call -- no buffering, so a hard kill loses at most the in-flight row."""

    def __init__(self, path):
        self._path = path
        if self._path and not os.path.exists(self._path):
            with open(self._path, "w", newline="", encoding="utf-8") as f:
                csv.writer(f).writerow(["timestamp", "label", "duration_ms"])

    def log(self, label, duration_s):
        if not self._path:
            return
        with open(self._path, "a", newline="", encoding="utf-8") as f:
            csv.writer(f).writerow([time.time(), label, duration_s * 1000.0])


class RowLogger:
    """Appends fixed-schema rows to a CSV, one write per call -- no
    buffering, so a hard kill loses at most the in-flight row. Unlike
    TimingLogger's fixed 3-column schema, the column names are given at
    construction time so callers can log whatever fields they need (e.g.
    a pose trajectory or a per-step MPC prediction) without inventing a
    new logger class per use case."""

    def __init__(self, path, fieldnames):
        self._path = path
        self._fieldnames = fieldnames
        if self._path and not os.path.exists(self._path):
            with open(self._path, "w", newline="", encoding="utf-8") as f:
                csv.writer(f).writerow(fieldnames)

    def log(self, *values):
        if not self._path:
            return
        if len(values) != len(self._fieldnames):
            raise ValueError(
                f"RowLogger expected {len(self._fieldnames)} values {self._fieldnames}, got {len(values)}")
        with open(self._path, "a", newline="", encoding="utf-8") as f:
            csv.writer(f).writerow(values)


_LEVELS = {"debug": 10, "info": 20, "warning": 30, "error": 40}


class _PrintLogger:
  """Fallback logger used when no ROS logger is supplied, e.g. in the
  standalone sim harnesses under tests/scripts/. Filters by level like a
  real logger would -- default "info" so the per-cycle debug diagnostics
  (ref/cur/errors, GP predictions, training-row buffering) don't flood a
  multi-trial sim run's console; pass level="debug" to see them."""

  def __init__(self, level="info"):
    self._level = _LEVELS.get(level, _LEVELS["info"])

  def _log(self, level, msg):
    if _LEVELS[level] >= self._level:
      print(f"[{level.upper()}] {msg}")

  def debug(self, msg): self._log("debug", msg)
  def info(self, msg): self._log("info", msg)
  def warning(self, msg): self._log("warning", msg)
  def error(self, msg): self._log("error", msg)


class BaseController:
  """Interface for a standalone controller's control law.

  Subclass this and implement compute_command(). The node hosting this
  controller is responsible for ROS I/O (subscriptions, publishers,
  timers); the controller only turns the latest state into a command.
  """

  def __init__(self, params: dict, logger=None):
    self.params = params
    self.logger = logger if logger is not None else _PrintLogger()

  def compute_command(self, path_msg, pose_msg, ref_vel=1.0, sid=-1,
                       linear_vel=None, angular_vel=None, odometry_pose=None) -> Twist:
    """Compute a control command from the current path and robot pose.

    Args:
      path_msg: latest nav_msgs/Path (or None if not yet received)
      pose_msg: latest robot pose in the same frame as path_msg (an
        Odometry-shaped wrapper around robot_pose_in_path_frame's
        PoseStamped -- note this is NOT a real nav_msgs/Odometry and
        carries no twist; use linear_vel/angular_vel for velocity), or
        None if not yet received
      ref_vel: latest reference velocity, for controllers that need it
      sid: latest trunk vertex ID (topological map node currently
        localized/tracking against), for controllers that log data keyed
        by graph vertex
      linear_vel: latest measured body-frame linear velocity
        (geometry_msgs/Vector3) from the real odometry topic's
        twist.twist.linear, or None if odometry hasn't been received yet
      angular_vel: latest measured body-frame angular velocity
        (geometry_msgs/Vector3) from the real odometry topic's
        twist.twist.angular, or None if odometry hasn't been received yet
      odometry_pose: latest geometry_msgs/Pose from the real odometry
        topic's pose.pose, or None if odometry hasn't been received yet.
        Unlike pose_msg (trunk-vertex-relative, resets at each vertex),
        this is in a single continuous frame (whatever odometry publishes
        in, e.g. odom/world) -- for diagnostic logging/plotting only, not
        used by any tracking math (see gp_mpc.py's pose-trajectory logger).

    Returns:
      geometry_msgs/Twist command to publish.
    """
    raise NotImplementedError

  def on_stale(self):
    """Called by the hosting node when inputs have been stale for longer
    than its long-staleness threshold (distinct from the short threshold
    that zeroes the published command). Default: no-op; subclasses that
    buffer state to flush (e.g. training data) should override this."""
    pass
