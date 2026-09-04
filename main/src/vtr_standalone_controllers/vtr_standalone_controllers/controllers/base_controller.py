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


class _PrintLogger:
  """Fallback logger used when no ROS logger is supplied, e.g. in the
  standalone sim harnesses under tests/scripts/."""

  def debug(self, msg): print(f"[DEBUG] {msg}")
  def info(self, msg): print(f"[INFO] {msg}")
  def warning(self, msg): print(f"[WARN] {msg}")
  def error(self, msg): print(f"[ERROR] {msg}")


class BaseController:
  """Interface for a standalone controller's control law.

  Subclass this and implement compute_command(). The node hosting this
  controller is responsible for ROS I/O (subscriptions, publishers,
  timers); the controller only turns the latest state into a command.
  """

  def __init__(self, params: dict, logger=None):
    self.params = params
    self.logger = logger if logger is not None else _PrintLogger()

  def compute_command(self, path_msg, odometry_msg, ref_vel=1.0, sid=-1) -> Twist:
    """Compute a control command from the current path and odometry.

    Args:
      path_msg: latest nav_msgs/Path (or None if not yet received)
      odometry_msg: latest nav_msgs/Odometry (or None if not yet received)
      ref_vel: latest reference velocity, for controllers that need it
      sid: latest T&R segment ID, for controllers that log data keyed by segment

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
