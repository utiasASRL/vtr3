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

from vtr_standalone_controllers.controllers.base_controller import BaseController


class PassthroughController(BaseController):
  """Skeleton controller: always returns a zero command.

  Placeholder default so the node can be launched and exercised end to
  end before any real control law is implemented.
  """

  def compute_command(self, path_msg, pose_msg, ref_vel=1.0, sid=-1,
                      linear_vel=None, angular_vel=None, odometry_pose=None) -> Twist:
    return Twist()
