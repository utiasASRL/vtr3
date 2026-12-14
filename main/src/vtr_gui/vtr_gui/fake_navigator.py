#!/usr/bin/env python3

# Copyright 2025, Autonomous Space Robotics Lab (ASRL)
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
"""Stand-in for the VT&R3 navigator, for developing the console without a robot.

It offers the navigator's GUI-facing topics and services for a small synthetic
pose graph and runs mission commands in a rough simulation: repeats drive along
the graph, localize succeeds when the robot is inside the search window, ADG
events go over the shared action_dependency topic, teach adds vertices as it
drives and merge proposes the nearest window vertex within 3.5 m.

  ros2 run vtr_gui fake_navigator --ros-args -r __ns:=/prof_plum/vtr -p start_vertex:=0-0
"""

import math
import uuid
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from vtr_navigation_msgs.msg import (ActionDependency, AnnotateRoute, GoalHandle, GraphRoute, GraphState, GraphVertex,
                                     MissionCommand, MoveGraph, RobotState, ServerState, UpdateWaypoint)
from vtr_navigation_msgs.srv import FollowingRoute as FollowingRouteSrv
from vtr_navigation_msgs.srv import GraphState as GraphStateSrv
from vtr_navigation_msgs.srv import RobotState as RobotStateSrv
from vtr_navigation_msgs.srv import ServerState as ServerStateSrv
from vtr_pose_graph_msgs.srv import MapInfo as MapInfoSrv

LAT0, LNG0 = 43.78220, -79.46610      # UTIAS
RATE = 20.0
SPEED = 1.0                            # m/s on repeat
TEACH_SPEED = 0.5
MATCH_RANGE = 3.5


def vid(run, minor):
  return (run << 32) | minor


def vtext(v):
  return f"{v >> 32}-{v & 0xFFFFFFFF}"


def build_graph():
  """The prototype's demo graph, in metres east/north of LAT0/LNG0."""
  pos, adj = {}, {}

  def link(a, b):
    adj.setdefault(a, []).append(b)
    adj.setdefault(b, []).append(a)

  def run(r, pts, join=None):
    for i, p in enumerate(pts):
      pos[vid(r, i)] = p
      if i:
        link(vid(r, i - 1), vid(r, i))
    if join:
      link(vid(r, join[0]), join[1])

  pts0 = []
  for i in range(31):
    if i <= 14:
      pts0.append((float(i), 0.0))
    elif i <= 22:
      t = (i - 14) / 8 * math.pi / 2
      pts0.append((14 + 5 * math.sin(t), 5 - 5 * math.cos(t)))
    else:
      pts0.append((19.0, 5.0 + i - 22))
  run(0, pts0)
  e1, s1 = pos[vid(0, 14)], (7.0, -7.5)
  run(1, [(s1[0] + (e1[0] - s1[0]) * i / 11, s1[1] + (e1[1] - s1[1]) * i / 11 - math.sin(i / 11 * math.pi) * 1.6) for i in range(11)],
      (10, vid(0, 14)))
  run(2, [(20.0 + i, 5 + 0.12 * i * i / 8) for i in range(9)], (0, vid(0, 22)))
  run(3, [(6 - 0.25 * math.sin(i / 2), 1.0 + i) for i in range(7)], (0, vid(0, 6)))
  names = {vid(0, 0): "garage", vid(0, 15): "junction", vid(0, 30): "north_end", vid(1, 0): "loading_bay",
           vid(2, 8): "east_pad", vid(3, 6): "west_yard"}
  return pos, adj, names


# corridor (route annotation) type of each demo run, as GraphState.fixed_routes reports it
RUN_TYPES = {0: 2, 1: 1, 2: 3, 3: 0}   # half-widths 1.0, 0.5, 1.5 and 0.2 m


class FakeNavigator(Node):

  def __init__(self):
    super().__init__("navigator")
    # the console reads the controller list from here, as from the real navigator
    self.declare_parameter("path_planning.planner_whitelist", ["bicycle_mpc", "bicycle_mpc_follower", "bicycle_mpc_bumper", "unicycle_mpc"])
    start = self.declare_parameter("start_vertex", "0-0").value
    # name of the synthetic graph; give robots different names to try a graph mismatch
    self.graph_name = self.declare_parameter("graph_name", "fake_demo_graph").value
    run, minor = (int(x) for x in start.split("-"))

    self.pos, self.adj, self.names = build_graph()
    self.types = {v: RUN_TYPES.get(v >> 32, 5) for v in self.pos}   # corridor type per vertex
    # graph alignment on the map, as the navigator's map info; MoveGraph changes it
    self.map = {"lat": LAT0, "lng": LNG0, "theta": 0.0, "scale": 1.0}
    self.vertex = vid(run, minor)      # where the robot really is
    self.xy = self.pos[self.vertex]
    self.heading = self._heading_at(self.vertex)
    self.estimate = None               # vertex the robot was told it is at, until localized
    self.localized = False

    self.goals = deque()               # queued GoalHandles, current first while processing
    self.state = ServerState.EMPTY
    self.goal_state = ServerState.EMPTY
    self.phase_t = 0.0
    self.route, self.route_i, self.seg_t = [], 0, 0.0
    self.events = set()
    self.teach = None                  # {run, n, prev, dist}
    self.merge = None                  # {window, match}

    dep_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1000, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
    self.graph_pub = self.create_publisher(GraphState, "graph_state", 10)
    self.robot_pub = self.create_publisher(RobotState, "robot_state", 10)
    self.server_pub = self.create_publisher(ServerState, "server_state", 10)
    self.route_pub = self.create_publisher(GraphRoute, "following_route", 10)
    self.dep_pub = self.create_publisher(ActionDependency, "action_dependency", dep_qos)
    self.create_subscription(ActionDependency, "action_dependency", self._on_dep, dep_qos)
    self.create_subscription(MissionCommand, "mission_command", self._on_command, 10)
    self.create_subscription(UpdateWaypoint, "update_waypoint", self._on_waypoint, 10)
    self.create_subscription(MoveGraph, "move_graph", self._on_move_graph, 10)
    self.create_subscription(AnnotateRoute, "annotate_route", self._on_annotate, 10)
    self.create_service(GraphStateSrv, "graph_state_srv", lambda q, r: self._fill(r, "graph_state", self._graph_msg()))
    self.create_service(RobotStateSrv, "robot_state_srv", lambda q, r: self._fill(r, "robot_state", self._robot_msg()))
    self.create_service(ServerStateSrv, "server_state_srv", lambda q, r: self._fill(r, "server_state", self._server_msg()))
    self.create_service(FollowingRouteSrv, "following_route_srv", lambda q, r: self._fill(r, "following_route", self._route_msg()))
    self.create_service(MapInfoSrv, "map_info_srv", self._map_info)
    self.create_timer(1.0 / RATE, self._step)
    self.get_logger().info(f"Fake navigator ready at {start}")

  # ------------------------------------------------------------ messages
  @staticmethod
  def _fill(res, field, value):
    setattr(res, field, value)
    return res

  def to_ll(self, p):
    m = self.map
    c, s = math.cos(m["theta"]), math.sin(m["theta"])
    x, y = m["scale"] * (p[0] * c - p[1] * s), m["scale"] * (p[0] * s + p[1] * c)
    return m["lat"] + y / 111320.0, m["lng"] + x / (111320.0 * math.cos(math.radians(m["lat"])))

  def _graph_msg(self):
    g = GraphState(name=self.graph_name, root_vid=0)
    runs = {}
    for v in sorted(self.pos):
      runs.setdefault(v >> 32, []).append(v)
    for ids in runs.values():   # one route per stretch of a run with one corridor type, as the navigator does
      route = [ids[0]]
      for v in ids[1:]:
        if self.types[v] != self.types[route[-1]]:
          g.fixed_routes.append(GraphRoute(ids=route + [v], type=self.types[route[-1]]))
          route = [v]
        else:
          route.append(v)
      g.fixed_routes.append(GraphRoute(ids=route, type=self.types[route[-1]]))
    for v, p in self.pos.items():
      lat, lng = self.to_ll(p)
      g.vertices.append(GraphVertex(id=v, neighbors=self.adj.get(v, []), lat=lat, lng=lng, theta=0.0, type=self.types[v],
                                    name=self.names.get(v, "")))
    return g

  def _robot_msg(self):
    p = self.pos[self.estimate] if (not self.localized and self.estimate is not None) else self.xy
    lat, lng = self.to_ll(p)
    s = RobotState(valid=True, lat=lat, lng=lng, theta=self.heading + self.map["theta"], localized=self.localized,
                   index=self.vertex if self.localized else -1)  # the vertex it's localized to, as the navigator reports
    if self.merge and self.merge.get("match") is not None:
      tlat, tlng = self.to_ll(self.pos[self.merge["match"]])
      s.target_valid, s.target_lat, s.target_lng, s.target_theta, s.target_localized = True, tlat, tlng, self.heading + self.map["theta"], True
    return s

  def _server_msg(self):
    s = ServerState(server_state=self.state, current_goal_state=self.goal_state, goals=list(self.goals))
    if self.state != ServerState.EMPTY and self.goals:
      s.current_goal_id = self.goals[0].id
    return s

  def _route_msg(self):
    return GraphRoute(ids=list(self.route), type=0)

  def _map_info(self, _, res):
    m = self.map
    res.map_info.set, res.map_info.lat, res.map_info.lng = True, m["lat"], m["lng"]
    res.map_info.theta, res.map_info.scale = m["theta"], m["scale"]
    return res

  def _on_move_graph(self, msg):
    # same update as GraphMapServer::moveGraphCallback
    self.map["lng"] += msg.lng
    self.map["lat"] += msg.lat
    self.map["theta"] += msg.theta
    self.map["scale"] *= msg.scale
    self.get_logger().info(f"Graph moved: {self.map}")
    self.graph_pub.publish(self._graph_msg())

  def _publish_server(self):
    self.server_pub.publish(self._server_msg())

  # ------------------------------------------------------------ commands
  def _on_command(self, cmd):
    if cmd.type == MissionCommand.ADD_GOAL:
      gh = cmd.goal_handle
      gh.id = list(uuid.uuid4().bytes)
      if gh.type == GoalHandle.REPEAT and not gh.waypoints:
        self.get_logger().warning("REPEAT without waypoints ignored")
        return
      self.goals.append(gh)
    elif cmd.type == MissionCommand.BEGIN_GOALS:
      if self.state == ServerState.EMPTY and self.goals:
        self.state, self.goal_state, self.phase_t = ServerState.PROCESSING, ServerState.STARTING, 0.0
    elif cmd.type == MissionCommand.CANCEL_GOAL:
      if all(b == 0 for b in cmd.goal_handle.id):
        self.goals.clear()
        self._end_current(keep=False)
      elif self.goals and self.state != ServerState.EMPTY and list(self.goals[0].id) == list(cmd.goal_handle.id):
        self._finish_goal()
      else:
        self.goals = deque(g for g in self.goals if list(g.id) != list(cmd.goal_handle.id))
    elif cmd.type == MissionCommand.PAUSE:
      if cmd.pause and self.state == ServerState.PROCESSING:
        self.state = ServerState.PAUSED
      elif not cmd.pause and self.state == ServerState.PAUSED:
        self.state = ServerState.PROCESSING
    elif cmd.type == MissionCommand.LOCALIZE:
      self.estimate, self.localized = cmd.vertex, False
    elif cmd.type == MissionCommand.START_MERGE:
      self.merge = {"window": list(cmd.window), "match": None}
    elif cmd.type == MissionCommand.CONFIRM_MERGE:
      if self.merge and self.merge["match"] is not None and self.teach:
        self._link(self.teach["prev"], self.merge["match"])
        self.merge = None
        self._finish_goal()
        self.graph_pub.publish(self._graph_msg())
    elif cmd.type == MissionCommand.CONTINUE_TEACH:
      self.merge = None
    self._publish_server()

  def _on_waypoint(self, msg):
    if msg.type == UpdateWaypoint.ADD and msg.name:
      self.names[msg.vertex_id] = msg.name
    else:
      self.names.pop(msg.vertex_id, None)
    self.graph_pub.publish(self._graph_msg())

  def _on_annotate(self, msg):
    # as GraphMapServer::annotateRouteCallback: set each vertex's type, republish the graph
    for v in msg.ids:
      if v in self.types:
        self.types[v] = msg.type
    self.graph_pub.publish(self._graph_msg())

  def _on_dep(self, msg):
    self.events.add((msg.robot_id, msg.event_hash))

  # ------------------------------------------------------------ simulation
  def _link(self, a, b):
    self.adj.setdefault(a, []).append(b)
    self.adj.setdefault(b, []).append(a)

  def _heading_at(self, v):
    n = self.adj[v][0]
    a, b = self.pos[v], self.pos[n]
    return math.atan2(b[1] - a[1], b[0] - a[0])

  def _bfs(self, a, b):
    prev, q = {a: None}, deque([a])
    while q:
      u = q.popleft()
      if u == b:
        path = []
        while u is not None:
          path.append(u)
          u = prev[u]
        return path[::-1]
      for w in self.adj.get(u, []):
        if w not in prev:
          prev[w] = u
          q.append(w)
    return [a]

  def _end_current(self, keep=True):
    self.route, self.route_i, self.seg_t = [], 0, 0.0
    self.teach, self.merge = None, None
    if not self.goals:
      self.state, self.goal_state = ServerState.EMPTY, ServerState.EMPTY
    else:
      self.goal_state, self.phase_t = ServerState.STARTING, 0.0
    self.route_pub.publish(self._route_msg())

  def _finish_goal(self):
    if self.goals:
      self.goals.popleft()
    self._end_current()
    self._publish_server()

  @staticmethod
  def _end_event(g):
    """The event that ends goal g early, as a success (a publish goal's is the one it raises)."""
    if g.type == GoalHandle.PUBLISH_DEPENDENCY or not g.has_dependency:
      return None
    return (g.dependency.robot_id, g.dependency.event_hash)

  def _step(self):
    dt = 1.0 / RATE
    self.robot_pub.publish(self._robot_msg())
    if self.state != ServerState.PROCESSING or not self.goals:
      return
    g = self.goals[0]
    self.phase_t += dt
    if self.goal_state == ServerState.STARTING:
      if self.phase_t >= 0.5 + g.pause_before / 1000.0 and self._end_event(g) in self.events:
        # as in VTR, a goal whose end event has already happened is finished without starting
        self.goal_state, self.phase_t = ServerState.FINISHING, 0.0
        self._publish_server()
      elif self.phase_t >= 0.5 + g.pause_before / 1000.0:
        self.goal_state, self.phase_t = ServerState.RUNNING, 0.0
        if g.type == GoalHandle.REPEAT:
          path = [self.vertex]
          for w in g.waypoints:
            path += self._bfs(path[-1], w)[1:]
          self.route, self.route_i, self.seg_t = path, 0, 0.0
          self.route_pub.publish(self._route_msg())
        if g.type == GoalHandle.LOCALIZE and g.waypoints:
          self.estimate, self.localized = g.waypoints[len(g.waypoints) // 2], False
        if g.type == GoalHandle.TEACH:
          run = max(v >> 32 for v in self.pos) + 1
          self.teach = {"run": run, "n": 0, "prev": self.vertex, "dist": 0.0}
        self._publish_server()
      return
    if self.goal_state == ServerState.FINISHING:
      if self.phase_t >= 0.3 + g.pause_after / 1000.0:
        self._finish_goal()
      return

    done = False
    if g.type == GoalHandle.LOCALIZE:
      # as in VTR, a localize goal holds once localized, until it is cancelled
      if self.phase_t >= 1.5 and self.vertex in g.waypoints and not self.localized:
        self.localized, self.estimate, self.heading = True, None, self._heading_at(self.vertex)
    elif g.type == GoalHandle.SELECT_CONTROLLER:
      done = self.phase_t >= 0.5
    elif g.type == GoalHandle.PUBLISH_DEPENDENCY:
      self.dep_pub.publish(ActionDependency(robot_id=g.dependency.robot_id, event_hash=g.dependency.event_hash))
      done = True
    elif g.type == GoalHandle.REPEAT:
      done = self._drive(dt)
    elif g.type == GoalHandle.TEACH:
      self._teach_step(dt)
    # WAIT holds until cancelled; any goal ends early on its end event (a wait only on it)
    if self._end_event(g) in self.events:
      done = True
    if done:
      self.goal_state, self.phase_t = ServerState.FINISHING, 0.0
      self._publish_server()

  def _drive(self, dt):
    if len(self.route) < 2:
      return True
    a, b = self.pos[self.route[self.route_i]], self.pos[self.route[self.route_i + 1]]
    seg = max(1e-6, math.dist(a, b))
    self.seg_t += SPEED * dt / seg
    if self.seg_t >= 1.0:
      self.seg_t, self.route_i = 0.0, self.route_i + 1
      self.vertex = self.route[self.route_i]
      if self.route_i >= len(self.route) - 1:
        self.xy = self.pos[self.vertex]
        return True
      a, b = self.pos[self.route[self.route_i]], self.pos[self.route[self.route_i + 1]]
    self.heading = math.atan2(b[1] - a[1], b[0] - a[0])
    self.xy = (a[0] + (b[0] - a[0]) * self.seg_t, a[1] + (b[1] - a[1]) * self.seg_t)
    return False

  def _teach_step(self, dt):
    """Drives straight ahead, curving gently left, adding a vertex every metre."""
    t = self.teach
    step = TEACH_SPEED * dt
    self.heading += 0.08 * dt
    self.xy = (self.xy[0] + math.cos(self.heading) * step, self.xy[1] + math.sin(self.heading) * step)
    t["dist"] += step
    if t["dist"] >= 1.0:
      t["dist"] = 0.0
      v = vid(t["run"], t["n"])
      t["n"] += 1
      self.pos[v] = self.xy
      self._link(t["prev"], v)
      t["prev"], self.vertex = v, v
      self.graph_pub.publish(self._graph_msg())
    if self.merge:
      best = min(self.merge["window"], key=lambda w: math.dist(self.pos[w], self.xy), default=None)
      in_range = best is not None and math.dist(self.pos[best], self.xy) < MATCH_RANGE
      self.merge["match"] = best if in_range else None


def main():
  rclpy.init()
  node = FakeNavigator()
  try:
    rclpy.spin(node)
  except KeyboardInterrupt:
    pass
  node.destroy_node()
  rclpy.shutdown()


if __name__ == "__main__":
  main()
