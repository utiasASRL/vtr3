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
"""Per-robot bridge between one VT&R3 navigator and the web console.

Every robot runs one of these, in the navigator's namespace (for example
`-r __ns:=/prof_plum/vtr`). It serves the console, the satellite tile cache and
the fleet config over HTTP, and a Socket.IO connection that pushes this robot's
state and accepts its commands. It only talks to its own robot over ROS; the
browser connects to each robot it monitors, so there is no host robot.

The bridge starts without the navigator and reattaches when it comes up.

Socket.IO events sent to the browser:
  robot/info       {name, hostname, namespace, online, controllers, setup}
  snapshot         {info, graph, robot, server, route, map_info, events}  (on connect)
  graph/state, graph/update, robot/state, route, map_info, adg/event
  server/state     its goals, plus `session`, which changes when the navigator restarts
Commands accepted (each replies with {ok, error?}):
  command/add_goal, command/cancel_goal, command/begin_goals, command/pause,
  command/localize, command/start_merge, command/confirm_merge, command/confirm_localize,
  command/continue_teach, command/update_waypoint,
  command/move_graph {lat, lng, theta, scale}: the absolute alignment wanted
  command/annotate_route {ids, type}: corridor type 0..6 on those vertices
  setup/graphs, setup/load {path, new}, setup/unload   (choose the pose graph)
  setup/reload, setup/dismiss_error   (after the navigator crashed; see robot/info's setup.error)
"""

import io
import logging
import os
import os.path as osp
import signal
import socket
import sys
import threading
import time

import flask
import flask_socketio
import requests
import yaml
from PIL import Image
from requests.exceptions import RequestException

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState, GetState
from ament_index_python.packages import get_package_share_directory

from vtr_navigation_msgs.msg import (ActionDependency, AnnotateRoute, GraphRoute, GraphState, GraphUpdate, MissionCommand,
                                     MoveGraph, RobotState, ServerState, UpdateWaypoint)
from vtr_navigation_msgs.srv import FollowingRoute as FollowingRouteSrv
from vtr_navigation_msgs.srv import GraphState as GraphStateSrv
from vtr_navigation_msgs.srv import RobotState as RobotStateSrv
from vtr_navigation_msgs.srv import ServerState as ServerStateSrv
from vtr_pose_graph_msgs.srv import MapInfo as MapInfoSrv

from vtr_gui import ros_json as rj

logger = logging.getLogger("robot_bridge")
logger.setLevel(logging.INFO)
_hd = logging.StreamHandler()
_hd.setFormatter(logging.Formatter("%(asctime)s - %(name)s - %(levelname)s - %(message)s"))
logger.addHandler(_hd)

# must match ACTION_DEPENDENCY_HISTORY_DEPTH in ros_mission_server.hpp so late joiners see every event
ACTION_DEPENDENCY_HISTORY_DEPTH = 1000
SERVICE_TIMEOUT = 2.0
LOAD_TIMEOUT = 180.0   # loading a large pose graph can take a while


class BridgeNode(Node):
  """ROS side: caches this robot's latest state and forwards changes to the browser."""

  def __init__(self, emit):
    super().__init__("gui_bridge")
    self._emit = emit
    self._lock = threading.Lock()
    group = ReentrantCallbackGroup()

    self.port = self.declare_parameter("port", 5200).value
    default_fleet = osp.join(os.getenv("VTRSRC", ""), "config", "fleet.yaml")
    self.fleet_config = self.declare_parameter("fleet_config", default_fleet).value
    self.tile_cache = self.declare_parameter("tile_cache", osp.join(os.getenv("VTRTEMP", "/tmp"), "gui_tile_cache")).value
    # pose graphs the console may load are folders under this one that contain a `graph` folder
    self.graph_root = self.declare_parameter("graph_root", os.getenv("VTRTEMP", "")).value

    self.cache = {"graph": None, "robot": None, "server": None, "route": None, "map_info": None}
    self.events = {}          # (robot_id, hash) -> event, from the transient-local ADG topic
    self.controllers = []
    self.online = False
    # A navigator that restarts, or reloads its graph, starts with a new mission server and an
    # empty queue. The session number changes then, so the console doesn't take the goals
    # that vanished with the old one as completed. A new server_state publisher marks it.
    self.nav_session = 0
    self._server_pub_gids = set()
    # navigator lifecycle (navigator_manager): available is False for a navigator started without it
    # error: why the last navigator process died, {message, data_dir, path, time}, or None
    self.setup = {"available": False, "state": "unknown", "status": "", "data_dir": "", "error": None}
    self._setup_busy = threading.Lock()

    self.create_subscription(GraphState, "graph_state", self._on_graph_state, 10, callback_group=group)
    self.create_subscription(GraphUpdate, "graph_update", self._on_graph_update, 10, callback_group=group)
    self.create_subscription(RobotState, "robot_state", self._on_robot_state, 10, callback_group=group)
    self.create_subscription(GraphRoute, "following_route", self._on_route, 10, callback_group=group)
    self.create_subscription(ServerState, "server_state", self._on_server_state, 10, callback_group=group)
    dep_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=ACTION_DEPENDENCY_HISTORY_DEPTH,
                         reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    self.create_subscription(ActionDependency, "action_dependency", self._on_dependency, dep_qos, callback_group=group)

    self._graph_cli = self.create_client(GraphStateSrv, "graph_state_srv", callback_group=group)
    self._robot_cli = self.create_client(RobotStateSrv, "robot_state_srv", callback_group=group)
    self._server_cli = self.create_client(ServerStateSrv, "server_state_srv", callback_group=group)
    self._route_cli = self.create_client(FollowingRouteSrv, "following_route_srv", callback_group=group)
    self._map_cli = self.create_client(MapInfoSrv, "map_info_srv", callback_group=group)
    self._param_cli = self.create_client(GetParameters, "navigator/get_parameters", callback_group=group)
    self._lc_get = self.create_client(GetState, "navigator_manager/get_state", callback_group=group)
    self._lc_change = self.create_client(ChangeState, "navigator_manager/change_state", callback_group=group)
    self._mgr_get = self.create_client(GetParameters, "navigator_manager/get_parameters", callback_group=group)
    self._mgr_set = self.create_client(SetParameters, "navigator_manager/set_parameters", callback_group=group)

    self._mission_pub = self.create_publisher(MissionCommand, "mission_command", 10)
    self._waypoint_pub = self.create_publisher(UpdateWaypoint, "update_waypoint", 10)
    self._move_graph_pub = self.create_publisher(MoveGraph, "move_graph", 10)
    self._annotate_pub = self.create_publisher(AnnotateRoute, "annotate_route", 10)

    self.create_timer(1.0, self._check_online, callback_group=group)

  # ------------------------------------------------------------ identity
  def info(self):
    ns = self.get_namespace().strip("/")
    parts = [p for p in ns.split("/") if p and p != "vtr"]
    name = parts[0] if parts else (os.getenv("ROBOT_NAME") or socket.gethostname())
    return {"name": name, "hostname": socket.gethostname(), "namespace": self.get_namespace(),
            "online": self.online, "controllers": self.controllers, "setup": dict(self.setup)}

  # ------------------------------------------------------------ services
  def _call(self, client, request, timeout=SERVICE_TIMEOUT):
    if not client.service_is_ready():
      return None
    done = threading.Event()
    future = client.call_async(request)
    future.add_done_callback(lambda _: done.set())
    if not done.wait(timeout):
      future.cancel()
      return None
    return future.result()

  def refresh(self):
    """Fetch everything once, e.g. when the navigator (re)appears or a browser connects."""
    res = self._call(self._graph_cli, GraphStateSrv.Request())
    if res is not None:
      self._set("graph", rj.graph_state_from_ros(res.graph_state))
    res = self._call(self._robot_cli, RobotStateSrv.Request())
    if res is not None:
      self._set("robot", rj.robot_state_from_ros(res.robot_state))
    res = self._call(self._server_cli, ServerStateSrv.Request())
    if res is not None:
      self._set("server", self._with_session(rj.server_state_from_ros(res.server_state)))
    res = self._call(self._route_cli, FollowingRouteSrv.Request())
    if res is not None:
      self._set("route", rj.route_from_ros(res.following_route))
    res = self._call(self._map_cli, MapInfoSrv.Request())
    if res is not None:
      self._set("map_info", rj.map_info_from_ros(res.map_info))
    req = GetParameters.Request(names=["path_planning.planner_whitelist"])
    res = self._call(self._param_cli, req)
    if res is not None and res.values:
      self.controllers = list(res.values[0].string_array_value)

  def snapshot(self):
    with self._lock:
      data = dict(self.cache)
      data["events"] = list(self.events.values())
    data["info"] = self.info()
    return data

  def _check_online(self):
    setup_changed = self._poll_setup()
    online = self._server_cli.service_is_ready()
    if online != self.online:
      self.online = online
      logger.info("Navigator is %s", "up" if online else "down")
      if not online:
        with self._lock:
          self.nav_session += 1
          self._server_pub_gids = set()
      if online:
        threading.Thread(target=self._refresh_and_push, daemon=True).start()
        return
      setup_changed = True
    if not online and self.setup["state"] == "unconfigured" and self.cache["graph"] is not None:
      # No graph is loaded: it was unloaded on purpose, or the navigator crashed and came
      # back empty (its manager was gone meanwhile, so this can come a few seconds later).
      # Forget the old one so the console clears the map.
      with self._lock:
        self.cache = {k: None for k in self.cache}
      self._emit("snapshot", self.snapshot())
      return
    if setup_changed:
      self._emit("robot/info", self.info())

  # ------------------------------------------------------------ pose graph selection (lifecycle)
  def _poll_setup(self):
    """Read the navigator manager's state; True if it changed."""
    before = dict(self.setup)
    res = self._call(self._lc_get, GetState.Request())
    if res is None:
      # keep a crash report seen before: the manager is gone while the navigator restarts
      self.setup = {"available": False, "state": "unknown", "status": "", "data_dir": "", "error": before.get("error")}
    else:
      self.setup["available"] = True
      self.setup["state"] = res.current_state.label
      names = ["status", "loaded_data_dir", "last_error", "last_error_data_dir", "last_error_time"]
      params = self._call(self._mgr_get, GetParameters.Request(names=names))
      if params is not None and len(params.values) == len(names):
        v = params.values
        self.setup["status"] = v[0].string_value
        self.setup["data_dir"] = self._rel(v[1].string_value) if v[1].string_value else ""
        # a manager older than the crash report has no last_error: its values are NOT_SET and empty
        self.setup["error"] = {"message": v[2].string_value, "path": v[3].string_value,
                               "data_dir": self._rel(v[3].string_value) if v[3].string_value else "",
                               "time": int(v[4].integer_value)} if v[2].string_value else None
    return self.setup != before

  def _rel(self, path):
    root = osp.realpath(self.graph_root) if self.graph_root else ""
    real = osp.realpath(path)
    return osp.relpath(real, root) if root and (real == root or real.startswith(root + os.sep)) else real

  def list_graphs(self, max_depth=5):
    """Folders under graph_root holding a pose graph (a `graph` folder), newest first."""
    root = osp.realpath(self.graph_root) if self.graph_root else ""
    if not root or not osp.isdir(root):
      raise RuntimeError(f"graph root {self.graph_root or '(unset)'} is not a folder")
    found = []
    for dirpath, dirnames, _ in os.walk(root):
      depth = 0 if dirpath == root else dirpath[len(root) + 1:].count(os.sep) + 1
      if "graph" in dirnames:
        g = osp.join(dirpath, "graph")
        found.append({"path": osp.relpath(dirpath, root), "mtime": osp.getmtime(g)})
      # a pose graph's own folders and hidden folders hold no further graphs
      dirnames[:] = [d for d in dirnames if d != "graph" and not d.startswith(".")] if depth < max_depth else []
    found.sort(key=lambda g: -g["mtime"])
    return {"root": self.graph_root, "graphs": found}

  def _transition(self, tid, timeout=SERVICE_TIMEOUT):
    res = self._call(self._lc_change, ChangeState.Request(transition=Transition(id=tid)), timeout)
    if res is None:
      raise RuntimeError("the navigator manager did not answer")
    return res.success

  def _set_manager_params(self, **values):
    params = []
    for name, v in values.items():
      if isinstance(v, bool):
        params.append(Parameter(name=name, value=ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=v)))
      else:
        params.append(Parameter(name=name, value=ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=str(v))))
    res = self._call(self._mgr_set, SetParameters.Request(parameters=params))
    if res is None or not all(r.successful for r in res.results):
      raise RuntimeError("could not set the navigator manager's parameters")

  def _unload_locked(self):
    state = self._call(self._lc_get, GetState.Request())
    label = state.current_state.label if state else "unknown"
    if label == "active":
      self._transition(Transition.TRANSITION_DEACTIVATE)
      label = "inactive"
    if label == "inactive" and not self._transition(Transition.TRANSITION_CLEANUP, LOAD_TIMEOUT):
      raise RuntimeError("the navigator did not unload its pose graph")

  def load_graph(self, rel_path, new_graph=False):
    """Unload whatever is loaded, then load (or start) the pose graph in graph_root/rel_path."""
    if not self.setup["available"] and self._call(self._lc_get, GetState.Request()) is None:
      raise RuntimeError("this navigator was started without the lifecycle manager; its graph is fixed at launch")
    root = osp.realpath(self.graph_root)
    path = osp.realpath(osp.join(root, rel_path))
    if not (path == root or path.startswith(root + os.sep)):
      raise ValueError("only folders inside the graph root can be loaded")
    self._load_path(path, new_graph)

  def _load_path(self, path, new_graph):
    has_graph = osp.isdir(osp.join(path, "graph"))
    if new_graph and has_graph:
      raise ValueError(f"{self._rel(path)} already holds a pose graph")
    if not new_graph and not has_graph:
      raise ValueError(f"{self._rel(path)} holds no pose graph")
    if not self._setup_busy.acquire(blocking=False):
      raise RuntimeError("a pose graph is already being loaded or unloaded")
    try:
      self._unload_locked()
      self._set_manager_params(data_dir=path, start_new_graph=bool(new_graph))
      if not self._transition(Transition.TRANSITION_CONFIGURE, LOAD_TIMEOUT):
        self._poll_setup()
        raise RuntimeError(self.setup["status"] or "the navigator could not load the pose graph")
      if not self._transition(Transition.TRANSITION_ACTIVATE):
        raise RuntimeError("the pose graph loaded but the navigator could not be activated")
    finally:
      self._setup_busy.release()
      self._poll_setup()
      self._emit("robot/info", self.info())
    logger.info("Loaded pose graph %s", path)
    # the navigator can come back before the 1 Hz online check notices it went away, so
    # re-read its state rather than keep what the previous navigator last published
    self._refresh_and_push()

  def reload_after_crash(self):
    """Load the pose graph the navigator had when it crashed, as last saved: at the end of
    its last finished run. One that never finished a run has nothing saved, so it starts anew."""
    err = self.setup.get("error")
    if not err:
      raise RuntimeError("the navigator has not crashed")
    if not err["path"]:
      raise RuntimeError("no pose graph was loaded when the navigator crashed; choose one")
    if not self.setup["available"]:
      raise RuntimeError("the navigator has not restarted yet")
    # the folder the robot itself had loaded, even outside graph_root (given at launch)
    self._load_path(osp.realpath(err["path"]), not osp.isdir(osp.join(err["path"], "graph")))

  def dismiss_error(self):
    self._set_manager_params(last_error="")
    self._poll_setup()
    self._emit("robot/info", self.info())

  def unload_graph(self):
    if not self._setup_busy.acquire(blocking=False):
      raise RuntimeError("a pose graph is already being loaded or unloaded")
    try:
      self._unload_locked()
    finally:
      self._setup_busy.release()
      self._poll_setup()
      self._emit("robot/info", self.info())

  def _refresh_and_push(self):
    self.refresh()
    self._emit("snapshot", self.snapshot())

  # ------------------------------------------------------------ subscriptions
  def _set(self, key, value):
    with self._lock:
      self.cache[key] = value

  def _on_graph_state(self, msg):
    data = rj.graph_state_from_ros(msg)
    self._set("graph", data)
    self._emit("graph/state", data)

  def _on_graph_update(self, msg):
    data = rj.graph_update_from_ros(msg)
    with self._lock:
      graph = self.cache["graph"]
      if graph is not None:
        # keep the cached graph current so a browser that connects later gets the whole thing
        by_id = {v["id"]: v for v in graph["vertices"]}
        for v in (data["vertex_from"], data["vertex_to"]):
          if v["id"] in by_id:
            by_id[v["id"]].update(v)
          else:
            graph["vertices"].append(v)
        rj.extend_active_route(graph, data)
    self._emit("graph/update", data)

  def _on_robot_state(self, msg):
    data = rj.robot_state_from_ros(msg)
    self._set("robot", data)
    self._emit("robot/state", data)

  def _on_route(self, msg):
    data = rj.route_from_ros(msg)
    self._set("route", data)
    self._emit("route", data)

  def _with_session(self, data):
    """Tag a server state with the navigator session it came from."""
    topic = (self.get_namespace().rstrip("/") + "/server_state")
    gids = {bytes(i.endpoint_gid) for i in self.get_publishers_info_by_topic(topic)}
    with self._lock:
      if gids - self._server_pub_gids:   # a publisher not seen before: a new mission server
        if self._server_pub_gids:
          self.nav_session += 1
        self._server_pub_gids = gids
      elif gids:
        self._server_pub_gids = gids     # forget publishers that have gone
      data["session"] = self.nav_session
    return data

  def _on_server_state(self, msg):
    data = self._with_session(rj.server_state_from_ros(msg))
    self._set("server", data)
    self._emit("server/state", data)

  def _on_dependency(self, msg):
    data = rj.dependency_from_ros(msg)
    with self._lock:
      self.events[(data["robot_id"], data["hash"])] = data
    self._emit("adg/event", data)

  # ------------------------------------------------------------ commands
  def mission_command(self, cmd):
    if not self.online:
      raise RuntimeError("the navigator is not running")
    self._mission_pub.publish(cmd)

  def update_waypoint(self, msg):
    if not self.online:
      raise RuntimeError("the navigator is not running")
    self._waypoint_pub.publish(msg)

  def annotate_route(self, msg):
    """Set the corridor width on some vertices; the navigator republishes the graph after."""
    if not self.online:
      raise RuntimeError("the navigator is not running")
    self._annotate_pub.publish(msg)

  def move_graph(self, target):
    """Align the graph at an absolute {lat, lng, theta, scale}; see ros_json.move_graph_to_ros."""
    if not self.online:
      raise RuntimeError("the navigator is not running")
    res = self._call(self._map_cli, MapInfoSrv.Request())   # fresh, not the cache: it may be stale
    if res is None:
      raise RuntimeError("the navigator did not report its map alignment")
    current = rj.map_info_from_ros(res.map_info)
    self._move_graph_pub.publish(rj.move_graph_to_ros(target, current))
    info = {**current, "lat": float(target["lat"]), "lng": float(target["lng"]),
            "theta": float(target["theta"]), "scale": float(target["scale"])}
    self._set("map_info", info)
    self._emit("map_info", info)


# ---------------------------------------------------------------- web side
def make_app(node_ref):
  build_folder = osp.join(get_package_share_directory("vtr_gui"), "vtr_gui/vtr-gui/build")
  app = flask.Flask(__name__, static_folder=build_folder, static_url_path="")
  logging.getLogger("werkzeug").setLevel(logging.ERROR)
  # threading mode: state is pushed from the rclpy executor's threads
  sio = flask_socketio.SocketIO(app, async_mode="threading", cors_allowed_origins="*",
                                ping_interval=2, ping_timeout=5, logger=False, engineio_logger=False)

  @app.after_request
  def headers(response):
    # the console on one robot reads the other robots' bridges directly
    response.headers["Access-Control-Allow-Origin"] = "*"
    if not flask.request.path.startswith("/tile/"):
      response.headers["Cache-Control"] = "no-cache, no-store, must-revalidate"
    return response

  @app.route("/")
  def index():
    return app.send_static_file("index.html")

  @app.route("/fleet")
  def fleet():
    path = node_ref().fleet_config
    try:
      with open(path) as f:
        data = yaml.safe_load(f) or {}
    except FileNotFoundError:
      data = {}
    except yaml.YAMLError as e:
      logger.error("Could not parse fleet config %s: %s", path, e)
      data = {}
    return flask.jsonify({"robots": data.get("robots") or {}, "controllers": data.get("controllers") or []})

  @app.route("/info")
  def info():
    return flask.jsonify(node_ref().info())

  # Without internet, tiles missing from the cache come back blank instead of as errors.
  # After a failed fetch the bridge stops asking for OFFLINE_RETRY_S, so a robot in the
  # field doesn't wait on a timeout for every tile, then tries again.
  OFFLINE_RETRY_S = 30.0
  BLANK_TILE_RGB = (226, 230, 234)   # colour of the blank tiles
  offline = {"until": 0.0}
  blank = io.BytesIO()
  Image.new("RGB", (256, 256), BLANK_TILE_RGB).save(blank, "JPEG", quality=50)
  blank = blank.getvalue()

  def blank_tile():
    res = flask.send_file(io.BytesIO(blank), mimetype="image/jpeg")
    res.headers["Cache-Control"] = "no-store"   # so the real tile loads once the internet is back
    return res

  @app.route("/tile/<s>/<x>/<y>/<z>")
  def tile(s, x, y, z):
    """Satellite background tiles, proxied and cached on disk (same source as the previous GUI)."""
    fdir = osp.join(node_ref().tile_cache, z, y)
    fname = x + ".jpg"
    if osp.isfile(osp.join(fdir, fname)):
      return flask.send_from_directory(fdir, fname, max_age=60 * 60 * 24 * 30)
    if time.monotonic() < offline["until"]:
      return blank_tile()
    url = f"http://mt1.google.com/vt/lyrs=y&x={x}&y={y}&z={z}"
    try:
      res = requests.get(url, headers={"Accept": "image/webp,image/*,*/*;q=0.8",
                                       "User-Agent": flask.request.user_agent.string}, timeout=(2, 5))
    except RequestException as e:
      if time.monotonic() >= offline["until"]:
        logger.warning("No satellite tiles (%s); serving blank tiles, retrying every %.0f s", e, OFFLINE_RETRY_S)
      offline["until"] = time.monotonic() + OFFLINE_RETRY_S
      return blank_tile()
    if not res.ok:
      return blank_tile()
    try:
      os.makedirs(fdir, exist_ok=True)
      Image.open(io.BytesIO(res.content)).save(osp.join(fdir, fname))
    except Exception as e:  # caching is best effort
      logger.warning("Could not cache tile %s,%s,%s: %s", x, y, z, e)
    return flask.send_file(io.BytesIO(res.content), mimetype="image/jpeg", max_age=60 * 60 * 24 * 30)

  @sio.on("connect")
  def on_connect():
    node = node_ref()
    flask_socketio.emit("snapshot", node.snapshot())
    # fetch fresh state too, in case topics have been quiet since the bridge started
    sid = flask.request.sid
    def fresh():
      node.refresh()
      sio.emit("snapshot", node.snapshot(), to=sid)
    sio.start_background_task(fresh)

  def command(name, build, send="mission"):
    def handler(data=None):
      try:
        msg = build(data or {})
        node = node_ref()
        {"mission": node.mission_command, "waypoint": node.update_waypoint, "move_graph": node.move_graph,
         "annotate": node.annotate_route}[send](msg)
        logger.info("%s %s", name, data or "")
        return {"ok": True}
      except Exception as e:
        logger.warning("%s rejected: %s", name, e)
        return {"ok": False, "error": str(e)}
    sio.on_event(name, handler)

  command("command/add_goal", rj.add_goal_to_ros)
  command("command/cancel_goal", rj.cancel_goal_to_ros)
  command("command/begin_goals", lambda d: rj.simple_command(MissionCommand.BEGIN_GOALS))
  command("command/pause", lambda d: rj.simple_command(MissionCommand.PAUSE, pause=bool(d.get("pause", True))))
  command("command/localize", lambda d: rj.simple_command(MissionCommand.LOCALIZE, vertex=int(d["vertex"])))
  command("command/start_merge", lambda d: rj.simple_command(MissionCommand.START_MERGE,
                                                             window=[int(v) for v in d["window"]]))
  command("command/confirm_merge", lambda d: rj.simple_command(MissionCommand.CONFIRM_MERGE))
  # accepting a localize goal's result is the same closure signal as confirming a merge:
  # it connects the robot's run to the graph and ends the goal (cancelling rejects it)
  command("command/confirm_localize", lambda d: rj.simple_command(MissionCommand.CONFIRM_MERGE))
  command("command/continue_teach", lambda d: rj.simple_command(MissionCommand.CONTINUE_TEACH))
  command("command/update_waypoint", rj.update_waypoint_to_ros, send="waypoint")
  command("command/move_graph", lambda d: d, send="move_graph")
  command("command/annotate_route", rj.annotate_route_to_ros, send="annotate")

  def setup_handler(name, fn):
    def handler(data=None):
      try:
        result = fn(node_ref(), data or {})
        return {"ok": True, **(result or {})}
      except Exception as e:
        logger.warning("%s failed: %s", name, e)
        return {"ok": False, "error": str(e)}
    sio.on_event(name, handler)

  # choosing the pose graph; load and unload reply once the navigator has finished
  setup_handler("setup/graphs", lambda n, d: n.list_graphs())
  setup_handler("setup/load", lambda n, d: n.load_graph(str(d["path"]), bool(d.get("new", False))))
  setup_handler("setup/unload", lambda n, d: n.unload_graph())
  setup_handler("setup/reload", lambda n, d: n.reload_after_crash())
  setup_handler("setup/dismiss_error", lambda n, d: n.dismiss_error())

  return app, sio


def main():
  # rclpy's own SIGINT/SIGTERM handlers would only stop ROS and leave the web server
  # running; let Python's defaults end the whole process instead
  rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
  signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
  holder = {}
  app, sio = make_app(lambda: holder["node"])
  node = BridgeNode(lambda event, data: sio.emit(event, data))
  holder["node"] = node

  executor = MultiThreadedExecutor(num_threads=4)
  executor.add_node(node)
  threading.Thread(target=executor.spin, daemon=True).start()

  logger.info("Robot bridge for %s on port %d", node.info()["name"], node.port)
  try:
    sio.run(app, host="0.0.0.0", port=node.port, use_reloader=False, allow_unsafe_werkzeug=True)
  except KeyboardInterrupt:
    pass
  finally:
    executor.shutdown()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
  main()
