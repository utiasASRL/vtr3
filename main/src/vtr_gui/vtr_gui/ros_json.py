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
"""Conversions between VT&R3 ROS messages and the JSON the web GUI uses.

Vertex ids are sent as plain numbers (run << 32 | minor); they stay exact in
JavaScript while run ids are below 2**21.
"""

from vtr_navigation_msgs.msg import AnnotateRoute, GoalHandle, MissionCommand, MoveGraph, ServerState, UpdateWaypoint

GOAL_TYPES = {
    GoalHandle.IDLE: "idle",
    GoalHandle.TEACH: "teach",
    GoalHandle.REPEAT: "repeat",
    GoalHandle.LOCALIZE: "localize",
    GoalHandle.SELECT_CONTROLLER: "select",
    GoalHandle.WAIT: "pause",  # a wait with no event: until cancelled
    GoalHandle.PUBLISH_DEPENDENCY: "publish",
}
GOAL_TYPE_IDS = {v: k for k, v in GOAL_TYPES.items()}
# "wait" (for an event) is a WAIT with a dependency
GOAL_TYPE_IDS["wait"] = GoalHandle.WAIT

SERVER_STATES = {
    ServerState.EMPTY: "EMPTY",
    ServerState.PROCESSING: "PROCESSING",
    ServerState.PENDING_PAUSE: "PENDING_PAUSE",
    ServerState.PAUSED: "PAUSED",
    ServerState.CRASHED: "CRASHED",
}
GOAL_STATES = {
    ServerState.EMPTY: "EMPTY",
    ServerState.STARTING: "STARTING",
    ServerState.RUNNING: "RUNNING",
    ServerState.FINISHING: "FINISHING",
}


def vertex_from_ros(v):
    return {"id": int(v.id), "neighbors": [int(n) for n in v.neighbors], "lng": v.lng, "lat": v.lat,
            "theta": v.theta, "type": int(v.type), "name": v.name}


def route_from_ros(r):
    return {"ids": [int(i) for i in r.ids], "type": int(r.type)}


def graph_state_from_ros(g):
    return {
        "name": g.name,
        "root_vid": int(g.root_vid),
        "vertices": [vertex_from_ros(v) for v in g.vertices],
        "fixed_routes": [route_from_ros(r) for r in g.fixed_routes],
        "active_routes": [route_from_ros(r) for r in g.active_routes],
    }


def graph_update_from_ros(u):
    return {"vertex_from": vertex_from_ros(u.vertex_from), "vertex_to": vertex_from_ros(u.vertex_to)}


def extend_active_route(graph, update):
    """Append a graph update's new temporal edge to the graph's active routes, as the navigator
    does (GraphMapServer::updateIncrementally); it only publishes them with the next full state."""
    frm, to = update["vertex_from"], update["vertex_to"]
    routes = graph.setdefault("active_routes", [])
    if not routes:
        routes.append({"ids": [frm["id"]], "type": frm["type"]})
    last = routes[-1]
    if last["ids"][-1] != to["id"]:
        last["ids"].append(to["id"])
    if last["type"] != to["type"]:
        routes.append({"ids": [to["id"]], "type": to["type"]})


def robot_state_from_ros(s):
    return {
        "valid": s.valid, "lng": s.lng, "lat": s.lat, "theta": s.theta, "localized": s.localized,
        "index": int(s.index),
        "target_valid": s.target_valid, "target_lng": s.target_lng, "target_lat": s.target_lat,
        "target_theta": s.target_theta, "target_localized": s.target_localized,
    }


def map_info_from_ros(m):
    return {"set": m.set, "root_vid": int(m.root_vid), "lat": m.lat, "lng": m.lng, "theta": m.theta, "scale": m.scale}


JS_SAFE_INT = 2**53 - 1


def dependency_from_ros(d):
    """An event as JSON. A hash beyond JavaScript's exact integers goes as a string, or the
    browser would round neighbouring hashes to one value; add_goal_to_ros takes either."""
    h = int(d.event_hash)
    return {"robot_id": int(d.robot_id), "hash": h if h <= JS_SAFE_INT else str(h)}


def goal_handle_from_ros(gh):
    """A goal as the GUI sees it. The message has one dependency field: a publish goal's
    event, or, flagged by has_dependency, the event that ends any other goal early (a
    WAIT ending on one is a "wait"). In JSON a wait's event is its "dependency" and any
    other goal's is its "end_event", as before."""
    publish = gh.type == GoalHandle.PUBLISH_DEPENDENCY
    ends = not publish and gh.has_dependency
    wait = ends and gh.type == GoalHandle.WAIT
    return {
        "id": [int(x) for x in gh.id],
        "type": "wait" if wait else GOAL_TYPES.get(gh.type, "unknown"),
        "pause_before": gh.pause_before / 1000.0,
        "pause_after": gh.pause_after / 1000.0,
        "waypoints": [int(x) for x in gh.waypoints],
        "controller": gh.controller_name,
        "dependency": dependency_from_ros(gh.dependency),
        # the event that ends this goal early, as a success, or None
        "end_event": dependency_from_ros(gh.dependency) if ends else None,
    }


def server_state_from_ros(s):
    return {
        "server_state": SERVER_STATES.get(s.server_state, "UNKNOWN"),
        "current_goal_id": [int(x) for x in s.current_goal_id],
        "current_goal_state": GOAL_STATES.get(s.current_goal_state, "UNKNOWN"),
        "goals": [goal_handle_from_ros(g) for g in s.goals],
    }


# ---------------------------------------------------------------- browser -> ROS
def add_goal_to_ros(data):
    """{type, waypoints?, pause_before?, pause_after? (s), controller?, dependency?: {robot_id, hash},
    end_event?: {robot_id, hash}: end the goal early, as a success, once that event is received}"""
    if data.get("type") not in GOAL_TYPE_IDS:
        raise ValueError(f"unknown goal type {data.get('type')!r}")
    cmd = MissionCommand()
    cmd.type = MissionCommand.ADD_GOAL
    gh = cmd.goal_handle
    gh.type = GOAL_TYPE_IDS[data["type"]]
    gh.pause_before = int(float(data.get("pause_before", 0)) * 1000)
    gh.pause_after = int(float(data.get("pause_after", 0)) * 1000)
    gh.waypoints = [int(v) for v in data.get("waypoints", [])]
    gh.controller_name = str(data.get("controller", ""))
    # one dependency field: a publish goal's event, a wait's event, or any other goal's end event
    if data["type"] in ("publish", "wait"):
        dep = data.get("dependency")
        if not dep:
            raise ValueError(f"a {data['type']} goal needs a dependency")
    else:
        dep = data.get("end_event")
    if dep:
        gh.has_dependency = data["type"] != "publish"
        gh.dependency.robot_id = int(dep["robot_id"])
        gh.dependency.event_hash = int(dep["hash"])
    return cmd


def cancel_goal_to_ros(data):
    """{id: [16 bytes]}; an all-zero id cancels every goal."""
    cmd = MissionCommand()
    cmd.type = MissionCommand.CANCEL_GOAL
    ident = [int(x) for x in data.get("id", [0] * 16)]
    if len(ident) != 16:
        raise ValueError("goal id must have 16 bytes")
    cmd.goal_handle.id = ident
    return cmd


def simple_command(kind, **fields):
    cmd = MissionCommand()
    cmd.type = kind
    for k, v in fields.items():
        setattr(cmd, k, v)
    return cmd


def update_waypoint_to_ros(data):
    """{vertex_id, name} adds or renames; {vertex_id, remove: true} removes."""
    msg = UpdateWaypoint()
    msg.vertex_id = int(data["vertex_id"])
    if data.get("remove"):
        msg.type = UpdateWaypoint.REMOVE
        msg.name = ""
    else:
        msg.type = UpdateWaypoint.ADD
        msg.name = str(data.get("name", ""))
    return msg


# corridor types the navigator knows: 0..5 are 0.2, 0.5, 1.0, 1.5, 2.0 and 2.5 m either side
# of the path, anything else 10 m (vtr_pose_graph Path::terrian_type_corridor_width)
CORRIDOR_TYPES = range(0, 7)


def annotate_route_to_ros(data):
    """{ids: [vertex ids], type: corridor type} sets the corridor width on those vertices."""
    t = int(data["type"])
    if t not in CORRIDOR_TYPES:
        raise ValueError(f"corridor type {t} is not one of 0..6")
    ids = [int(i) for i in data.get("ids", [])]
    if not ids:
        raise ValueError("no vertices to set the corridor on")
    msg = AnnotateRoute()
    msg.type = t
    msg.ids = ids
    return msg


def move_graph_to_ros(target, current):
    """Console sends the alignment it wants, {lat, lng, theta, scale}: where the root vertex
    goes (degrees), the rotation about it (radians, counter-clockwise) and the scale. The
    navigator's MoveGraph applies a change on top of its current alignment, so this sends the
    difference from `current` (the navigator's map_info). Every robot then ends up aligned the
    same way, even if their copies had drifted apart."""
    try:
        lat, lng = float(target["lat"]), float(target["lng"])
        theta, scale = float(target["theta"]), float(target["scale"])
    except (KeyError, TypeError, ValueError):
        raise ValueError("move_graph needs lat, lng, theta and scale")
    if not scale > 0:
        raise ValueError("scale must be positive")
    if not (-90 <= lat <= 90 and -180 <= lng <= 180):
        raise ValueError("lat/lng out of range")
    if not current or not current.get("set"):
        raise ValueError("the graph has no map alignment yet")
    msg = MoveGraph()
    msg.lat = lat - current["lat"]
    msg.lng = lng - current["lng"]
    msg.theta = theta - current["theta"]
    msg.scale = scale / current["scale"]
    return msg
