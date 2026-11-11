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

from vtr_navigation_msgs.msg import GoalHandle, MissionCommand, MoveGraph, ServerState, UpdateWaypoint

GOAL_TYPES = {
    GoalHandle.IDLE: "idle",
    GoalHandle.TEACH: "teach",
    GoalHandle.REPEAT: "repeat",
    GoalHandle.LOCALIZE: "localize",
    GoalHandle.SELECT_CONTROLLER: "select",
    GoalHandle.PAUSE: "pause",
    GoalHandle.WAIT_FOR_DEPENDENCY: "wait",
    GoalHandle.PUBLISH_DEPENDENCY: "publish",
}
GOAL_TYPE_IDS = {v: k for k, v in GOAL_TYPES.items()}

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


def robot_state_from_ros(s):
    return {
        "valid": s.valid, "lng": s.lng, "lat": s.lat, "theta": s.theta, "localized": s.localized,
        "index": int(s.index),
        "target_valid": s.target_valid, "target_lng": s.target_lng, "target_lat": s.target_lat,
        "target_theta": s.target_theta, "target_localized": s.target_localized,
    }


def map_info_from_ros(m):
    return {"set": m.set, "root_vid": int(m.root_vid), "lat": m.lat, "lng": m.lng, "theta": m.theta, "scale": m.scale}


def dependency_from_ros(d):
    return {"robot_id": int(d.robot_id), "hash": int(d.event_hash)}


def goal_handle_from_ros(gh):
    return {
        "id": [int(x) for x in gh.id],
        "type": GOAL_TYPES.get(gh.type, "unknown"),
        "pause_before": gh.pause_before / 1000.0,
        "pause_after": gh.pause_after / 1000.0,
        "waypoints": [int(x) for x in gh.waypoints],
        "controller": gh.controller_name,
        "dependency": dependency_from_ros(gh.dependency),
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
    """{type, waypoints?, pause_before?, pause_after? (s), controller?, dependency?: {robot_id, hash}}"""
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
    dep = data.get("dependency") or {}
    gh.dependency.robot_id = int(dep.get("robot_id", 0))
    gh.dependency.event_hash = int(dep.get("hash", 0))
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


def move_graph_to_ros(data):
    """{lat, lng, theta, scale}: a change to the graph's alignment on the map, applied by the
    navigator on top of the current one. lat/lng move the root vertex (degrees), theta rotates
    about it (radians, counter-clockwise) and scale multiplies."""
    msg = MoveGraph()
    msg.lat = float(data.get("lat", 0.0))
    msg.lng = float(data.get("lng", 0.0))
    msg.theta = float(data.get("theta", 0.0))
    msg.scale = float(data.get("scale", 1.0))
    if not msg.scale > 0:
        raise ValueError("scale must be positive")
    return msg
