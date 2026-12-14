#!/usr/bin/env python3
"""Plan a multi-robot mission with the ADG planner (adg_generator.py) and queue it on the robots.

Each robot gets, on its own navigator: localize at its start, select controller, then repeats
along its route, stopping where the plan has it
  - wait until another robot has got far enough along its route, or
  - emit an event saying it has got this far, for a robot waiting on that.
The goals are only queued: start them with Begin in the console (or Begin all).

  ros2 run vtr_multi_robot start_adg_plan.py --preset diagonal --dry-run
  ros2 run vtr_multi_robot start_adg_plan.py --agent mr_green:0-0:0-61 --agent col_mustard:0-61:2-19
  ros2 run vtr_multi_robot start_adg_plan.py --agents agents.json --radius 1.0 --save plan.json

Starts and goals are vertices (0-61, or the graphml's n<id>). Agent files use the planner's
format, [{"id": "<namespace>", "start": ..., "goal": ..., "adg_id": <optional>}, ...].

The planner may have a robot back up or pull into a side branch to let others by; a repeat then
has the turning point as a waypoint, so the robot drives back along the path. VTR can't emit an
event on the move, so every emit is a stop, and nothing matches speeds yet.

Before sending, the queued stops are checked: for waits that can never be released, and by
running the plan many times with the robots at random relative speeds, obeying only the queued
waits, to confirm they never come closer than 2 * radius. A failure refuses to send unless --force.
"""
import argparse
import json
import math
import os
import random
import sys
import time

import networkx as nx

try:
    from vtr_multi_robot import adg_generator as adg
except ImportError:   # run from the source folder
    import adg_generator as adg

DEFAULT_GRAPH = os.path.join(os.getenv("VTRROOT", os.path.expanduser("~/ASRL/vtr3")), "vtr3_python", "double_y.graphml")

# namespace -> ADG robot id, as in config/fleet.yaml, so the console names the events
ADG_IDS = {"mr_green": 1, "prof_plum": 2, "col_mustard": 3, "mrs_peacock": 4}

# the double_y corners: BL, TL, BR, TR
PRESETS = {
    "diagonal": [("mr_green", "0-0", "4-21"), ("prof_plum", "2-19", "0-61"),
                 ("col_mustard", "0-61", "2-19"), ("mrs_peacock", "4-21", "0-0")],
    "horizontal": [("mr_green", "0-0", "0-61"), ("prof_plum", "2-19", "4-21"),
                   ("col_mustard", "0-61", "0-0"), ("mrs_peacock", "4-21", "2-19")],
}


# ---------------------------------------------------------------- vertices
def node_of(text) -> str:
    """'0-61', 'n61', or a vertex id number -> the graphml node name n<id>."""
    s = str(text).strip()
    if "-" in s:
        run, minor = s.split("-")
        return f"n{(int(run) << 32) | int(minor)}"
    return s if s.startswith("n") else f"n{int(s)}"


def vid(node: str) -> int:
    return int(node.lstrip("n"))


def vtext(node: str) -> str:
    v = vid(node)
    return f"{v >> 32}-{v & 0xFFFFFFFF}"


# ---------------------------------------------------------------- plan -> stops
def pin_waypoints(G, seg):
    """Waypoints that make VTR, which drives the shortest route between waypoints, follow seg."""
    if len(seg) < 2:
        return []
    if len(seg) == 2 or nx.shortest_path(G, seg[0], seg[-1], weight="weight") == seg:
        return [seg[-1]]
    mid = len(seg) // 2
    return pin_waypoints(G, seg[:mid + 1]) + pin_waypoints(G, seg[mid:])


def stops_for(result):
    """Per robot: its stops along its route as (index, kind, event, other robot), where an event is
    (robot, index): that robot has reached route[index]. At one vertex, emits come before waits."""
    stops = {r: [] for r in result["agents"]}
    for d in result["dependencies"]:
        ev = (d["for"], d["reached"])
        stops[d["robot"]].append((d["waits_at"], "wait", ev, d["for"]))
        if (d["reached"], "emit", ev, None) not in stops[d["for"]]:
            stops[d["for"]].append((d["reached"], "emit", ev, None))
    for st in stops.values():
        st.sort(key=lambda s: (s[0], s[1] != "emit"))
    return stops


# ---------------------------------------------------------------- checks
def find_deadlock(stops):
    """A cycle of waits, as a list of (robot, stop number), or None."""
    g = nx.DiGraph()
    emit_at = {}
    for r, st in stops.items():
        for k, s in enumerate(st):
            g.add_node((r, k))
            if k:
                g.add_edge((r, k - 1), (r, k))
            if s[1] == "emit":
                emit_at[s[2]] = (r, k)
    for r, st in stops.items():
        for k, s in enumerate(st):
            if s[1] == "wait":
                g.add_edge(emit_at[s[2]], (r, k))
    try:
        return [u for u, _ in nx.find_cycle(g)]
    except nx.NetworkXNoCycle:
        return None


def simulate(G, routes, stops, runs=300, seed=0):
    """Run the queued stops with robots moving one vertex at a time in random order (random
    relative speeds), obeying only the waits. Returns ((closest approach, robots, vertices), None)
    or (None, deadlock message)."""
    rng = random.Random(seed)
    names = list(routes)
    worst = (math.inf, None, None)
    for _ in range(runs):
        at = {r: 0 for r in names}
        nxt = {r: 0 for r in names}     # next stop not yet passed
        done = set()                    # events emitted
        while True:
            progress = True
            while progress:   # pass every stop that can be passed where the robots are
                progress = False
                for r in names:
                    st = stops[r]
                    while nxt[r] < len(st) and st[nxt[r]][0] == at[r]:
                        _, kind, ev, _ = st[nxt[r]]
                        if kind == "emit":
                            done.add(ev)
                        elif ev not in done:
                            break
                        nxt[r] += 1
                        progress = True
            movable = [r for r in names if at[r] < len(routes[r]) - 1
                       and not (nxt[r] < len(stops[r]) and stops[r][nxt[r]][0] == at[r])]
            if not movable:
                if any(at[r] < len(routes[r]) - 1 for r in names):
                    return None, "deadlock in simulation: " + ", ".join(
                        f"{r} at {vtext(routes[r][at[r]])}" for r in names)
                break
            r = rng.choice(movable)
            at[r] += 1
            for o in names:
                if o != r:
                    d = adg.euclid(G, routes[r][at[r]], routes[o][at[o]])
                    if d < worst[0]:
                        worst = (d, (r, o), (routes[r][at[r]], routes[o][at[o]]))
    return worst, None


# ---------------------------------------------------------------- mission commands
def goals_for(G, rid, routes, stops, adg_ids, hash_of, controller):
    """One robot's commands as (kind, value, description); to_msg() makes them MissionCommands."""
    route = routes[rid]
    out = [("localize", vid(route[0]), f"localize at {vtext(route[0])}")]
    if controller:
        out.append(("controller", controller, f"select controller {controller}"))
    at = 0
    for idx, kind, ev, other in stops + [(len(route) - 1, "end", None, None)]:
        if idx > at:
            wps = pin_waypoints(G, route[at:idx + 1])
            out.append(("repeat", [vid(n) for n in wps], "repeat to " + " -> ".join(vtext(n) for n in wps)))
            at = idx
        if kind == "emit":
            out.append(("emit", (adg_ids[rid], hash_of[ev]),
                        f"emit ({adg_ids[rid]}, {hash_of[ev]}): reached {vtext(route[idx])}"))
        elif kind == "wait":
            out.append(("wait", (adg_ids[other], hash_of[ev]),
                        f"wait for ({adg_ids[other]}, {hash_of[ev]}): {other} to reach {vtext(routes[ev[0]][ev[1]])}"))
    return out


def to_msg(kind, value):
    from vtr_navigation_msgs.msg import ActionDependency, GoalHandle, MissionCommand
    if kind == "localize":
        return MissionCommand(type=MissionCommand.LOCALIZE, vertex=value)
    if kind == "controller":
        gh = GoalHandle(type=GoalHandle.SELECT_CONTROLLER, controller_name=value)
    elif kind == "repeat":
        gh = GoalHandle(type=GoalHandle.REPEAT, waypoints=value)
    else:
                gh = GoalHandle(type=GoalHandle.PUBLISH_DEPENDENCY if kind == "emit" else GoalHandle.WAIT,
                        has_dependency=kind != "emit",
                        dependency=ActionDependency(robot_id=value[0], event_hash=value[1]))
    return MissionCommand(type=MissionCommand.ADD_GOAL, goal_handle=gh)


def send(plans, interval):
    """Publish each robot's commands on its navigator's mission_command topic. No Begin."""
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from vtr_navigation_msgs.msg import MissionCommand

    msgs = {ns: [to_msg(k, v) for k, v, _ in cmds] for ns, cmds in plans.items()}
    rclpy.init()
    node = rclpy.create_node("adg_plan_sender")
    qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
    pubs = {ns: node.create_publisher(MissionCommand, f"/{ns}/vtr/mission_command", qos) for ns in plans}
    try:
        deadline = time.time() + 10.0   # let the navigators discover the publishers
        while time.time() < deadline and any(p.get_subscription_count() == 0 for p in pubs.values()):
            time.sleep(0.2)
        for ns, p in pubs.items():
            if p.get_subscription_count() == 0:
                node.get_logger().warning(f"no navigator is listening on /{ns}/vtr/mission_command")
        time.sleep(1.0)
        for step in range(max(len(c) for c in msgs.values())):
            for ns, cmds in msgs.items():
                if step < len(cmds):
                    pubs[ns].publish(cmds[step])
            time.sleep(interval)
        node.get_logger().info("Plan queued. Begin it from the console.")
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


# ---------------------------------------------------------------- main
def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if "--ros-args" in argv:
        argv = argv[:argv.index("--ros-args")]
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    who = p.add_mutually_exclusive_group(required=True)
    who.add_argument("--agents", help="agents JSON file, in the planner's format")
    who.add_argument("--agent", action="append", metavar="NS:START:GOAL", help="a robot, its start and goal (repeat for each)")
    who.add_argument("--preset", choices=sorted(PRESETS), help="a double_y corner swap of the four hunters")
    p.add_argument("--graph", default=DEFAULT_GRAPH, help=f"graphml with VTR vertex ids (default {DEFAULT_GRAPH})")
    p.add_argument("--radius", type=float, default=1.0, help="robot radius; centres stay 2 * radius apart (default 1.0)")
    p.add_argument("--step", type=float, default=None, help="spacing of the positions the planner searches (default radius)")
    p.add_argument("--max-states", type=int, default=3_000_000, help="planner gives up after this many joint positions")
    p.add_argument("--controller", default="bicycle_mpc", help="controller to select first; '' for none (default bicycle_mpc)")
    p.add_argument("--save", metavar="FILE", help="also write the planner's output to FILE")
    p.add_argument("--dry-run", action="store_true", help="print the goals without sending them")
    p.add_argument("--force", action="store_true", help="send even if the checks fail")
    p.add_argument("--interval", type=float, default=0.2, help="seconds between commands (default 0.2)")
    p.add_argument("--run-id", type=int, default=None,
                   help="makes this run's event hashes unique (default: from the clock). Navigators remember every "
                        "event they've seen, so reusing an earlier run's hashes would let waits pass at once")
    a = p.parse_args(argv)

    if a.agents:
        with open(a.agents) as f:
            specs = [dict(s, id=s.get("id") or s.get("namespace") or s["name"]) for s in json.load(f)]
    elif a.agent:
        try:
            specs = [dict(zip(("id", "start", "goal"), s.split(":"), strict=True)) for s in a.agent]
        except ValueError:
            p.error("--agent takes NAMESPACE:START:GOAL, e.g. mr_green:0-0:4-21")
    else:
        specs = [{"id": ns, "start": s, "goal": g} for ns, s, g in PRESETS[a.preset]]
    adg_ids = {}
    for s in specs:
        s["start"], s["goal"] = node_of(s["start"]), node_of(s["goal"])
        if s.get("adg_id") is not None:
            adg_ids[s["id"]] = int(s["adg_id"])
        elif s["id"] in ADG_IDS:
            adg_ids[s["id"]] = ADG_IDS[s["id"]]
        else:
            sys.exit(f"{s['id']} has no ADG id: give it an adg_id in the agents file (as in config/fleet.yaml)")
    if len(set(adg_ids.values())) < len(adg_ids):
        sys.exit("two robots share an ADG id")

    G = adg.load_graph(a.graph)
    t0 = time.monotonic()
    try:
        result = adg.plan(G, specs, a.radius, a.step, a.max_states)
    except adg.Infeasible as e:
        sys.exit(f"No plan ({time.monotonic() - t0:.1f} s): {e}")
    except ValueError as e:
        sys.exit(str(e))
    planned_s = time.monotonic() - t0
    if a.save:
        with open(a.save, "w") as f:
            json.dump(result, f, indent=2)
        print(f"Planner output written to {a.save}")

    routes = {r: x["route"] for r, x in result["agents"].items()}
    stops = stops_for(result)
    run_id = a.run_id if a.run_id is not None else int(time.time()) % 10**9
    events = sorted({s[2] for st in stops.values() for s in st if s[1] == "emit"})
    if len(events) >= 1000:
        sys.exit("the plan has 1000 events or more, which the event hashes don't allow for")
    hash_of = {ev: run_id * 1000 + i for i, ev in enumerate(events)}
    m = result["meta"]
    print(f"Graph {a.graph}, radius {a.radius} m, run id {run_id} (event hashes {run_id * 1000} + event number)")
    print(f"Planned in {planned_s:.2f} s: {m['total_distance']} m driven in all, {m['n_dependencies']} dependencies, "
          f"{m['joint_positions_searched']} joint positions searched")

    plans = {}
    for rid, st in stops.items():
        cmds = goals_for(G, rid, routes, st, adg_ids, hash_of, a.controller)
        plans[rid] = cmds
        print(f"/{rid} (ADG id {adg_ids[rid]}), {vtext(routes[rid][0])} to {vtext(routes[rid][-1])}:")
        for _, _, d in cmds:
            print(f"    {d}")

    problems = []
    cycle = find_deadlock(stops)
    if cycle:
        problems.append("deadlock: these waits hold each other up: " + ", ".join(f"{r} stop {k + 1}" for r, k in cycle))
    else:
        worst, err = simulate(G, routes, stops)
        if err:
            problems.append(err)
        elif worst[1]:
            d, (r, o), (x, y) = worst
            msg = f"closest approach in 300 random-speed runs: {d:.2f} m ({r} at {vtext(x)}, {o} at {vtext(y)})"
            if d < 2 * a.radius:
                problems.append(msg + f", under {2 * a.radius:.2f} m")
            else:
                print(msg)
    for pr in problems:
        print("WARNING " + pr, file=sys.stderr)

    if a.dry_run:
        return 0
    if problems and not a.force:
        print("Not sent because of the warnings above; --force sends it anyway.", file=sys.stderr)
        return 1
    send(plans, a.interval)
    return 0


if __name__ == "__main__":
    sys.exit(main())
