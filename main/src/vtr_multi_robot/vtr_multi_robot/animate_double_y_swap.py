#!/usr/bin/env python3
"""Animate the goals start_double_y_swap.py sends to the robots, as the navigators would run them.

Each robot drives its repeats at --speed, along the shortest route between waypoints (as VTR
plans it), stops at the end of every repeat, emits its events there, and waits there until every
event it waits for has been emitted. --stop-time adds a pause at each stop for stopping and
starting again. The goals come from the same code that sends them, with the same plan, graph and
--min-repeat, so this shows the plan as sent, not as planned.

  ros2 run vtr_multi_robot animate_double_y_swap.py                      # diagonal, 0.75 m/s
  python3 animate_double_y_swap.py --kind horizontal --out horizontal.gif  # works without ROS too

Writes a GIF (or an MP4, by --out's extension). Robots are drawn as discs --separation across,
so touching discs are at the plan's minimum separation; the closest approach is reported.
"""
import argparse
import heapq
import math
import os
import sys
import types


def _ros_stand_ins():
    """Stand-ins for the ROS modules start_double_y_swap imports, so this runs without ROS."""
    class Msg:
        ADD_GOAL, LOCALIZE, BEGIN_GOALS = 0, 1, 2
        REPEAT, SELECT_CONTROLLER, PUBLISH_DEPENDENCY, WAIT_FOR_DEPENDENCY = 0, 1, 2, 3

        def __init__(self, **kw):
            self.__dict__.update(kw)

    msgs = types.ModuleType("vtr_navigation_msgs.msg")
    msgs.ActionDependency = msgs.GoalHandle = msgs.MissionCommand = Msg
    sys.modules.setdefault("vtr_navigation_msgs", types.ModuleType("vtr_navigation_msgs"))
    sys.modules["vtr_navigation_msgs.msg"] = msgs
    rclpy = types.ModuleType("rclpy")
    rclpy.utilities = types.SimpleNamespace(remove_ros_args=lambda a: a)
    sys.modules["rclpy"] = rclpy
    node = types.ModuleType("rclpy.node")
    node.Node = object
    sys.modules["rclpy.node"] = node
    qos = types.ModuleType("rclpy.qos")
    qos.QoSProfile = qos.ReliabilityPolicy = qos.DurabilityPolicy = object
    sys.modules["rclpy.qos"] = qos


try:
    import rclpy  # noqa: F401
    import vtr_navigation_msgs.msg  # noqa: F401
except ImportError:
    _ros_stand_ins()

try:
    from vtr_multi_robot import start_double_y_swap as swap
except ImportError:   # run from the source folder
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import start_double_y_swap as swap

COLOURS = {"mr_green": "#1E8C3A", "prof_plum": "#7B3F8C", "col_mustard": "#D4A017", "mrs_peacock": "#1F6FB2"}


# ---------------------------------------------------------------- the goals, as the navigator runs them
def shortest_path(adj, a, b):
    dist, prev, todo = {a: 0.0}, {}, [(0.0, a)]
    while todo:
        d, u = heapq.heappop(todo)
        if u == b:
            break
        if d > dist[u]:
            continue
        for v, w in adj[u]:
            if d + w < dist.get(v, math.inf):
                dist[v], prev[v] = d + w, u
                heapq.heappush(todo, (d + w, v))
    path = [b]
    while path[-1] != a:
        path.append(prev[path[-1]])
    return path[::-1]


def steps_of(cmds):
    """A robot's commands as ("localize", v) / ("repeat", [waypoints]) / ("emit", ev) / ("wait", ev)."""
    out = []
    for msg, desc in cmds:
        if desc.startswith("localize"):
            out.append(("localize", msg.vertex))
        elif desc.startswith("repeat"):
            out.append(("repeat", list(msg.goal_handle.waypoints)))
        elif desc.startswith("emit"):
            d = msg.goal_handle.dependency
            out.append(("emit", (d.robot_id, d.event_hash)))
        elif desc.startswith("wait"):
            d = msg.goal_handle.dependency
            out.append(("wait", (d.robot_id, d.event_hash)))
    return out


def timelines(plans, coords, adj, speed, stop_time):
    """Per robot: [(t, x, y)] knots (positions in between are linear), and its waits as
    (t0, t1, text). Resolved in rounds, since a wait needs the time its event is emitted."""
    names = [ns for ns, _ in swap.ROBOTS]
    steps = [steps_of(c) for c in plans]
    state = [{"k": 0, "t": 0.0, "v": None, "knots": [], "waits": []} for _ in names]
    emitted = {}
    progress = True
    while progress:
        progress = False
        for i, st in enumerate(state):
            while st["k"] < len(steps[i]):
                kind, val = steps[i][st["k"]]
                if kind == "localize":
                    st["v"] = val
                    st["knots"].append((st["t"], *coords[val]))
                elif kind == "repeat":
                    path = [st["v"]]
                    for w in val:
                        path += shortest_path(adj, path[-1], w)[1:]
                    for a, b in zip(path, path[1:]):
                        (xa, ya), (xb, yb) = coords[a], coords[b]
                        st["t"] += math.hypot(xb - xa, yb - ya) / speed
                        st["knots"].append((st["t"], xb, yb))
                    st["v"] = path[-1]
                    if stop_time:
                        st["t"] += stop_time
                        st["knots"].append((st["t"], *coords[st["v"]]))
                elif kind == "emit":
                    emitted[val] = st["t"]
                elif kind == "wait":
                    if val not in emitted:
                        break   # not known yet: come back once the emitter has got there
                    t_free = emitted[val]
                    if t_free > st["t"]:
                        who = next(ns for ns, adg in swap.ROBOTS if adg == val[0])
                        st["waits"].append((st["t"], t_free, who))
                        st["t"] = t_free
                        st["knots"].append((st["t"], *coords[st["v"]]))
                st["k"] += 1
                progress = True
    stuck = [names[i] for i, st in enumerate(state) if st["k"] < len(steps[i])]
    if stuck:
        sys.exit(f"the goals deadlock: {', '.join(stuck)} wait for events never emitted")
    return names, [st["knots"] for st in state], [st["waits"] for st in state]


def position(knots, t):
    if t <= knots[0][0]:
        return knots[0][1:]
    for (t0, x0, y0), (t1, x1, y1) in zip(knots, knots[1:]):
        if t <= t1:
            f = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
            return x0 + f * (x1 - x0), y0 + f * (y1 - y0)
    return knots[-1][1:]


# ---------------------------------------------------------------- main
def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if "--ros-args" in argv:
        argv = argv[:argv.index("--ros-args")]
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--plan", default=swap.DEFAULT_PLAN, help="plan file (as start_double_y_swap.py)")
    p.add_argument("--graph", default=swap.DEFAULT_GRAPH, help="graphml (as start_double_y_swap.py)")
    p.add_argument("--kind", default="diagonal", help="which swap in the file (default diagonal)")
    p.add_argument("--min-repeat", type=float, default=1.5, help="as start_double_y_swap.py (default 1.5)")
    p.add_argument("--speed", type=float, default=0.75, help="driving speed, m/s (default 0.75)")
    p.add_argument("--stop-time", type=float, default=0.0, help="extra seconds at each stop (default 0)")
    p.add_argument("--separation", type=float, default=1.5, help="disc diameter, m: the plan's minimum separation (default 1.5)")
    p.add_argument("--speedup", type=float, default=4.0, help="seconds of plan per second of animation (default 4)")
    p.add_argument("--fps", type=int, default=10)
    p.add_argument("--out", default=None, help="output .gif or .mp4 (default double_y_<kind>_sent.gif in $VTRROOT/temp)")
    a = p.parse_args(argv)

    import json
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import animation
    from matplotlib.patches import Circle

    with open(a.plan) as f:
        plan = next((r for r in map(json.loads, filter(str.strip, f)) if r.get("kind") == a.kind), None)
    if plan is None:
        sys.exit(f"no '{a.kind}' plan in {a.plan}")
    swap.map_nodes(plan, swap.graph_ids(a.graph))
    coords, edges = swap.load_geometry(a.graph)
    plans, _ = swap.build(plan, 0, coords, swap.junction_clusters(edges), a.min_repeat)
    adj = {v: [] for v in coords}
    for u, v in edges:
        w = math.dist(coords[u], coords[v])
        adj[u].append((v, w))
        adj[v].append((u, w))
    names, knots, waits = timelines(plans, coords, adj, a.speed, a.stop_time)
    t_end = max(k[-1][0] for k in knots)

    # closest approach, sampled finely
    closest = (math.inf, 0.0, None)
    n_samples = int(t_end / 0.05) + 1
    for s in range(n_samples):
        t = s * 0.05
        pts = [position(k, t) for k in knots]
        for i in range(len(names)):
            for j in range(i + 1, len(names)):
                d = math.dist(pts[i], pts[j])
                if d < closest[0]:
                    closest = (d, t, (names[i], names[j]))
    print(f"{a.kind}: everyone home after {t_end:.1f} s at {a.speed} m/s; closest approach {closest[0]:.2f} m "
          f"({closest[2][0]} and {closest[2][1]}, at {closest[1]:.1f} s)")
    for name, w in zip(names, waits):
        total = sum(t1 - t0 for t0, t1, _ in w)
        print(f"  {name}: drives {knots[names.index(name)][-1][0] - total:.1f} s, waits {total:.1f} s"
              + (" (" + ", ".join(f"{t0:.0f}-{t1:.0f} s for {who}" for t0, t1, who in w) + ")" if w else ""))

    fig, ax = plt.subplots(figsize=(9, 6))
    for u, v in edges:
        ax.plot(*zip(coords[u], coords[v]), color="#bbbbbb", lw=2, zorder=1)
    xs, ys = zip(*coords.values())
    ax.set_xlim(min(xs) - 2, max(xs) + 2)
    ax.set_ylim(min(ys) - 2, max(ys) + 2)
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])
    for name, k in zip(names, knots):
        ax.plot(k[-1][1], k[-1][2], marker="*", ms=14, color=COLOURS.get(name, "k"), zorder=2)
    discs, labels, trails = [], [], []
    for name, k in zip(names, knots):
        c = COLOURS.get(name, "k")
        discs.append(ax.add_patch(Circle(k[0][1:], a.separation / 2, color=c, alpha=0.75, zorder=4)))
        labels.append(ax.text(0, 0, "", fontsize=8, ha="center", va="bottom", zorder=5))
        trails.append(ax.plot([], [], color=c, lw=1, alpha=0.6, zorder=3)[0])
    clock = ax.text(0.01, 0.98, "", transform=ax.transAxes, va="top", fontsize=10)
    ax.set_title(f"double_y {a.kind} swap as sent to the robots, {a.speed} m/s"
                 + (f", {a.stop_time:g} s per stop" if a.stop_time else ""), fontsize=11)

    frames = int(t_end / a.speedup * a.fps) + a.fps   # a second of rest at the end

    def draw(f):
        t = min(f * a.speedup / a.fps, t_end)
        pts = [position(k, t) for k in knots]
        too_close = {n for i, n in enumerate(names) for j, m in enumerate(names)
                     if i != j and math.dist(pts[i], pts[j]) < a.separation}
        for i, name in enumerate(names):
            discs[i].center = pts[i]
            discs[i].set_edgecolor("red" if name in too_close else "none")
            discs[i].set_linewidth(3 if name in too_close else 0)
            waiting = next((who for t0, t1, who in waits[i] if t0 <= t < t1), None)
            labels[i].set_position((pts[i][0], pts[i][1] + a.separation / 2 + 0.1))
            labels[i].set_text(name + (f"\nwaits for {waiting}" if waiting else ""))
            past = [position(knots[i], t - s * 0.25) for s in range(16)]   # the last 4 s
            trails[i].set_data([q[0] for q in past], [q[1] for q in past])
        clock.set_text(f"t = {t:5.1f} s")
        return discs + labels + trails + [clock]

    out = a.out or os.path.join(os.getenv("VTRROOT", os.path.expanduser("~/ASRL/vtr3")), "temp",
                                f"double_y_{a.kind}_sent.gif")
    writer = animation.FFMpegWriter(fps=a.fps) if out.endswith(".mp4") else animation.PillowWriter(fps=a.fps)
    animation.FuncAnimation(fig, draw, frames=frames, blit=False).save(out, writer=writer, dpi=80)
    print(f"Written: {out} ({frames} frames, {frames / a.fps:.0f} s at {a.speedup:g}x)")


if __name__ == "__main__":
    main()
