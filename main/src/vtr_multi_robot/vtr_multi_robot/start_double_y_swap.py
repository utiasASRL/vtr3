#!/usr/bin/env python3
"""Run a four-robot corner swap on the double_y graph, planned by mapf_learning/double_y_swap.py.

The plan file (results/double_y_swap.jsonl) holds one plan per swap kind ("diagonal",
"horizontal"). Each plan's `commands` give, per robot, drive segments along graph nodes. A segment can have gates, [k, b, t]: before driving it, wait until robot k has
finished its hop b (planned for time t).

That becomes VTR goals: robot k repeats to the end of hop b and emits event (k, b); the gated
robot waits for that event, then repeats along its segment. VTR can't emit an event on the
move, so every gate source is a stop, and there's no speed matching yet, so timing won't match
the plan; only the order is kept, which is what keeps the robots apart.

Taken literally that means a stop every 0.3 m wherever one robot follows another, and stops a
few centimetres apart in the junctions. So stops inside a junction (the tiny cycle where branches
meet counts as one junction) and stops that would leave a repeat shorter than --min-repeat are
removed where possible: their emits are sent later, at the next stop, and their waits done
earlier, at the previous stop. Either only makes robots wait longer, so the plan's order still
holds; a change is kept only if no wait becomes impossible. Waits that an earlier wait already
covers, and emits nobody waits for, are dropped too. Robots wait more, but drive in a few long
repeats.

  ros2 run vtr_multi_robot start_double_y_swap.py                    # diagonal swap
  ros2 run vtr_multi_robot start_double_y_swap.py --kind horizontal
  ros2 run vtr_multi_robot start_double_y_swap.py --dry-run          # print the goals only

Graph nodes are named after VTR vertex ids (n<id>, id = run << 32 | minor), as written by
$VTRROOT/vtr3_python/export_graphml.py. A plan made on the older graph with sequential names
(n0..n103) is mapped through --graph: node n<i> is the i-th node in that file.
"""
import argparse
import json
import os
import sys
import time
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from vtr_navigation_msgs.msg import ActionDependency, GoalHandle, MissionCommand

DEFAULT_PLAN = os.path.expanduser("~/ASRL/mapf_learning/results/double_y_swap.jsonl")
DEFAULT_GRAPH = os.path.join(os.getenv("VTRROOT", os.path.expanduser("~/ASRL/vtr3")), "vtr3_python", "double_y.graphml")

# Plan robots in mapf_learning's order: BL (0-0), TL (2-19), BR (0-61), TR (4-21).
# namespace, ADG robot id (as in config/fleet.yaml, so the console names the events)
ROBOTS = [
    ("mr_green", 1),      # BL, starts at 0-0
    ("prof_plum", 2),     # TL, starts at 2-19
    ("col_mustard", 3),   # BR, starts at 0-61
    ("mrs_peacock", 4),   # TR, starts at 4-21
]

CONTROLLER = "bicycle_mpc"

VERTEX = {}   # plan node name -> VTR vertex id, filled by map_nodes()


def graph_ids(path):
    """VTR vertex ids of the graphml's nodes, in file order."""
    ns = {"g": "http://graphml.graphdrawing.org/xmlns"}
    return [int(n.get("id").lstrip("n")) for n in ET.parse(path).getroot().iter(f"{{{ns['g']}}}node")]


def load_geometry(path):
    """Vertex id -> (x, y), and the edges as vertex id pairs, from the graphml."""
    ns = {"g": "http://graphml.graphdrawing.org/xmlns"}
    root = ET.parse(path).getroot()
    coords, edges = {}, []
    for n in root.iter(f"{{{ns['g']}}}node"):
        c = n.find(f"{{{ns['g']}}}data[@key='key0']")
        if c is not None:
            x, y = map(float, c.text.split(","))
            coords[int(n.get("id").lstrip("n"))] = (x, y)
    for e in root.iter(f"{{{ns['g']}}}edge"):
        edges.append((int(e.get("source").lstrip("n")), int(e.get("target").lstrip("n"))))
    return coords, edges


def junction_clusters(edges):
    """Junction vertex -> cluster id, where junctions joined directly by an edge (the tiny
    cycles where branches meet) form one cluster: the console treats it as one junction."""
    deg = {}
    for a, b in edges:
        deg[a] = deg.get(a, 0) + 1
        deg[b] = deg.get(b, 0) + 1
    junctions = {v for v, d in deg.items() if d >= 3}
    parent = {v: v for v in junctions}

    def find(v):
        while parent[v] != v:
            parent[v] = parent[parent[v]]
            v = parent[v]
        return v

    for a, b in edges:
        if a in junctions and b in junctions:
            parent[find(a)] = find(b)
    return {v: find(v) for v in junctions}


def map_nodes(plan, ids):
    """Plan node names to vertex ids: directly if the plan uses vertex ids, else by position."""
    names = {n for segs in plan["commands"] for s in segs for n in s["nodes"]}
    nums = {name: int(name.lstrip("n")) for name in names}
    known = set(ids)
    if all(v in known for v in nums.values()):
        VERTEX.update(nums)
        return "the plan's nodes are vertex ids"
    if all(v < len(ids) for v in nums.values()):
        VERTEX.update({name: ids[v] for name, v in nums.items()})
        return "the plan's nodes are numbered in order; mapped to vertex ids by their position in the graph"
    missing = sorted(n for n, v in nums.items() if v not in known)[:5]
    raise ValueError(f"plan nodes such as {', '.join(missing)} aren't in the graph")


def vertex_of(node: str) -> int:
    return VERTEX[node]


def vtext(v: int) -> str:
    return f"{v >> 32}-{v & 0xFFFFFFFF}"


# ---------------------------------------------------------------- mission commands
def add_goal(gh: GoalHandle) -> MissionCommand:
    msg = MissionCommand()
    msg.type = MissionCommand.ADD_GOAL
    msg.goal_handle = gh
    return msg


def select_controller(name):
    gh = GoalHandle(type=GoalHandle.SELECT_CONTROLLER, controller_name=name)
    return add_goal(gh), f"select controller {name}"


def repeat(waypoints):
    gh = GoalHandle(type=GoalHandle.REPEAT)
    gh.waypoints = list(waypoints)
    return add_goal(gh), "repeat to " + " -> ".join(vtext(v) for v in waypoints)


def publish_event(robot_id, event_hash):
    gh = GoalHandle(type=GoalHandle.PUBLISH_DEPENDENCY)
    gh.dependency = ActionDependency(robot_id=robot_id, event_hash=event_hash)
    return add_goal(gh), f"emit event ({robot_id}, {event_hash})"


def wait_for_event(robot_id, event_hash):
    gh = GoalHandle(type=GoalHandle.WAIT, has_dependency=True)
    gh.dependency = ActionDependency(robot_id=robot_id, event_hash=event_hash)
    return add_goal(gh), f"wait for event ({robot_id}, {event_hash})"


def localize(v):
    msg = MissionCommand(type=MissionCommand.LOCALIZE, vertex=v)
    return msg, f"localize at {vtext(v)}"


def begin_goals():
    return MissionCommand(type=MissionCommand.BEGIN_GOALS), "begin"


# ---------------------------------------------------------------- plan -> goals
def route_waypoints(vertices, cluster_of):
    """Waypoints for driving along vertices: every point where the robot turns back, and the end.
    A junction cluster counts as one vertex, so moves inside it add nothing. VTR plans the
    shortest route between waypoints, which on this graph is the planned one."""
    runs = []   # (key, last vertex) with consecutive vertices of one cluster merged
    for v in vertices:
        key = cluster_of.get(v, v)
        if runs and runs[-1][0] == key:
            runs[-1] = (key, v)
        else:
            runs.append((key, v))
    if len(runs) < 2:
        return []
    wps = [runs[i][1] for i in range(1, len(runs) - 1) if runs[i - 1][0] == runs[i + 1][0]]
    wps.append(vertices[-1])
    return wps


def acyclic(stops, emitter):
    """Whether the stops can all be passed: each robot passes its stops in order, emitting before
    waiting at each, and a wait needs its event emitted. Kahn's algorithm on that graph."""
    succ, indeg = {}, {}

    def edge(u, v):
        succ.setdefault(u, []).append(v)
        indeg[v] = indeg.get(v, 0) + 1
        indeg.setdefault(u, 0)

    where = {}
    for i, st in enumerate(stops):
        prev = None
        for p in sorted(st):
            e, w = (i, p, 0), (i, p, 1)
            edge(e, w)
            if prev:
                edge(prev, e)
            prev = w
            for h in st[p]["emit"]:
                where[(emitter[i], h)] = e
    for i, st in enumerate(stops):
        for p, a in st.items():
            for ev in a["wait"]:
                if ev not in where:
                    return False
                edge(where[ev], (i, p, 1))
    todo = [u for u, d in indeg.items() if d == 0]
    seen = 0
    while todo:
        u = todo.pop()
        seen += 1
        for v in succ.get(u, []):
            indeg[v] -= 1
            if indeg[v] == 0:
                todo.append(v)
    return seen == len(indeg)


def tidy(stops, vseqs, cum, cluster_of, emitter, min_len):
    """Remove stops inside junction clusters and stops at either end of a repeat shorter than
    min_len, by sending the stop's emits later (at the next stop) and doing its waits earlier (at
    the previous stop, or the start). Both only make robots wait longer, so the order the plan
    keeps the robots apart by still holds; a change is kept only if no wait becomes impossible.
    Returns how many stops were removed."""
    removed, changed = 0, True
    while changed:
        changed = False
        for i, st in enumerate(stops):
            end = len(vseqs[i]) - 1
            pts = sorted(st)
            for n, p in enumerate(pts):
                if p in (0, end):   # waiting at the start, and the goal, need no repeat
                    continue
                prev = pts[n - 1] if n else 0
                nxt = pts[n + 1] if n + 1 < len(pts) else end
                short = cum[i][p] - cum[i][prev] < min_len or cum[i][nxt] - cum[i][p] < min_len
                if not (short or vseqs[i][p] in cluster_of):
                    continue
                trial = [{q: {"emit": list(a["emit"]), "wait": list(a["wait"])} for q, a in x.items()} for x in stops]
                moved = trial[i].pop(p)
                if moved["emit"]:
                    trial[i].setdefault(nxt, {"emit": [], "wait": []})["emit"][:0] = moved["emit"]
                if moved["wait"]:
                    trial[i].setdefault(prev, {"emit": [], "wait": []})["wait"].extend(moved["wait"])
                if acyclic(trial, emitter):
                    stops[:] = trial
                    removed += 1
                    changed = True
                    break
    return removed


def prune_events(stops, emitter):
    """Keep one wait per robot waited for at each stop, and none where an earlier stop already
    waited for that robot to get as far: a robot emits its events in route order, so the one it
    emits last covers the rest. Then drop emits nobody waits for, and stops left empty.
    Returns the number of events left."""
    pos, same = {}, {}   # event -> its stop on the emitter's route; -> the stop's last event
    for i, st in enumerate(stops):
        for p, a in st.items():
            for h in a["emit"]:
                pos[(emitter[i], h)] = p
                same[(emitter[i], h)] = (emitter[i], a["emit"][-1])   # all emitted at one moment
    for st in stops:
        waited = {}   # robot waited for -> furthest stop of it already waited for
        for p in sorted(st):
            latest = {}
            for ev in st[p]["wait"]:
                ev = same[ev]
                if ev[0] not in latest or pos[ev] > pos[latest[ev[0]]]:
                    latest[ev[0]] = ev
            st[p]["wait"] = sorted(ev for ev in latest.values() if pos[ev] > waited.get(ev[0], -1))
            for ev in st[p]["wait"]:
                waited[ev[0]] = pos[ev]
    needed = {ev for st in stops for a in st.values() for ev in a["wait"]}
    for i, st in enumerate(stops):
        for p in list(st):
            st[p]["emit"] = [h for h in st[p]["emit"] if (emitter[i], h) in needed]
            if not st[p]["emit"] and not st[p]["wait"]:
                del st[p]
    return len(needed)


def build(plan, base, coords, cluster_of, min_len):
    """Per plan robot: a list of (MissionCommand, description). Event (k, b) gets hash base + b."""
    cmds = plan["commands"]
    n = len(cmds)
    if n != len(ROBOTS):
        raise ValueError(f"the plan has {n} robots but ROBOTS lists {len(ROBOTS)}")

    # flatten each robot's segments into hops: hop a goes from seq[a] to seq[a + 1]
    seqs, gates_at = [], []
    for segs in cmds:
        seq, gates = [segs[0]["nodes"][0]], {}
        for s in segs:
            if s["nodes"][0] != seq[-1]:
                raise ValueError("segments don't join up")
            if s["gate"]:
                gates[len(seq) - 1] = [(int(k), int(b)) for k, b, _ in s["gate"]]
            seq += s["nodes"][1:]
        if len(seq) > 1000:
            raise ValueError("a robot has 1000 hops or more, which the event hashes don't allow for")
        seqs.append(seq)
        gates_at.append(gates)

    # robot k emits (k, b) on arriving at the end of hop b, i.e. at node index b + 1; the gated
    # robot waits for it before driving on from its node index
    stops = [dict() for _ in range(n)]
    for i, gates in enumerate(gates_at):
        for idx, g in gates.items():
            for k, b in g:
                stops[k].setdefault(b + 1, {"emit": [], "wait": []})
                if base + b not in stops[k][b + 1]["emit"]:
                    stops[k][b + 1]["emit"].append(base + b)
                stops[i].setdefault(idx, {"emit": [], "wait": []})["wait"].append((ROBOTS[k][1], base + b))

    vseqs = [[vertex_of(x) for x in seq] for seq in seqs]
    cum = []
    for vs in vseqs:
        c = [0.0]
        for a, b in zip(vs, vs[1:]):
            (xa, ya), (xb, yb) = coords[a], coords[b]
            c.append(c[-1] + ((xa - xb) ** 2 + (ya - yb) ** 2) ** 0.5)
        cum.append(c)
    emitter = [adg for _, adg in ROBOTS]
    before = sum(len(st) for st in stops)
    if not acyclic(stops, emitter):
        raise ValueError("the plan's gates can't all be met (a wait for an event never emitted, or a cycle)")
    removed = tidy(stops, vseqs, cum, cluster_of, emitter, min_len)
    events = prune_events(stops, emitter)
    if not acyclic(stops, emitter):
        raise AssertionError("pruning the events broke the plan")

    plans, lengths = [], []
    for i in range(n):
        vs, adg, st = vseqs[i], ROBOTS[i][1], stops[i]
        out = [localize(vs[0]), select_controller(CONTROLLER)]
        at = 0
        for idx in sorted(set(st) | {len(vs) - 1}):
            if idx > at:
                wps = route_waypoints(vs[at:idx + 1], cluster_of)
                if wps:
                    out.append(repeat(wps))
                    lengths.append(cum[i][idx] - cum[i][at])
                at = idx
            for h in st.get(idx, {}).get("emit", []):
                out.append(publish_event(adg, h))
            for k_adg, h in st.get(idx, {}).get("wait", []):
                out.append(wait_for_event(k_adg, h))
        # out.append(begin_goals())
        plans.append(out)
    return plans, {"stops_before": before, "stops_removed": removed, "repeat_lengths": lengths}


# ---------------------------------------------------------------- sending
class PlanSender(Node):
    def __init__(self, plans):
        super().__init__("double_y_swap_sender")
        qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
        self.plans = plans
        self.pubs = [self.create_publisher(MissionCommand, f"/{ns}/vtr/mission_command", qos) for ns, _ in ROBOTS]

    def send(self, interval):
        # give the navigators time to discover the publishers
        deadline = time.time() + 10.0
        while time.time() < deadline and any(p.get_subscription_count() == 0 for p in self.pubs):
            time.sleep(0.2)
        for (ns, _), p in zip(ROBOTS, self.pubs):
            if p.get_subscription_count() == 0:
                self.get_logger().warning(f"no navigator is listening on /{ns}/vtr/mission_command")
        time.sleep(1.0)
        for step in range(max(len(p) for p in self.plans)):
            for pub, plan in zip(self.pubs, self.plans):
                if step < len(plan):
                    pub.publish(plan[step][0])
            time.sleep(interval)
        self.get_logger().info("Plan sent")


def main(argv=None):
    argv = rclpy.utilities.remove_ros_args(sys.argv if argv is None else argv)[1:]
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--plan", default=DEFAULT_PLAN, help=f"plan file (default {DEFAULT_PLAN})")
    p.add_argument("--graph", default=DEFAULT_GRAPH, help=f"graphml with VTR vertex ids (default {DEFAULT_GRAPH})")
    p.add_argument("--kind", default="diagonal", help="which swap in the file (default diagonal)")
    p.add_argument("--dry-run", action="store_true", help="print the goals without sending them")
    p.add_argument("--interval", type=float, default=0.2, help="seconds between commands (default 0.2)")
    p.add_argument("--min-repeat", type=float, default=1.5,
                   help="remove stops that would leave a repeat shorter than this, metres, where the plan's order "
                        "allows (default 1.5); 0 keeps every stop except inside junctions")
    p.add_argument("--run-id", type=int, default=None,
                   help="makes this run's event hashes unique (default: from the clock). Navigators remember "
                        "every event they've seen and the topic replays old ones, so reusing hashes from an "
                        "earlier run would let waits pass at once")
    a = p.parse_args(argv)

    with open(a.plan) as f:
        rows = [json.loads(line) for line in f if line.strip()]
    plan = next((r for r in rows if r.get("kind") == a.kind), None)
    if plan is None:
        sys.exit(f"no '{a.kind}' plan in {a.plan}; it has: {', '.join(r.get('kind', '?') for r in rows)}")
    run_id = a.run_id if a.run_id is not None else int(time.time()) % 10**9
    base = run_id * 1000          # hop indices stay below 1000
    print(f"Graph {a.graph}: " + map_nodes(plan, graph_ids(a.graph)))
    coords, edges = load_geometry(a.graph)
    plans, info = build(plan, base, coords, junction_clusters(edges), a.min_repeat)
    lengths = info["repeat_lengths"]
    short = sum(1 for x in lengths if x < a.min_repeat)
    print(f"Stops: {info['stops_before']} in the plan, {info['stops_removed']} removed "
          f"(inside junctions or leaving a repeat under {a.min_repeat} m). Repeats: {len(lengths)}, "
          f"shortest {min(lengths):.2f} m, {short} still under {a.min_repeat} m (the plan's order needs those stops)")
    print(f"Run id {run_id}: event hashes are {base} + hop index")

    for (ns, adg), cmds in zip(ROBOTS, plans):
        drives = sum(1 for _, d in cmds if d.startswith("repeat"))
        emits = sum(1 for _, d in cmds if d.startswith("emit"))
        waits = sum(1 for _, d in cmds if d.startswith("wait"))
        print(f"/{ns} (ADG id {adg}): {drives} repeats (each ends in a stop), {emits} events emitted, {waits} waits")
        for _, d in cmds:
            print(f"    {d}")
    if a.dry_run:
        return

    rclpy.init()
    node = PlanSender(plans)
    try:
        node.send(a.interval)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
