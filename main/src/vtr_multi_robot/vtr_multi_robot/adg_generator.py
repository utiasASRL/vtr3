#!/usr/bin/env python3
"""
adg_generator.py
================
Multi-robot planner for a VTR pose graph: finds a collision-free plan for every robot to reach
its goal, then turns it into an action dependency graph (ADG) of waits that keeps the robots
apart whatever their speeds.

  python3 adg_generator.py --graph env.graphml --agents agents.json --radius 1.0 --output plan.json

Agents JSON: [{"id": "R1", "start": "n0", "goal": "n152"}, ...]

Method
------
1. Cells. The graph is thinned to positions about --step apart along each stretch between
   junctions and dead ends (junctions, dead ends, starts and goals are always kept). Two robots
   are too close if their positions are under 2 * radius + step / 2 apart in a straight line;
   the step / 2 covers the stretch between two positions. Straight-line distance also covers
   robots on different branches near a junction.
2. Plan. A* over the joint positions of all robots, one robot moving to a neighbouring position
   per step, minimising the total distance driven (heuristic: each robot's shortest distance to
   its goal). Robots may go anywhere: back up, pull into a side branch to let others by, leave
   their goal and come back. The search is complete: if no plan exists it runs out of joint
   positions and says so (or gives up at max_states).
3. Dependencies. From the plan: when robot B makes a move to somewhere robot A has been close to
   earlier, B waits until A has made the move that took it out of reach. Any execution keeping
   these orders stays as far apart as the plan, at any speeds, and can't deadlock (the graph comes
   from a real execution, so it's acyclic). This is the standard ADG construction from a plan.
4. Fewer stops. VTR stops to emit or wait, so every dependency costs a stop on both robots. Where
   it keeps the graph acyclic a robot instead waits at the start of the stretch it's about to
   drive (a stretch ends at a junction, a dead end, or where it turns back); its waits there on
   one robot then collapse into one. Waiting earlier is always as safe.

The joint search grows exponentially with the number of robots that get in each other's way.

Output
------
  {
    "meta": {...},
    "agents": {"R1": {"start", "goal", "route": [graph nodes, in driving order, may revisit]}},
    "dependencies": [{"robot": "R2", "waits_at": <index into R2's route>,
                      "for": "R1", "reached": <index into R1's route>}, ...]
  }
meaning: R2, at route[waits_at], doesn't move on until R1 has got to its route[reached].
Raises Infeasible when there is no plan.
"""

from __future__ import annotations

import argparse
import heapq
import itertools
import json
import math
import sys
from pathlib import Path

try:
    import networkx as nx
except ImportError:
    sys.exit("networkx is required: pip install networkx")


class Infeasible(ValueError):
    pass


# ---------------------------------------------------------------------------
# Graph
# ---------------------------------------------------------------------------

def load_graph(path: str) -> nx.Graph:
    """Load an undirected GraphML graph with 'coords' node attributes (key0) and weights (key1)."""
    import xml.etree.ElementTree as ET
    ns = {"gml": "http://graphml.graphdrawing.org/xmlns"}
    root = ET.parse(path).getroot()
    G = nx.Graph()
    for node in root.findall(".//gml:node", ns):
        c = node.find(".//gml:data[@key='key0']", ns)
        if c is not None:
            x, y = map(float, c.text.split(","))
            G.add_node(node.get("id"), x=x, y=y)
    for edge in root.findall(".//gml:edge", ns):
        w = edge.find(".//gml:data[@key='key1']", ns)
        G.add_edge(edge.get("source"), edge.get("target"), weight=float(w.text) if w is not None else 1.0)
    return G


def euclid(G: nx.Graph, a: str, b: str) -> float:
    return math.hypot(G.nodes[a]["x"] - G.nodes[b]["x"], G.nodes[a]["y"] - G.nodes[b]["y"])


def special_nodes(G: nx.Graph) -> set:
    """Dead ends and junctions."""
    return {n for n, d in G.degree() if d != 2}


def build_cells(G: nx.Graph, keep: set, step: float) -> nx.Graph:
    """The positions robots plan over: special nodes and `keep`, plus points about `step` apart
    along the stretches between them. Edges carry the graph path between positions."""
    anchors = special_nodes(G) | set(keep)
    if not anchors:
        anchors = {next(iter(G))}
    C = nx.Graph()
    C.add_nodes_from(anchors)
    seen = set()
    for s in anchors:
        for nb in G.neighbors(s):
            if (s, nb) in seen:
                continue
            chain = [s, nb]
            while chain[-1] not in anchors:
                chain.append(next(x for x in G.neighbors(chain[-1]) if x != chain[-2]))
            seen.add((s, nb))
            seen.add((chain[-1], chain[-2]))
            kept, since = [0], 0.0
            for i in range(1, len(chain)):
                since += euclid(G, chain[i - 1], chain[i])
                if i == len(chain) - 1 or since >= step:
                    kept.append(i)
                    since = 0.0
            for a, b in zip(kept, kept[1:]):
                u, v, path = chain[a], chain[b], chain[a:b + 1]
                if u == v:
                    continue
                length = sum(G[path[i]][path[i + 1]]["weight"] for i in range(len(path) - 1))
                if not C.has_edge(u, v) or C[u][v]["length"] > length:
                    C.add_edge(u, v, path=path, length=length)
    return C


def edge_path(C, u, v):
    p = C[u][v]["path"]
    return p if p[0] == u else p[::-1]


# ---------------------------------------------------------------------------
# Joint search
# ---------------------------------------------------------------------------

def joint_astar(G, C, starts, goals, sep, max_states):
    """Shortest total-distance sequence of single-robot moves (robot, from, to) taking every robot
    from its start to its goal, never two closer than sep. Also returns the positions searched."""
    cells = list(C.nodes())
    ix = {c: i for i, c in enumerate(cells)}
    adj = [[(ix[n], C[c][n]["length"]) for n in C.neighbors(c)] for c in cells]
    near = [set() for _ in cells]
    for i, j in itertools.combinations(range(len(cells)), 2):
        if euclid(G, cells[i], cells[j]) < sep:
            near[i].add(j)
            near[j].add(i)
    for i in range(len(cells)):
        near[i].add(i)
    n = len(starts)
    s0 = tuple(ix[s] for s in starts)
    goal = tuple(ix[g] for g in goals)
    for name, cfg in (("start", s0), ("goal", goal)):
        for a, b in itertools.combinations(range(n), 2):
            if cfg[b] in near[cfg[a]]:
                raise Infeasible(f"robots {a} and {b} are closer than {sep:.2f} m at their {name}s")
    hs = []
    for g in goal:
        d = nx.single_source_dijkstra_path_length(C, cells[g], weight="length")
        hs.append([d.get(c, math.inf) for c in cells])
    if any(math.isinf(hs[r][s0[r]]) for r in range(n)):
        raise Infeasible("a robot's goal isn't connected to its start")

    def h(s):
        return sum(hs[r][s[r]] for r in range(n))

    g_cost = {s0: 0.0}
    parent = {s0: None}
    tie = itertools.count()
    open_ = [(h(s0), 0.0, next(tie), s0)]
    closed = set()
    while open_:
        _, g, _, s = heapq.heappop(open_)
        if s in closed:
            continue
        if s == goal:
            moves = []
            while parent[s] is not None:
                prev, r = parent[s]
                moves.append((r, cells[prev[r]], cells[s[r]]))
                s = prev
            return moves[::-1], len(closed)
        closed.add(s)
        for r in range(n):
            others = [s[o] for o in range(n) if o != r]
            for nb, w in adj[s[r]]:
                if any(o in near[nb] for o in others):
                    continue
                t = s[:r] + (nb,) + s[r + 1:]
                ng = g + w
                if ng < g_cost.get(t, math.inf):
                    if len(g_cost) >= max_states:
                        raise Infeasible(f"gave up after {max_states} joint positions (max_states)")
                    g_cost[t] = ng
                    parent[t] = (s, r)
                    heapq.heappush(open_, (ng + h(t), -ng, next(tie), t))
    raise Infeasible(f"no plan exists: all {len(closed)} reachable joint positions searched")


# ---------------------------------------------------------------------------
# Plan -> dependencies
# ---------------------------------------------------------------------------

def plan_dependencies(G, names, starts, moves, sep):
    """Edges ((A, a), (B, k)) on move numbers: A has made its a-th move before B makes its k-th.
    Move 0 is being at the start."""
    hist = {r: [s] for r, s in zip(names, starts)}
    deps = set()
    for r, _, y in moves:
        k = len(hist[r])
        for a in names:
            if a == r:
                continue
            last = max((i for i, p in enumerate(hist[a]) if euclid(G, p, y) < sep), default=None)
            if last is not None:
                deps.add(((a, last + 1), (r, k)))
        hist[r].append(y)
    return deps, hist


def event_graph(n_moves, deps):
    g = nx.DiGraph()
    for r, n in n_moves.items():
        g.add_node((r, 0))
        for k in range(1, n + 1):
            g.add_edge((r, k - 1), (r, k))
    g.add_edges_from(deps)
    return g


def reduce_edges(n_moves, deps):
    """Drop dependencies implied by others."""
    red = nx.transitive_reduction(event_graph(n_moves, deps))
    return {(u, v) for u, v in red.edges() if u[0] != v[0]}


def stretch_starts(cells_seq, anchors):
    """For each move k >= 1, the first move of the stretch it belongs to. A stretch ends on
    arriving at an anchor (junction, dead end, start or goal) or where the robot turns back."""
    first, out = 1, {}
    for k in range(1, len(cells_seq)):
        out[k] = first
        turns = k + 1 < len(cells_seq) and cells_seq[k + 1] == cells_seq[k - 1]
        if cells_seq[k] in anchors or turns:
            first = k + 1
    return out


def coarsen(n_moves, deps, starts_of):
    """Wait at the start of the stretch instead, where that keeps the graph acyclic."""
    g = event_graph(n_moves, deps)
    for (a, i), (b, j) in sorted(deps):
        early = (b, starts_of[b][j])
        if early == (b, j):
            continue
        g.remove_edge((a, i), (b, j))
        if nx.has_path(g, early, (a, i)):
            g.add_edge((a, i), (b, j))
        else:
            g.add_edge((a, i), early)
    return reduce_edges(n_moves, {(u, v) for u, v in g.edges() if u[0] != v[0]})


# ---------------------------------------------------------------------------
# Planner
# ---------------------------------------------------------------------------

def plan(G, agent_specs, radius=1.0, step=None, max_states=3_000_000):
    step = radius if step is None else step
    sep = 2 * radius + step / 2
    names = [a["id"] for a in agent_specs]
    if len(set(names)) < len(names):
        raise ValueError("two agents share an id")
    for a in agent_specs:
        for f in ("start", "goal"):
            if a[f] not in G:
                raise ValueError(f"{a['id']}: {f} {a[f]} isn't in the graph")
    starts = [a["start"] for a in agent_specs]
    goals = [a["goal"] for a in agent_specs]
    C = build_cells(G, set(starts) | set(goals), step)
    moves, expanded = joint_astar(G, C, starts, goals, sep, max_states)
    moves = [(names[r], u, v) for r, u, v in moves]

    deps, hist = plan_dependencies(G, names, starts, moves, sep)
    n_moves = {r: len(hist[r]) - 1 for r in names}
    deps = reduce_edges(n_moves, deps)
    anchors = special_nodes(G) | set(starts) | set(goals)
    deps = coarsen(n_moves, deps, {r: stretch_starts(hist[r], anchors) for r in names})
    if not nx.is_directed_acyclic_graph(event_graph(n_moves, deps)):
        raise AssertionError("dependency graph has a cycle")

    # each robot's driven path on the graph, and where in it each move arrives
    routes, arrive = {}, {}
    for r in names:
        path, arr = [hist[r][0]], [0]
        for u, v in zip(hist[r], hist[r][1:]):
            path += edge_path(C, u, v)[1:]
            arr.append(len(path) - 1)
        routes[r], arrive[r] = path, arr

    out = [{"robot": b, "waits_at": arrive[b][j - 1], "for": a, "reached": arrive[a][i]}
           for (a, i), (b, j) in sorted(deps, key=lambda e: (e[1][0], e[1][1]))]
    length = sum(C[u][v]["length"] for _, u, v in moves)
    return {
        "meta": {"radius": radius, "step": step, "separation": sep, "positions": C.number_of_nodes(),
                 "joint_positions_searched": expanded, "moves": len(moves),
                 "total_distance": round(length, 2), "n_dependencies": len(out)},
        "agents": {r: {"start": routes[r][0], "goal": routes[r][-1], "route": routes[r]} for r in names},
        "dependencies": out,
    }


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

def main() -> None:
    p = argparse.ArgumentParser(description="Multi-robot planner and ADG generator.")
    p.add_argument("--graph", required=True, help="GraphML environment file.")
    p.add_argument("--agents", required=True, help='Agents JSON: [{"id","start","goal"}, ...]')
    p.add_argument("--radius", type=float, default=1.0, help="robot radius; centres stay 2*radius apart (default 1.0)")
    p.add_argument("--step", type=float, default=None, help="spacing of the planning positions (default radius)")
    p.add_argument("--max-states", type=int, default=3_000_000, help="give up after this many joint positions")
    p.add_argument("--output", default="adg_plan.json", help="output JSON file")
    a = p.parse_args()

    G = load_graph(a.graph)
    with open(a.agents) as f:
        specs = json.load(f)
    try:
        result = plan(G, specs, a.radius, a.step, a.max_states)
    except ValueError as e:
        sys.exit(str(e))
    m = result["meta"]
    print(f"{len(specs)} robots: {m['moves']} moves, {m['total_distance']} m in all, "
          f"{m['n_dependencies']} dependencies ({m['joint_positions_searched']} joint positions searched)")
    Path(a.output).write_text(json.dumps(result, indent=2))
    print(f"Written: {a.output}")


if __name__ == "__main__":
    main()
