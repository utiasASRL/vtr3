# vtr_gui

The VT&R3 mission console: a web page for watching robots on the pose graph and
building their mission plans, for one robot or several.

## How it fits together

Every robot runs one `robot_bridge`, in the navigator's namespace. It talks only
to its own navigator over ROS and serves, on port 5200:

- the console itself,
- the satellite background tiles (proxied from Google and cached under `$VTRTEMP/gui_tile_cache`),
- `/fleet`, the fleet config (`$VTRSRC/config/fleet.yaml`),
- a Socket.IO connection that pushes the robot's state and accepts its commands.

The browser connects to each robot it monitors. No robot is a host, and the GUI
needs no ROS traffic between robots. One robot is just the one-entry case.

```bash
ros2 run vtr_gui robot_bridge --ros-args -r __ns:=/vtr                 # single robot
ros2 run vtr_gui robot_bridge --ros-args -r __ns:=/prof_plum/vtr \
  -r action_dependency:=/action_dependency                             # one of several robots
```

Open `http://<robot>:5200/` for that robot, or
`http://<robot>:5200/?robots=prof-plum,mr-green` to monitor several. Robots can
also be added and removed in the console, and the address bar keeps the list.
Add `&view=plans` to open on the full plans instead of the robot cards.

Robots that share ADG events must have `action_dependency` remapped to one
global topic, on both the navigator and the bridge (`vtr_hunters.launch.py` and
the hunter launch files do this).

### Fleet config

`config/fleet.yaml` maps hostnames to a display name, a path colour and the
robot's ADG id. Robots missing from it still work, with the name they report and
a spare colour.

### Pose graph selection

The setup step that chose a pose graph at start-up is not part of the console
yet. For now the launch files take the graph folder from `GRAPH_DIR`:

```bash
GRAPH_DIR=$VTRTEMP/lidar/2026-11-10 tmuxp load launch/online_ouster_warthog.launch.yaml
```

## What the console does

- **Robot cards** (the default view) show each robot's state, where it is and
  its current or next goal, with Begin all, Pause all and Clear all for the fleet.
- **Plan Robots** opens one lane per robot: the goal queue with finished goals
  above it, and an *Add a goal* row for repeat, localize (a vertex plus a search
  window), select controller, publish or wait for an ADG event, pause and teach.
  New goals wait for Begin. Waypoints can be typed, picked on the map, or given
  by waypoint name.
- **ADG events** have a colour and shape each, shown on every Publish and Wait
  that uses them and in the legend; a badge fills in once the event is published.
- **Merge** during a teach: pick a guess and a window on the map. The proposal
  updates live as the robot drives, then Accept closes the loop or Reject keeps
  teaching. **Finish** ends the teach without a closure.
- **Name waypoints** on the pose graph header names a vertex on every connected
  robot's graph.

Not ported from the previous GUI yet: move graph, annotate route, force add
vertex, run colours and edge weights, and the task queue view.

## Developing without a robot

The quickest start is the two-robot dev session, then open
http://localhost:5290/?robots=localhost:5290,localhost:5291:

```bash
tmuxp load $VTRSRC/launch/dev_fake_two_robots.launch.yaml
```

It runs on its own ROS domain and on ports 5290/5291, with names and colours from
`config/fleet_dev.yaml`, so it doesn't interfere with a real navigator on the same
machine.

`fake_navigator` offers the navigator's GUI-facing topics and services on a small
synthetic graph and simulates mission commands:

```bash
ros2 run vtr_gui fake_navigator --ros-args -r __ns:=/prof_plum/vtr -r action_dependency:=/action_dependency -p start_vertex:=0-0
ros2 run vtr_gui robot_bridge   --ros-args -r __ns:=/prof_plum/vtr -r action_dependency:=/action_dependency -p port:=5200
```

Run a second pair with another namespace, start vertex (for example `1-0`) and
port (`5201`), then open `http://localhost:5200/?robots=localhost:5200,localhost:5201`.
A host with a port in it is used as is, so both bridges can share one machine.

The front end lives in `vtr_gui/vtr-gui/src/console`; `colcon build --packages-select vtr_gui` rebuilds it.
