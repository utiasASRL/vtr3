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

The browser connects to each robot it monitors, and the GUI needs no ROS traffic
between robots. One robot is just the one-entry case.

The robot whose address you open is the *primary* robot. The map shows its pose
graph, and it can't be removed from the console. Graphs are matched by folder name,
because each robot keeps its own copy under its own root. A robot on a graph with
another name, or with no graph, appears greyed out with its status and its graph's
name. The console sends it no commands, and the Pose Graph header warns about the
mismatch.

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

### Satellite tiles without internet

The bridge caches every tile it fetches under `$VTRTEMP/gui_tile_cache/<z>/<y>/<x>.jpg`.
Without internet it serves the cached tiles and blank ones for the rest. To cache a
site before going out, run this somewhere with internet:

```bash
ros2 run vtr_gui cache_tiles <lat> <lon> --radius 800 --dry-run   # how many tiles, roughly how big
ros2 run vtr_gui cache_tiles <lat> <lon> --radius 800
```

It covers a square of twice `--radius` metres for zooms `--min-zoom` to `--max-zoom`
(12 to 20). Tiles already cached are skipped, so it's safe to run again or to stop it
part-way. If you run it on a laptop, copy the cache folder to the robot afterwards
(`rsync -a $VTRTEMP/gui_tile_cache/ robot:<its $VTRTEMP>/gui_tile_cache/`). A
1.6 km square is about 4700 tiles, or roughly 115 MB.

### Pose graph selection

The navigator runs under a lifecycle node, `<namespace>/navigator_manager`
(`vtr_navigation/navigator_manager.hpp`):

| Transition | Effect |
|---|---|
| configure | loads the pose graph in its `data_dir` parameter (a new one if `start_new_graph`) |
| activate / deactivate | turns sensor input on and off |
| cleanup | unloads the graph, which saves it |

The console's **Pose graphs…** dialog, also opened from the graph chip on each
robot, lists the primary robot's graph folders under its bridge's `graph_root`
(default `$VTRTEMP`). A folder counts as a pose graph if it contains a `graph`
folder. The primary's current graph is selected to start with. On each other
robot the dialog picks the folder with the same path, or failing that the same
name. It warns about robots that have no such graph, and doesn't load on them. The
dialog can also unload, or start a new graph in a new folder.

The online launch files start the navigator with no graph, and you choose one in
the console. The offline ones still load their `data_dir` at start-up.

The same works from the command line, e.g.
`ros2 param set /vtr/navigator_manager data_dir <folder>` then
`ros2 lifecycle set /vtr/navigator_manager configure` and `activate`.

## What the console does

- **Robot cards** (the default view) show each robot's state, where it is and
  its current or next goal, with Begin all, Pause all and Clear all for the fleet.
- **Plan Robots** opens one lane per robot: the goal queue with finished goals
  above it, and an *Add a goal* row for teach, repeat, localize (a vertex plus a
  search window), select controller, emit event and wait for event. New goals
  wait for Begin. Waypoints can be typed, picked on the map, or given by
  waypoint name. A localize goal holds once localized; its ✓ ends it as a success.
- **ADG events** have a colour and shape each. Emit event picks an unused hash
  itself, and Wait for event chooses among the events in the plans by symbol.
  The symbol shows on every Emit and Wait for that uses it, and fills in once the
  event is published.
- **Merge** during a teach: pick a guess and a window on the map. The proposal
  updates live as the robot drives, then Accept closes the loop or Reject keeps
  teaching. **Finish** ends the teach without a closure.
- **Name waypoints** on the pose graph header names a vertex on every connected
  robot's graph.
- **Set Corridor Width** on the pose graph header sets how far robots may stray from the
  taught path, either side, on a window of vertices around a clicked vertex (as for
  localize) or on the whole graph. The map previews the selection at the new width. The
  navigator supports 0.2, 0.5, 1.0, 1.5, 2.0, 2.5 and 10 m, so a typed width snaps to the
  nearest. Apply sets it on every connected robot's copy of the graph.
- **Move Graph** aligns the pose graph with the satellite map by hand. Apply gives
  every robot on the graph the same absolute position, rotation and scale (the shown
  graph's plus the move), so copies that drifted apart line up again. It warns when a
  robot's copy is aligned differently, and Apply works then even with no move.

Not ported from the previous GUI yet: annotate route, force add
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
port (`5201`). To try a graph mismatch, give one pair a different
`-p graph_name:=/any/path/other_graph/graph`. Then open `http://localhost:5200/?robots=localhost:5200,localhost:5201`.
A host with a port in it is used as is, so both bridges can share one machine.

The front end lives in `vtr_gui/vtr-gui/src/console`; `colcon build --packages-select vtr_gui` rebuilds it.
