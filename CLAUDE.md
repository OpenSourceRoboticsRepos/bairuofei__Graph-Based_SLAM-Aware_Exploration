# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

Code for "Graph-Based SLAM-Aware Exploration With Prior Topo-Metric Information" (Bai et al., RA-L 2024).
A ROS 1 (Noetic) catkin package named **`cpp_solver`** (the clone must be renamed to `cpp_solver` in a workspace).
Given a prior topo-metric graph of the environment (drawn in draw.io, `world/<map>/<map>.xml`), the robot plans a
TSP tour over the graph vertices and then inserts revisits ("informative loop closures") chosen by graph spectral
analysis (D-optimality of the weighted reduced Laplacian of the expected pose graph) to balance path length and
pose-graph reliability. Simulation uses Stage; SLAM, navigation and frontier exploration come from the authors'
fork of `navigation_2d` (https://github.com/bairuofei/navigation_2d: Karto mapper that publishes the pose graph as
`cpp_solver/PoseGraph`, so the two packages depend on each other).

## Architecture

- `src/MyPlanner.cpp/.h` + `exploration_plugins.cpp` -> `libCppExplorationPlugins`, an `ExplorationPlanner` plugin
  (`exploration.xml`) loaded by `nav2d_navigator` when `exploration_strategy:=MyPlanner`. Detects frontiers, assigns
  them to prior-graph vertices, follows the vertex sequence from the Python planner, uses A* (`src/AStar`) and
  `src/graph` utilities. `NearestFrontierPlanner` (nav2d) is the frontier baseline.
- `scripts/path_planner.py` (node `path_planner`): builds the prior graph (`read_drawio_to_nx.py`), solves the TSP
  (`concorde` via pyconcorde subprocess API, or `tsp_solver2` greedy), runs Alg. 1 (`offline_tsp_evaluation.py`)
  to add loop-closure revisits; services `path_plan_service`, `prior_graph_service`, `reliable_loop_service`;
  receives the SLAM pose graph (`slam_pose_graph`) and writes it to `results/graph<suffix>.g2o`.
  `only_use_tsp:=true` gives the TSP baseline.
- `src/pubPathGT.cpp` (`pub_path`): writes ground-truth (`/base_pose_ground_truth`) and SLAM trajectories (TUM format)
  to `results/gt_traj<suffix>.txt` / `slam_traj<suffix>.txt`. `src/updateDistance.cpp`: edge distances on the map.
- `launch/exploration.launch`: Stage + map_server + nav2d operator/mapper/navigator + the nodes above + RViz.
  Map selection by args `map_name`, `robot_position`, `map_width` (map3 = Env. 1 74x74 m is default; map4, map7, map8).
- Exploration is started with `rosservice call /StartMapping` then `/StartExploration`.
- Hard-coded path: `path_planner.py` pickles the prior map to `/home/ruofei/code/cpp/catkin_cpp_ws/src/cpp_solver/scripts/`.

## Build / run (native)

```bash
mkdir -p ws/src && cd ws/src
git clone https://github.com/bairuofei/navigation_2d.git
git clone <this repo> cpp_solver && mkdir cpp_solver/results
# deps: ros-noetic-stage-ros map-server costmap-2d p2os-urdf, libsuitesparse-dev libtbb-dev, pip tsp_solver2,
#       pyconcorde (branch pyconcorde-subprocess) + concorde executable on PATH
cd .. && catkin_make && source devel/setup.bash
roslaunch cpp_solver exploration.launch
rosservice call /StartMapping; rosservice call /StartExploration
```

## Docker

Added for replication (untracked): `Dockerfile`, `docker/demo.launch` (headless copy of exploration.launch: no
RViz/rqt, `stageros -g`, selectable world), `docker/run_demo.bash` (starts everything, calls the services, writes a
Stage world copy with `speedup`), `docker/evaluate.py` (stops after a sim-time budget or when exploration finishes;
prints explored area, path length, APE RMSE vs ground truth, pose-graph n_pose / degree / D-opt, `[demo] RESULT`).

```bash
docker build --network=host -t osrr/bairuofei__graph-based_slam-aware_exploration:demo .
docker run --rm --name osrr_slamaware -e ROS_MASTER_URI=http://localhost:11455 \
    -e SIM_SECONDS=1800 -e SPEEDUP=2 osrr/bairuofei__graph-based_slam-aware_exploration:demo
# baselines: -e STRATEGY=NearestFrontierPlanner   or   -e ONLY_TSP=true
```
CPU only; no GPU needed.

Docker-only fix: the image patches the dependency `navigation_2d/nav2d_karto/src/MultiMapper.cpp` so that
`publishPoseGraph()` is called from `sendMap()` (otherwise the navigator's frequent `getMap()` calls reset the
mapper's wall-clock timer and `path_planner` never receives `slam_pose_graph`). `MPLBACKEND=Agg` is required
because Xvfb sets `DISPLAY` and matplotlib would otherwise try TkAgg.
