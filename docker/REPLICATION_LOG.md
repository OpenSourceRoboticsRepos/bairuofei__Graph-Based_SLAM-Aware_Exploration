---
venue: RAL
year: 2024
repo: bairuofei__Graph-Based_SLAM-Aware_Exploration
url: https://github.com/bairuofei/Graph-Based_SLAM-Aware_Exploration
commit: 6752993
paper: Graph-Based SLAM-Aware Exploration With Prior Topo-Metric Information
languages: Python, C++
ros: ROS 1 Noetic
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/demo.launch, docker/run_demo.bash, docker/evaluate.py
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: bundled (Stage worlds + draw.io prior graphs in world/)
demo: headless Stage (Xvfb, speedup 2) + Karto (authors' navigation_2d fork) + SLAM-aware planner exploring map3 (paper Env. 1) to completion; evaluator prints explored area, path length, APE vs ground truth, pose-graph size/degree/D-opt
run_command: docker build --network=host -t osrr/bairuofei__graph-based_slam-aware_exploration:demo . && docker run --rm --name osrr_slamaware -e ROS_MASTER_URI=http://localhost:11455 osrr/bairuofei__graph-based_slam-aware_exploration:demo
result: partial
result_detail: "map3 explored to completion by both methods (1 run each): SLAM-aware 1425 s, 575 m, APE RMSE 0.33 m, 1023 poses, k=4.53 vs frontier 1047 s, 467 m, APE 0.20 m, 665 poses, k=3.31; paper Env.1 Ours 1263 s, 489 m, APE 0.20+-0.07 / Frontier 933 s, 405 m, APE 0.28+-0.13; lower APE of the SLAM-aware method not reproduced in this single run"
fixes: authors' navigation_2d fork cloned (pinned 96b3e1f) and cpp_solver messages generated first (nav2d_karto includes cpp_solver/PoseGraph.h without a build dependency); pyconcorde pinned to the old pyconcorde-subprocess branch (run_concorde API) + Concorde executable from Waterloo; stageros -g ignores speedup (free-runs ~25x) -> Stage GUI under Xvfb with world copy 'speedup 2'; MPLBACKEND=Agg (no tkinter); nav2d_karto patched in-image to publish slam_pose_graph from sendMap() (navigator getMap calls reset the wall-clock timer so the pose graph was never sent); map_update_rate scaled by 1/speedup; hard-coded /home/ruofei/... pickle dir created; headless launch without RViz/rqt
image_size: 3.0 GB
build_minutes: 4
work_minutes: 85
date: "2026-12-06"
---

## Summary

The repository is a ROS 1 Noetic catkin package (`cpp_solver`) implementing the SLAM-aware exploration planner of the
paper (TSP over a prior topo-metric graph + spectral (D-opt) selection of loop-closure revisits), running on top of
the authors' fork of `navigation_2d` (Karto SLAM, navigator, operator) in the Stage simulator. No upstream Docker.
I containerized it on `ros:noetic-ros-base-focal`, made a headless launch, and ran the paper's Env. 1 (`map3`, 74x74 m,
the default in `exploration.launch`) to exploration completion with the paper's method and with the frontier baseline,
CPU only (no GPU needed: Stage is 2D). Both runs explore the whole map and produce trajectories, pose graphs and
metrics. Times/distances are in the paper's range (12-18% higher), but in this single run the SLAM-aware method
had a higher APE (0.33 m) than the frontier baseline (0.20 m), whereas the paper reports 0.20 vs 0.28 m (means of 5
runs with std up to 0.13 m). Hence `partial`. Making the pose graph reach the planner needed a small in-image patch
of the dependency's mapper (see Steps).

## Repository

- `src/MyPlanner.cpp` (nav2d `ExplorationPlanner` plugin), `src/AStar`, `src/graph`; `src/pubPathGT.cpp` (GT/SLAM
  trajectory writer), `src/updateDistance.cpp`.
- `scripts/path_planner.py` (prior graph from draw.io XML, TSP with Concorde, Alg. 1 loop-closure insertion,
  pose-graph receiver writing g2o), `offline_tsp_evaluation.py`, `utils.py`, `read_drawio_to_nx.py`.
- `launch/exploration.launch` (Stage + map_server + nav2d + planner + RViz), `world/map3|4|7|8` (Env. 1-4).
- External: https://github.com/bairuofei/navigation_2d (Karto mapper publishes `cpp_solver/PoseGraph`), pyconcorde,
  Concorde, `p2os_urdf`, `stage_ros`.

## Steps

1. Read README / launch / CMake. Deps: navigation_2d fork, stage_ros, map_server, costmap_2d, p2os_urdf, suitesparse,
   TBB, Eigen, networkx/scipy/matplotlib, `tsp_solver` (pip `tsp_solver2`), pyconcorde with `from concorde import
   Problem, run_concorde`. That API exists in no released pyconcorde; it is the `pyconcorde-subprocess` branch
   (commit 393a235) referenced by the README's issue link; it needs the `concorde` executable on PATH
   (Waterloo `linux24/concorde.gz`, still online). All ROS packages still available from packages.ros.org for focal.
2. First build: `fatal error: cpp_solver/PoseGraph.h: No such file or directory` in nav2d_karto (parallel catkin
   build; no declared dependency). Fix: `catkin_make cpp_solver_generate_messages_cpp` first, then the full build
   (-j4). Build ~2-4 min; image 3.0 GB.
3. Headless launch `docker/demo.launch` = copy of `exploration.launch` without RViz/rqt_robot_steering. With
   `stageros -g` the simulation free-runs (135 s sim in 6 s wall) and ignores the world `speedup`: the robot barely
   moved. Switched to Stage's GUI under `xvfb-run` with a world copy containing `speedup 2` -> exactly 2x real time.
4. `path_planner.py` crashed: `ModuleNotFoundError: No module named 'tkinter'` (Xvfb sets DISPLAY, matplotlib picks
   TkAgg) -> `MPLBACKEND=Agg`. Hard-coded pickle path `/home/ruofei/code/cpp/catkin_cpp_ws/src/cpp_solver/scripts`
   created in the image.
5. Planner then ran (TSP + inserted loop vertices, e.g. `Send new plan: 8 7 6 5 4 3 ---> 9 15 ... 6(L) 12 36 38 37(L)`),
   but the g2o pose graph had a single vertex and "Really visited vertices" stayed empty: `rostopic hz
   /slam_pose_graph` showed no messages. In the fork, `publishPoseGraph()` is called only in the scan callback when
   `map_update_rate` (5 s, wall clock) has passed since the last `sendMap()`, but the navigator's `getMap()` service
   calls also run `sendMap()` and keep resetting that timer. Scaling `map_update_rate` by 1/speedup alone was not
   enough. Fix (Dockerfile sed on the cloned dependency, not on this repo): call `publishPoseGraph()` from
   `sendMap()`. Afterwards slam_pose_graph arrives every ~2-6 s, no index-mismatch errors, visited vertices tracked.
6. Added `docker/evaluate.py`: stops at the navigator's "Exploration has finished" or a sim-time budget; computes
   explored free area (/map) vs. the floor-plan free area, ground-truth path length, APE RMSE (SLAM trajectory vs
   Stage ground truth, timestamp association, no alignment, as evo_ape default), and from the g2o: n_pose, average
   degree k, D-opt / log-det of the reduced D-opt-weighted Laplacian.
7. Full runs on map3 (SPEEDUP=2, both containers in parallel on a loaded host, load ~21 on 16 cores).

## Result

SLAM-aware planner (`STRATEGY=MyPlanner`, `only_use_tsp=false`), 715 s wall:
```
[demo] sim t=   902s wall=   451s explored_free= 4638.2 m^2
[demo] METRICS {"map": "map3", "stop_reason": "finished", "sim_time_s": 1424.6, "wall_time_s": 715.3,
 "explored_free_m2": 4836.3, "gt_free_m2": 4612.6, "explored_free_ratio": 1.049, "path_length_m": 574.64,
 "ape_pairs": 1022, "ape_rmse_m": 0.327, "ape_mean_m": 0.18, "ape_max_m": 2.212, "n_pose": 1023, "n_edges": 2319,
 "n_loop_edges": 1297, "avg_degree_k": 4.53, "logdet_reduced_laplacian": 9607.12, "d_opt_reduced_laplacian": 12092.1356,
 "algebraic_connectivity": 0.212634}
[demo] RESULT: PASS
```
Frontier baseline (`STRATEGY=NearestFrontierPlanner`), 526 s wall:
```
[demo] METRICS {"map": "map3", "stop_reason": "finished", "sim_time_s": 1046.5, "explored_free_m2": 4667.4,
 "explored_free_ratio": 1.012, "path_length_m": 466.76, "ape_rmse_m": 0.204, "ape_max_m": 0.37, "n_pose": 665,
 "n_edges": 1102, "avg_degree_k": 3.31, "logdet_reduced_laplacian": 6189.74, "d_opt_reduced_laplacian": 11180.1871}
[demo] RESULT: PASS
```

| Env. 1 (map3) | n_pose | k | APE / m | t_total / s | d_total / m |
|---|---|---|---|---|---|
| Paper Frontier (5 runs) | 532+-17 | 3.02 | 0.28+-0.13 | 932.72 | 405.42 |
| Paper Ours (5 runs) | 625+-19 | 3.02 | 0.20+-0.07 | 1262.58 | 488.69 |
| Replication Frontier (1 run) | 665 | 3.31 | 0.204 | 1046.5 | 466.8 |
| Replication Ours (1 run) | 1023 | 4.53 | 0.327 | 1424.6 | 574.6 |

Both explore the whole floor plan (explored free area >= ground-truth free area; the excess is the free cells seen
through doorways/outside the bitmap's free mask). The SLAM-aware run is longer than the frontier one, as in the paper
(+36% time / +23% distance here vs +35% / +21% in the paper), and builds a much more connected pose graph (k 4.53 vs
3.31, higher D-opt / log-det), which is the paper's intended effect. However its APE RMSE is higher (0.33 m, max
2.2 m) than the frontier run's, so the paper's headline claim (smallest APE) is not reproduced in this single run.
The Concorde executable prints `ERROR: No dual change in basis finding code` occasionally (210 times), but always
returns a tour.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/bairuofei__Graph-Based_SLAM-Aware_Exploration.git
cd bairuofei__Graph-Based_SLAM-Aware_Exploration
docker build --network=host -t osrr/bairuofei__graph-based_slam-aware_exploration:demo .
docker run --rm --name osrr_slamaware -e ROS_MASTER_URI=http://localhost:11455 \
    -v $PWD/out:/ws/src/cpp_solver/results osrr/bairuofei__graph-based_slam-aware_exploration:demo
# baselines: -e STRATEGY=NearestFrontierPlanner   or   -e ONLY_TSP=true (TSP-based)
# other envs: -e MAP=map4|map7|map8 ; budget/speed: -e SIM_SECONDS=1800 -e SPEEDUP=2
```

## Limitations / notes

- One run per method on one environment (paper: 5 runs x 4 envs, 4 methods). APE varies a lot between runs in the
  paper (std up to 0.13 m, 0.62 m for TSP); more runs are needed to judge the APE claim. TSP-based and AGS baselines
  were not run (TSP is available via `ONLY_TSP=true`; AGS is not in the repo).
- The pose-graph publication fix changes when the mapper sends `slam_pose_graph` (each map send instead of a 5 s wall
  timer that in practice never fired under the navigator's getMap calls). In the authors' real-time setup this
  timing may have behaved differently; this affects the planner's "visited vertices" bookkeeping and the g2o output.
- n_pose is higher than the paper's for both methods (Karto adds a node per minimum travel distance; longer paths and
  the 2x speed-up on a loaded host may matter). Runs at SPEEDUP=2 under heavy host load; navigation is sim-time based,
  but the Karto `map_update_rate` is wall-clock (scaled by 1/speedup in the demo).
- Pose uncertainty with GTSAM (paper Fig. 5) not computed; D-opt of the weighted reduced Laplacian reported instead.
- Works fully on CPU; no GPU used.
