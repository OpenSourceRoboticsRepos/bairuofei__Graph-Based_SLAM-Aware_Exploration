#!/bin/bash
# Headless demo: Stage + Karto (nav2d fork) + SLAM-aware exploration planner on a bundled world.
# Runs for at most SIM_SECONDS of simulated time (or until the navigator reports that exploration finished),
# then evaluates explored area, path length, APE (SLAM vs ground truth) and pose-graph D-optimality.
set -e
source /ws/devel/setup.bash
set -u
MAP=${MAP:-map3}
STRATEGY=${STRATEGY:-MyPlanner}          # MyPlanner (paper) | NearestFrontierPlanner (baseline)
ONLY_TSP=${ONLY_TSP:-false}             # true -> TSP-based baseline (with MyPlanner)
SIM_SECONDS=${SIM_SECONDS:-1800}
SPEEDUP=${SPEEDUP:-2}
TSP_SOLVER=${TSP_SOLVER:-concorde}
PORT=$(echo "${ROS_MASTER_URI:-http://localhost:11311}" | sed 's/.*://')
case $MAP in
  map3) POS="-28.0 -28.0 0"; WIDTH=74.0;;
  map4) POS="-17.9 -26.35 0"; WIDTH=39.8;;
  map7) POS="-55 -20 0"; WIDTH=138.2;;
  map8) POS="0.0 0.0 0"; WIDTH=86.8;;
  *) echo "unknown MAP $MAP"; exit 2;;
esac
PKG=/ws/src/cpp_solver
SUFFIX="_${STRATEGY}_tsp${ONLY_TSP}_${MAP}"
RES=$PKG/results
mkdir -p $RES
# Faster-than-real-time copy of the world (Stage 'speedup'), written next to the original so bitmap paths resolve
WORLD=$PKG/world/$MAP/${MAP}_demo.world
sed "s/^interval_sim .*/&\nspeedup $SPEEDUP/" $PKG/world/$MAP/$MAP.world > $WORLD
echo "[demo] map=$MAP strategy=$STRATEGY only_use_tsp=$ONLY_TSP sim_budget=${SIM_SECONDS}s speedup=$SPEEDUP master_port=$PORT"

xvfb-run -a -s "-screen 0 1024x768x24" roslaunch -p $PORT $PKG/docker/demo.launch map_name:=$MAP/$MAP robot_position:="$POS" map_width:=$WIDTH \
    strategy:=$STRATEGY only_use_tsp:=$ONLY_TSP suffix:=$SUFFIX world_file:=$WORLD tsp_solver:=$TSP_SOLVER map_update_rate:=$(python3 -c "print(5.0/$SPEEDUP)") \
    > $RES/roslaunch$SUFFIX.log 2>&1 &
LPID=$!
trap 'kill -INT $LPID 2>/dev/null; sleep 5; kill -9 $LPID 2>/dev/null || true' EXIT

for i in $(seq 1 120); do
  rosservice list 2>/dev/null | grep -q /StartExploration && rosservice list 2>/dev/null | grep -q /path_plan_service && break
  sleep 1
done
rosservice list | grep -q /StartExploration && rosservice list | grep -q /path_plan_service || { echo "[demo] services not up"; tail -50 $RES/roslaunch$SUFFIX.log; echo "[demo] RESULT: FAIL"; exit 1; }
sleep 3
rosservice call /StartMapping
sleep 5
rosservice call /StartExploration
echo "[demo] exploration started"
python3 $PKG/docker/evaluate.py --map $MAP --robot-position "$POS" --sim-seconds $SIM_SECONDS \
    --suffix "$SUFFIX" --results $RES --launch-log $RES/roslaunch$SUFFIX.log
