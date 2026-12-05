# Graph-Based SLAM-Aware Exploration (RA-L 2024) -- ROS 1 Noetic, Stage simulator, headless.
#
# Build:   docker build --network=host -t osrr/bairuofei__graph-based_slam-aware_exploration:demo .
#
# Run the headless demo (map3 = paper Env. 1, SLAM-aware planner, until exploration finishes or 1800 s sim time;
#          ~12 min wall at speedup 2; prints metrics + RESULT line):
#          docker run --rm --name osrr_slamaware -e ROS_MASTER_URI=http://localhost:11455 \
#              osrr/bairuofei__graph-based_slam-aware_exploration:demo
# Options (env vars): STRATEGY=MyPlanner|NearestFrontierPlanner  ONLY_TSP=false|true
#                     SIM_SECONDS=1800  SPEEDUP=2  MAP=map3  (map3|map4|map7|map8)
#          e.g. frontier baseline: -e STRATEGY=NearestFrontierPlanner
# Results (trajectories, g2o pose graph, metrics.json) in /ws/src/cpp_solver/results
# (mount -v $PWD/out:/ws/src/cpp_solver/results to keep them).
FROM ros:noetic-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive PIP_NO_CACHE_DIR=1
RUN apt-get update && apt-get install -y --no-install-recommends \
        git curl ca-certificates build-essential python3-pip \
        libeigen3-dev libsuitesparse-dev libtbb-dev \
        python3-networkx python3-scipy python3-matplotlib python3-numpy python3-yaml python3-pil \
        ros-noetic-stage-ros ros-noetic-map-server ros-noetic-costmap-2d ros-noetic-p2os-urdf \
        ros-noetic-robot-state-publisher ros-noetic-xacro ros-noetic-tf ros-noetic-tf2-ros \
        ros-noetic-actionlib ros-noetic-pluginlib ros-noetic-std-srvs ros-noetic-visualization-msgs \
        ros-noetic-nav-msgs ros-noetic-sensor-msgs ros-noetic-message-generation ros-noetic-message-runtime \
    && rm -rf /var/lib/apt/lists/*

# TSP solvers: tsp_solver2 (greedy) and pyconcorde subprocess API (branch used by the authors,
# `from concorde import Problem, run_concorde`) + the Concorde executable from Waterloo.
RUN pip3 install "tsp_solver2==0.4.1" "tsplib95==0.7.1" "importlib_resources<6" \
    && pip3 install "git+https://github.com/jvkersch/pyconcorde@393a235a127dc4e887e77f1c2e7c5bd5cd28369c" \
    && curl -fsSL https://www.math.uwaterloo.ca/tsp/concorde/downloads/codes/linux24/concorde.gz | gunzip > /usr/local/bin/concorde \
    && chmod +x /usr/local/bin/concorde

# (nav2d_karto includes cpp_solver/PoseGraph.h without a build dependency on it: generate the messages first)
# catkin workspace: authors' navigation_2d fork (Karto SLAM publishing the pose graph) + this repo as cpp_solver
WORKDIR /ws/src
# Patch (dependency only): the Karto mapper publishes the pose graph (slam_pose_graph) only from the scan callback
# when map_update_rate wall-seconds passed since the last sendMap(); the navigator's frequent getMap() calls also run
# sendMap() and keep resetting that timer, so path_planner almost never receives the pose graph. Publish the pose
# graph from sendMap() itself instead (every time the map is sent).
RUN git clone https://github.com/bairuofei/navigation_2d.git && cd navigation_2d && git checkout 96b3e1f \
    && f=nav2d_karto/src/MultiMapper.cpp \
    && sed -i 's|^\(\s*\)publishPoseGraph();  // Publish vertices and edges of pose graph.|\1// publishPoseGraph(); moved into sendMap() (OSRR docker patch)|' $f \
    && sed -i 's|^\(\s*\)mLastMapUpdate = ros::WallTime::now();|&\n\1publishPoseGraph();  // OSRR docker patch|' $f \
    && grep -n "OSRR docker patch" $f
COPY CMakeLists.txt package.xml exploration.xml /ws/src/cpp_solver/
COPY cmake_modules /ws/src/cpp_solver/cmake_modules
COPY config /ws/src/cpp_solver/config
COPY launch /ws/src/cpp_solver/launch
COPY msg /ws/src/cpp_solver/msg
COPY param /ws/src/cpp_solver/param
COPY scripts /ws/src/cpp_solver/scripts
COPY src /ws/src/cpp_solver/src
COPY srv /ws/src/cpp_solver/srv
COPY world /ws/src/cpp_solver/world
RUN mkdir -p /ws/src/cpp_solver/results \
        /home/ruofei/code/cpp/catkin_cpp_ws/src/cpp_solver/scripts \
    && . /opt/ros/noetic/setup.sh && cd /ws \
    && catkin_make -j4 -DCMAKE_BUILD_TYPE=Release cpp_solver_generate_messages_cpp \
    && catkin_make -j4 -DCMAKE_BUILD_TYPE=Release

# Stage only honours the world's "speedup" with its GUI: run it under Xvfb (software rendering, no display needed)
RUN apt-get update && apt-get install -y --no-install-recommends xvfb xauth \
    && rm -rf /var/lib/apt/lists/*
COPY docker /ws/src/cpp_solver/docker
# Xvfb sets DISPLAY, so matplotlib would pick TkAgg (no tkinter installed): force Agg
ENV ROS_MASTER_URI=http://localhost:11455 MPLBACKEND=Agg
WORKDIR /ws
CMD ["bash", "/ws/src/cpp_solver/docker/run_demo.bash"]
