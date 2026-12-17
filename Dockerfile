# ROG-Map (IROS 2024) - robocentric occupancy grid map, A*/RRT* examples and the MARSIM simulator
# in one ROS 1 Noetic image.
#
# Build:
#   docker build -t rog-map .
#   docker build --build-arg MAKE_JOBS=8 -t rog-map .     # more parallel compile jobs
#
# Headless demo (default CMD, ~2 min, CPU only, ends with "[demo] RESULT: PASS|FAIL"):
#   1. A* example: loads examples/rog_map_example/PCD/small_forest_002.pcd into ROG-Map
#      and plans the example start->goal path on the inflation map.
#   2. RRT* example on the same forest map.
#   3. MARSIM closed loop: the CPU LiDAR simulator (OS-128 pattern) flies a drone through
#      test_interface/pcd/random_map_8_1278.pcd; ROG-Map consumes /cloud_registered +
#      /lidar_slam/odom with raycasting, inflation, frontier and ESDF updates and sliding;
#      per-frame timings from rog_map/log/rm_performance_log.csv are summarised.
#   docker run --rm rog-map
#   docker run --rm -v "$PWD/out:/out" -e DEMO_OUT=/out rog-map    # keep logs and CSVs
#
# Interactive examples with RViz (Linux host with X11):
#   xhost +local:docker
#   docker run --rm -it -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix rog-map \
#       roslaunch rog_map_example astar_example.launch
#
# Shell:
#   docker run --rm -it rog-map bash

FROM osrf/ros:noetic-desktop-full

ARG MAKE_JOBS=3
ENV DEBIAN_FRONTEND=noninteractive

# Build deps from the README (rosfmt, GLFW/GLEW for MARSIM, libdw for backward-cpp)
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential ros-noetic-rosfmt libglfw3-dev libglew-dev libdw-dev libeigen3-dev \
        python3-numpy \
    && rm -rf /var/lib/apt/lists/* \
    && ln -sf /usr/include/eigen3/Eigen /usr/include/Eigen

# The CMakeLists use relative includes "../../../devel/include", so the repo must live
# exactly at <ws>/src/ROG-Map.
COPY . /rog_ws/src/ROG-Map
WORKDIR /rog_ws

RUN . /opt/ros/noetic/setup.sh \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j"${MAKE_JOBS}" \
    && rm -rf build

RUN useradd -m -s /bin/bash rog \
    && chmod +x src/ROG-Map/docker/*.sh src/ROG-Map/docker/*.py \
    && chown -R rog:rog /rog_ws/src/ROG-Map/rog_map/log

USER rog
ENV ROS_HOME=/home/rog/.ros
ENTRYPOINT ["/rog_ws/src/ROG-Map/docker/entrypoint.sh"]
CMD ["/rog_ws/src/ROG-Map/docker/run_demo.sh"]
