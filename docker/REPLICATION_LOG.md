---
venue: IROS
year: 2024
repo: hku-mars__ROG-Map
url: https://github.com/hku-mars/ROG-Map
commit: df59c21
paper: "ROG-Map: An Efficient Robocentric Occupancy Grid Map for Large-scene and High-resolution LiDAR-based Motion Planning"
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/entrypoint.sh, docker/run_demo.sh, docker/planner_check.py, docker/marsim_check.py, docker/perf_summary.py, docker/launch/planner_demo.launch, docker/launch/marsim_demo.launch
base_image: osrf/ros:noetic-desktop-full
gpu_required: "no"
data: bundled (examples/rog_map_example/PCD/small_forest_002.pcd 2.28 M pts; MARSIM test_interface/pcd/random_map_8_1278.pcd)
demo: "headless A* and RRT* examples on the bundled forest map (3 queries each, paths checked against the raw cloud) + MARSIM closed loop (CPU OS-128 LiDAR sim, 160 m out-and-back flight through 50 m sliding local map) with map precision/sliding/frontier/ESDF checks and per-frame timing summary"
run_command: "docker build -t osrr/hku-mars__rog-map:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/hku-mars__rog-map:demo"
result: partial
result_detail: "A* 3/3 and RRT* 3/3 collision-free paths (clearance to raw cloud 0.13-0.50 m); MARSIM: 265 scans (~315k pts), occupied voxels 99.95% on ground truth, map slides with drone to +-44.8 m, inflation/frontier/ESDF produced; 146 ms/frame mean on 3 shared CPUs; paper benchmarks vs other maps not in repo, not reproduced; RayCaster infinite-loop bug found"
fixes: "none to upstream code; headless launch files (no RViz/keyboard, visualize_process_en false); ROSCONSOLE_STDOUT_LINE_BUFFERED for node logs; demo queries avoid grid-corner coordinates that hang RayCaster::step"
image_size: 5.14 GB
build_minutes: 2
work_minutes: 65
date: "2026-12-17"
---

## Summary

ROG-Map is a ROS 1 catkin library. It has a sliding robocentric occupancy grid, a counter-based
inflation map, frontiers and a sliding ESDF. It comes with A* and RRT* example nodes and a cut-down MARSIM
LiDAR simulator. A single Noetic image builds all packages, including MARSIM and its RViz plugins, on the
first try with no source changes. The headless demo runs the upstream examples. The A*
and RRT* nodes are queried as the README's RViz clicks would query them. The script checks every path against the raw
point cloud. Then MARSIM flies a drone 160 m through the corridor map while ROG-Map builds the
map from the simulated OS-128 scans. The script checks the map's precision against the ground truth, the map
sliding, and the inflation, frontier and ESDF outputs. It also summarises ROG-Map's own per-frame timing log.
The result is `partial`. The mechanisms of the paper are shown to work, but the paper's quantitative
evaluation was not reproduced: update-time and memory comparisons against other maps, and real-world
flights. The repository has no benchmark scripts for them.

I found one upstream bug. `RayCaster::step()` can loop forever when the end point lies on a cell
corner, and then the RRT* node hangs (see Steps).

## Repository

- `rog_map/` is the library: `SlidingMap` → `ProbMap` (raycasting, log-odds), `InfMap`/`CounterMap`,
  `ESDFMap` and `ROGMap` (API + ROS callbacks). It writes `log/rm_performance_log.csv` at run time.
- `examples/rog_map_example` holds the A*, RRT* and MARSIM example nodes, the yaml configs and `small_forest_002.pcd`.
- `examples/MARSIM` holds map_generator, perfect_drone_sim, local_sensing (CPU `pcl_render_node`, GPU
  `opengl_render_node`), quadrotor_msgs, test_interface, odom_visualization and rviz_plugins.
- The repository has no Dockerfile and no tests. The examples need RViz to set goals.

## Steps

1. I read the README, the CMakeLists and the example nodes. The CMakeLists use the relative include
   `../../../devel/include`, so the repo is copied to `/rog_ws/src/ROG-Map`.
2. I wrote the `Dockerfile` on `osrf/ros:noetic-desktop-full`. It adds the README's dependencies
   (`ros-noetic-rosfmt libglfw3-dev libglew-dev libdw-dev libeigen3-dev`) and the Eigen symlink, then runs
   `catkin_make -j3` (`MAKE_JOBS=3` build arg). The build succeeded on the first try: about 94 s of
   compilation and 90 warnings, mostly unused variables. The image runs as the non-root user `rog`. The
   `rog_map/log` directory is chowned to it so the timing CSVs can be written.
3. Headless A* and RRT* runs: `docker/launch/planner_demo.launch` uses the same node and yaml as upstream,
   without RViz and with `visualize_process_en:=false`. The built-in example query printed `Path found`.
   The node's ROS_INFO output only appeared once I set `ROSCONSOLE_STDOUT_LINE_BUFFERED=1`.
   `docker/planner_check.py` publishes start/goal pairs on `/goal` and captures the `nav_msgs/Path`. The
   publisher is created lazily, so the built-in query's path cannot be captured. The script then
   checks the endpoints, the length and the minimum clearance to the raw PCD, using a cell-bucketed
   nearest-point search.
   - I first passed the queries with argparse `nargs`, which failed on negative numbers. Switched to
     `--queries="a;b;c"`.
   - The A* query (-15,10)→(15,-10) returned "Failed in A star path searching !!! 0.1 seconds time
     limit exceeded". Click queries have a hard-coded 0.1 s budget, so I used shorter queries.
   - **RRT* hang:** the query (0,-15)→(5,15) left the node at 100 % CPU forever. gdb showed it inside
     `ROGMap::isLineFree` → `InfMap::isOccupiedInflate`, called from `isSegmentValid(x_new, goal)`.
     `RayCaster::step()` (`rog_map/include/utils/raycaster.cpp`) returns false only when the current
     cell index equals the end cell index exactly, and it has no step limit. When the end point is on a
     cell corner, the DDA can step past the end cell and never stops. A standalone test with the
     upstream raycaster at 0.2 m gave these counts of rays that never reached the end cell:
     89477/200000 rays to (5.0, 15.0, 1.0), 0/200000 to (5.03, 15.07, 1.0), and 0/200000 between random
     points. RViz clicks always give z = 1.0, so a click on a round x,y coordinate can trigger it.
     The demo uses non-round coordinates. Suggested fix: stop when the ray parameter goes past `t_max`,
     or cap the steps at |Δi|+|Δj|+|Δk|+1.
   - RRT* (-15.07,10.03)→(-3.11,-10.07) failed 3/3 times with "NOT CONNECTED TO GOAL after 10000 nodes"
     (the click budget is 0.1 s or 10000 nodes). Query (-9.93,-15.07)→… failed with "Start pos collide or out
     of bound". Both are legitimate planner results, so the demo uses other queries for RRT*.
4. MARSIM: `docker/launch/marsim_demo.launch` has the same nodes and parameters as
   `single_drone_os128.launch` (with `use_gpu_` false, so the CPU `pcl_render_node`) and
   `marsim_example.launch`, without RViz or the keyboard controller. `docker/marsim_check.py` publishes
   `quadrotor_msgs/PositionCommand` at 50 Hz along y 0→40→−40→0 m (4 m/s, z 1.5 m). The corridor map
   spans x ±7.5 m and y ±55 m. The script compares every published occupied voxel with the dilated
   ground-truth voxel set and tracks how the occupied region moves with the drone. My first sliding
   threshold (occupied cells beyond |y| 45 m) was too tight: the observed extent was ±44.5 m with a
   15 m sensing range. I set it to "beyond the initial ±25 m local map". That is the criterion
   for sliding, not a relaxed accuracy threshold.
5. `docker/perf_summary.py` summarises `rm_performance_log.csv`. `docker/run_demo.sh` chains the three stages
   and prints `[demo] RESULT: PASS|FAIL`. I rebuilt the image with the final files and ran the default CMD.

All runs used `--cpus=3`, `-e NVIDIA_VISIBLE_DEVICES=void` and make -j3. The host was shared, with a load
average of 8–10.

## Result

Final run (`docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_MASTER_URI=http://localhost:11353 osrr/hku-mars__rog-map:demo`):

```
[demo][astar node] [INFO] ...: Path found
[planner] astar query -12.730165,-8.932557:15.443455,0.365021: 142 waypoints, length 32.14 m (straight 29.67 m), min clearance to raw cloud 0.382 m, endpoints ok -> OK
[planner] astar query 0.13,-14.93:5.07,15.11: 151 waypoints, length 32.33 m (straight 30.44 m), min clearance to raw cloud 0.312 m, endpoints ok -> OK
[planner] astar query -15.07,10.03:-3.11,-10.07: 102 waypoints, length 25.42 m (straight 23.39 m), min clearance to raw cloud 0.352 m, endpoints ok -> OK
[planner] astar: 3/3 queries returned collision-free paths
[demo][rrt node] [INFO] ...: [RRT*]: first_path_use_time: 0.00814747, length: 46.684
[demo][rrt node] [INFO] ...: Path found
[planner] rrt query 21.449558,-4.462363:-9.333686,-3.851157: 21 waypoints, length 30.95 m (straight 30.79 m), min clearance to raw cloud >=0.50 m, endpoints ok -> OK
[planner] rrt query 0.13,-14.93:5.07,15.11: 23 waypoints, length 31.62 m (straight 30.44 m), min clearance to raw cloud 0.126 m, endpoints ok -> OK
[planner] rrt query 15.443455,0.365021:-12.730165,-8.932557: 20 waypoints, length 29.75 m (straight 29.67 m), min clearance to raw cloud 0.377 m, endpoints ok -> OK
[planner] rrt: 3/3 queries returned collision-free paths
[marsim] simulator: 265 LiDAR scans, 314559 pts/scan
[marsim] ROG-Map occ: 56 msgs, 205266 distinct occupied voxels seen, precision vs ground truth 0.9995 (3081306/3082876 voxel samples within 1 cell of a map point)
[marsim] inflated occ: 56 msgs (max 44978 voxels); frontier: 56 msgs (max 125730); esdf: 56 msgs (max 2500)
[marsim] sliding: occ y-range over run [-44.8, 44.5] m, max instantaneous span 30.0 m (local map 50 m), centre follows drone: True
[marsim] checks: scans=ok, occ_published=ok, precision=ok, inflation=ok, frontier=ok, esdf=ok, sliding=ok
[perf] 266 map updates; per-frame time [ms] mean/median/p95/max:
[perf]   Total         145.60  144.24  198.86  790.24
[perf]   Raycast        98.10   97.00  163.66  177.84
[perf]   Update_cache   24.69   10.30   81.84  179.51
[perf]   Inflation       0.39    0.17    0.40   49.21
[perf]   input points/frame 314726, raycast cache cells/frame 101224, inflation updates/frame 13549
[demo] "map may not work in real-time" warnings: 1
[demo] RESULT: PASS
```

The whole demo takes about 1 min 45 s. An earlier run gave 138.6 ms per frame (mean). The timings vary
with the host load.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/hku-mars__ROG-Map.git
cd hku-mars__ROG-Map
docker build -t rog-map .                      # ~2 min of compilation with MAKE_JOBS=3
docker run --rm --cpus=3 rog-map               # headless demo, ends with [demo] RESULT: PASS
# keep logs and timing CSVs (directory must be writable by uid 1000 in the container):
docker run --rm -v <out>:/out -e DEMO_OUT=/out rog-map
# interactive RViz examples (X11):
xhost +local:docker
docker run --rm -it -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix rog-map roslaunch rog_map_example astar_example.launch
```

On hosts where Docker's default runtime is `nvidia`, add `-e NVIDIA_VISIBLE_DEVICES=void`. On a
shared host, use `-e ROS_MASTER_URI=http://localhost:<port>` to pick another roscore port.

## Limitations / notes

- **Paper results not reproduced.** The paper evaluates the update time and memory of ROG-Map against
  other maps on large-scale LiDAR data, and reports real-world high-speed flights. The repository has
  no scripts or data for these, so only the mechanisms were checked, using the bundled examples and
  the simulator. The timing numbers above come from 3 CPUs of a loaded host, with about 315 k
  simulated points per scan. They are not comparable to the paper's tables.
- **RayCaster bug (upstream):** `RayCaster::step()` has no termination guard. A ray whose end point
  lies on a cell corner can loop forever, and `isLineFree` and the RRT* example then hang. This was
  reproduced with a standalone test (see Steps). It is a good candidate for an upstream issue or PR.
- The click query budgets are hard-coded: A* 0.1 s, RRT* 0.1 s or 10000 nodes. Some longer queries fail
  with "time limit exceeded" or "NOT CONNECTED TO GOAL", so the demo uses queries that fit the budget.
  The upstream yaml sets `visualize_process_en: true`, which removes the RRT* time limit.
- The GPU `opengl_render_node` was built but not run. The OS-128 launch uses the CPU renderer by default.
- ROG-Map writes its CSV logs into the source tree (`ROOT_DIR` is compiled in). The image chowns
  `rog_map/log` to the runtime user, and the demo copies the CSVs to `$DEMO_OUT`.
- The upstream `PositionCommand`-driven drone is idealised (perfect tracking), as the README states.

## Reviewer note (2026-12-17)

Partial is correct: the bundled A*/RRT* examples and the MARSIM simulation run and the map behaves as described (sliding beyond the initial ±25 m window, 99.95% of occupied cells on the ground-truth map, inflation/frontier/ESDF layers present), but the paper's update-time and memory comparisons with other maps and its real-world flights have no scripts or data in the repo, and the 146 ms/frame timing comes from a loaded shared host with 3 CPUs, so no paper number was compared. The demo's planner queries were chosen to fit the hard-coded 0.1 s / 10,000-node limits and to avoid cell-corner end points. Verified in the source: `RayCaster::step()` (rog_map/include/utils/raycaster.cpp:148-190) returns false only when the current index equals the end index exactly and has no step or distance limit (`t_max` is computed in setInput but not used in step), consistent with the infinite loop the agent reproduced in gdb.
