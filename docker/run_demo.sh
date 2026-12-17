#!/bin/bash
# Headless ROG-Map demo: A* and RRT* examples on the bundled forest map, then a MARSIM
# closed loop with map sliding. Ends with "[demo] RESULT: PASS" or "[demo] RESULT: FAIL".
# Outputs (logs, CSVs) go to $DEMO_OUT (default: a fresh temporary directory).
set -u
WS=/rog_ws/src/ROG-Map
D=$WS/docker
OUT=${DEMO_OUT:-$(mktemp -d)}
mkdir -p "$OUT"
export ROS_MASTER_URI=${ROS_MASTER_URI:-http://localhost:11311}
export ROSCONSOLE_STDOUT_LINE_BUFFERED=1
FOREST=$WS/examples/rog_map_example/PCD/small_forest_002.pcd
CORRIDOR=$WS/examples/MARSIM/test_interface/pcd/random_map_8_1278.pcd
# Click-style queries (/goal, z fixed to 1.0 by the node). Coordinates avoid exact multiples
# of the 0.2 m inflation resolution: see the RayCaster note in docker/REPLICATION_LOG.md.
ASTAR_Q="-12.730165,-8.932557:15.443455,0.365021;0.13,-14.93:5.07,15.11;-15.07,10.03:-3.11,-10.07"
RRT_Q="21.449558,-4.462363:-9.333686,-3.851157;0.13,-14.93:5.07,15.11;15.443455,0.365021:-12.730165,-8.932557"
status=0

roscore -p "${ROS_MASTER_URI##*:}" > "$OUT/roscore.log" 2>&1 &
ROSCORE=$!
for _ in $(seq 50); do rostopic list > /dev/null 2>&1 && break; sleep 0.2; done

run_planner() {  # $1 = astar|rrt, $2 = queries
    echo "[demo] === $1 example on small_forest_002.pcd ==="
    roslaunch "$D/launch/planner_demo.launch" planner:="$1" > "$OUT/$1_node.log" 2>&1 &
    local pid=$!
    for _ in $(seq 120); do grep -q "Path found\|Path not found\|NOT CONNECTED" "$OUT/$1_node.log" && break; sleep 0.5; done
    sed 's/\x1b\[[0-9;]*m//g' "$OUT/$1_node.log" | grep -E "Load pcd|Time consume|first_path_use_time|Path found|Path not found|NOT CONNECTED" | sed "s/^/[demo][$1 node] /"
    grep -q "^\S*\[INFO\].*: Path found" <(sed 's/\x1b\[[0-9;]*m//g' "$OUT/$1_node.log") || { echo "[demo] $1 built-in example query failed"; status=1; }
    timeout 120 python3 "$D/planner_check.py" --planner "$1" --pcd "$FOREST" --queries="$2" || status=1
    kill -INT "$pid"; wait "$pid" 2>/dev/null
}

run_planner astar "$ASTAR_Q"
run_planner rrt "$RRT_Q"

echo "[demo] === MARSIM closed loop (CPU OS-128 simulator + ROG-Map with sliding, inflation, frontier, ESDF) ==="
roslaunch "$D/launch/marsim_demo.launch" > "$OUT/marsim_node.log" 2>&1 &
MPID=$!
timeout 240 python3 "$D/marsim_check.py" --map-pcd "$CORRIDOR" || status=1
kill -INT "$MPID"; wait "$MPID" 2>/dev/null
cp "$WS/rog_map/log/rm_performance_log.csv" "$WS/rog_map/log/rm_info_log.csv" "$OUT/" 2>/dev/null
python3 "$D/perf_summary.py" "$OUT/rm_performance_log.csv" || status=1
grep -c "Unfinished frame cnt" "$OUT/marsim_node.log" | sed 's/^/[demo] "map may not work in real-time" warnings: /'

kill -INT "$ROSCORE"; wait "$ROSCORE" 2>/dev/null
echo "[demo] logs and CSVs in $OUT"
if [ "$status" -eq 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit "$status"
