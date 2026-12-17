#!/usr/bin/env python3
"""Query a running ROG-Map A*/RRT* example node via /goal and check the returned paths.

The example node plans between every pair of PoseStamped messages on /goal
(z is fixed to 1.0 by the node). For each query this script waits for the
nav_msgs/Path on the planner's result topic, then checks it against the raw
point cloud the map was built from: path endpoints, length and the minimum
clearance between the path and the closest obstacle point.
Prints one "[planner] ..." line per query and a final summary line; exit 0 if
all queries produced a collision-free path.
"""
import argparse
import sys
import threading

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path


def load_pcd_xyz(path):
    """Read x, y, z from an ASCII or binary (uncompressed) PCD file."""
    header = {}
    with open(path, "rb") as f:
        while True:
            line = f.readline().decode("ascii", "replace").strip()
            if not line or line.startswith("#"):
                continue
            key, *vals = line.split()
            header[key] = vals
            if key == "DATA":
                break
        body = f.read()
    fields = header["FIELDS"]
    sizes = [int(s) for s in header["SIZE"]]
    counts = [int(c) for c in header.get("COUNT", ["1"] * len(fields))]
    n = int(header["POINTS"][0])
    if header["DATA"][0] == "ascii":
        arr = np.loadtxt(body.decode().splitlines(), dtype=np.float64, ndmin=2)
        cols = [sum(counts[:fields.index(k)]) for k in ("x", "y", "z")]
        return arr[:, cols]
    if header["DATA"][0] != "binary":
        raise ValueError("unsupported PCD DATA type %s" % header["DATA"][0])
    stride = sum(s * c for s, c in zip(sizes, counts))
    raw = np.frombuffer(body[: n * stride], dtype=np.uint8).reshape(n, stride)
    out = []
    for k in ("x", "y", "z"):
        i = fields.index(k)
        off = sum(s * c for s, c in zip(sizes[:i], counts[:i]))
        out.append(raw[:, off:off + 4].copy().view(np.float32).ravel())
    return np.stack(out, axis=1).astype(np.float64)


class ObstacleGrid:
    """Points bucketed into cubic cells for fast nearest-obstacle queries."""

    def __init__(self, points, cell=0.5):
        self.cell = cell
        keys = np.floor(points / cell).astype(np.int64)
        self.origin = keys.min(axis=0)
        keys -= self.origin
        self.dims = keys.max(axis=0) + 1
        lin = (keys[:, 0] * self.dims[1] + keys[:, 1]) * self.dims[2] + keys[:, 2]
        order = np.argsort(lin, kind="stable")
        self.lin = lin[order]
        self.points = points[order]

    def nearest(self, p):
        """Distance from p to the closest point in the 3x3x3 cells around it (inf if none)."""
        c = np.floor(p / self.cell).astype(np.int64) - self.origin
        best = np.inf
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for dz in (-1, 0, 1):
                    k = c + (dx, dy, dz)
                    if np.any(k < 0) or np.any(k >= self.dims):
                        continue
                    key = (k[0] * self.dims[1] + k[1]) * self.dims[2] + k[2]
                    lo = np.searchsorted(self.lin, key, "left")
                    hi = np.searchsorted(self.lin, key, "right")
                    if hi > lo:
                        best = min(best, float(np.linalg.norm(self.points[lo:hi] - p, axis=1).min()))
        return best


def min_clearance(grid, path_xyz):
    """Smallest distance (capped at the grid cell size) from the densified path to an obstacle."""
    best = np.inf
    for a, b in zip(path_xyz[:-1], path_xyz[1:]):
        k = max(1, int(np.ceil(np.linalg.norm(b - a) / 0.05)))
        for t in np.linspace(0, 1, k + 1):
            best = min(best, grid.nearest(a + t * (b - a)))
    return min(best, grid.cell)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--planner", choices=["astar", "rrt"], required=True)
    ap.add_argument("--pcd", required=True)
    ap.add_argument("--queries", required=True,
                    help="start/goal pairs 'sx,sy:gx,gy;sx,sy:gx,gy;...' (pass as --queries=...)")
    ap.add_argument("--min-clearance", type=float, default=0.1)
    ap.add_argument("--timeout", type=float, default=30.0)
    args = ap.parse_args()

    rospy.init_node("planner_check", anonymous=True)
    topic = "/rm_node/astar_final_path" if args.planner == "astar" else "/rm_node/rrt_path"
    lock = threading.Condition()
    latest = {"msg": None}

    def on_path(msg):
        with lock:
            latest["msg"] = msg
            lock.notify_all()

    rospy.Subscriber(topic, Path, on_path, queue_size=5)
    goal_pub = rospy.Publisher("/goal", PoseStamped, queue_size=10)
    pts = load_pcd_xyz(args.pcd)
    grid = ObstacleGrid(pts[np.isfinite(pts).all(axis=1)])
    rospy.loginfo("loaded %d obstacle points from %s", len(pts), args.pcd)
    deadline = rospy.Time.now() + rospy.Duration(args.timeout)
    while goal_pub.get_num_connections() == 0 and rospy.Time.now() < deadline:
        rospy.sleep(0.1)
    rospy.sleep(1.0)  # let the result-topic subscription connect

    queries = [q for q in args.queries.split(";") if q]
    ok_count = 0
    for q in queries:
        s, g = [np.array([float(v) for v in p.split(",")] + [1.0]) for p in q.split(":")]
        with lock:
            latest["msg"] = None
        for p in (s, g):
            m = PoseStamped()
            m.header.frame_id = "world"
            m.header.stamp = rospy.Time.now()
            m.pose.position.x, m.pose.position.y = p[0], p[1]
            m.pose.orientation.w = 1.0
            goal_pub.publish(m)
            rospy.sleep(0.3)
        t0 = rospy.Time.now()
        with lock:
            while latest["msg"] is None and (rospy.Time.now() - t0).to_sec() < args.timeout:
                lock.wait(0.2)
            msg = latest["msg"]
        if msg is None or len(msg.poses) < 2:
            print("[planner] %s query %s: NO PATH" % (args.planner, q), flush=True)
            continue
        xyz = np.array([[p.pose.position.x, p.pose.position.y, p.pose.position.z] for p in msg.poses])
        length = float(np.linalg.norm(np.diff(xyz, axis=0), axis=1).sum())
        straight = float(np.linalg.norm(g - s))
        end_err = max(np.linalg.norm(xyz[0] - s), np.linalg.norm(xyz[-1] - g),
                      np.linalg.norm(xyz[-1] - s), np.linalg.norm(xyz[0] - g))
        end_ok = min(np.linalg.norm(xyz[0] - s) + np.linalg.norm(xyz[-1] - g),
                     np.linalg.norm(xyz[0] - g) + np.linalg.norm(xyz[-1] - s)) < 0.6
        clear = min_clearance(grid, xyz)
        good = end_ok and clear >= args.min_clearance
        ok_count += int(good)
        print("[planner] %s query %s: %d waypoints, length %.2f m (straight %.2f m), "
              "min clearance to raw cloud %s m, endpoints %s -> %s"
              % (args.planner, q, len(xyz), length, straight,
                 ">=%.2f" % clear if clear >= grid.cell else "%.3f" % clear,
                 "ok" if end_ok else "off(%.2f)" % end_err, "OK" if good else "BAD"), flush=True)
    print("[planner] %s: %d/%d queries returned collision-free paths"
          % (args.planner, ok_count, len(queries)), flush=True)
    return 0 if ok_count == len(queries) else 1


if __name__ == "__main__":
    sys.exit(main())
