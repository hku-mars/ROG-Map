#!/usr/bin/env python3
"""Fly the MARSIM drone through the corridor map and check what ROG-Map builds.

Publishes quadrotor_msgs/PositionCommand on /planning/pos_cmd along a straight
out-and-back route (default y: 0 -> +40 -> -40 -> 0 m at z = 1.5 m), longer than the
50 m local map so the robocentric map must slide. Meanwhile it listens to:
  /cloud_registered          simulated OS-128 scans (input of ROG-Map)
  /rm_node/rog_map/occ       occupied voxels published by ROG-Map
  /rm_node/rog_map/inf_occ   inflated occupied voxels
  /rm_node/rog_map/frontier  frontier voxels
  /rm_node/rog_map/esdf      ESDF slice
and checks that (a) the occupied voxels lie on the ground-truth map (precision),
(b) the occupied region follows the drone (map sliding), (c) frontier and ESDF are
produced. Prints "[marsim] ..." lines; exit 0 when all checks pass.
"""
import argparse
import sys
import threading

import numpy as np
import rospy
import sensor_msgs.point_cloud2 as pc2
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand
from sensor_msgs.msg import PointCloud2

RES = 0.1


def voxel_keys(xyz, res=RES):
    return np.floor(xyz / res).astype(np.int64)


def pack(keys):
    k = keys + (1 << 20)
    return (k[:, 0] << 42) | (k[:, 1] << 21) | k[:, 2]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map-pcd", required=True)
    ap.add_argument("--route-y", default="0,40,-40,0")
    ap.add_argument("--z", type=float, default=1.5)
    ap.add_argument("--speed", type=float, default=4.0)
    ap.add_argument("--min-precision", type=float, default=0.95)
    args = ap.parse_args()

    rospy.init_node("marsim_check")
    lock = threading.Lock()
    st = {"odom": None, "scans": 0, "scan_pts": 0, "occ_msgs": 0, "inf_msgs": 0,
          "fr_msgs": 0, "esdf_msgs": 0, "occ_pts": 0, "occ_hit": 0,
          "max_fr": 0, "max_esdf": 0, "max_inf": 0, "slide": []}
    occ_seen = set()

    raw = np.loadtxt(args.map_pcd, skiprows=11)
    raw = raw[np.isfinite(raw).all(axis=1)]
    # ground-truth voxels dilated by one cell (voxel centres vs. raw points)
    base = voxel_keys(raw)
    offs = np.array([[i, j, k] for i in (-1, 0, 1) for j in (-1, 0, 1) for k in (-1, 0, 1)])
    gt = set(pack((base[:, None, :] + offs[None]).reshape(-1, 3)).tolist())
    rospy.loginfo("ground truth: %d points, %d dilated voxels", len(raw), len(gt))

    def on_odom(m):
        p = m.pose.pose.position
        with lock:
            st["odom"] = np.array([p.x, p.y, p.z])

    def on_scan(m):
        with lock:
            st["scans"] += 1
            st["scan_pts"] += m.width * m.height

    def read_xyz(m):
        return np.array(list(pc2.read_points(m, field_names=("x", "y", "z"), skip_nans=True)),
                        dtype=np.float64).reshape(-1, 3)

    def on_occ(m):
        xyz = read_xyz(m)
        with lock:
            st["occ_msgs"] += 1
            od = st["odom"]
        if len(xyz) == 0:
            return
        keys = pack(voxel_keys(xyz)).tolist()
        hit = sum(1 for k in keys if k in gt)
        with lock:
            st["occ_pts"] += len(keys)
            st["occ_hit"] += hit
            occ_seen.update(keys)
            if od is not None:
                st["slide"].append((od[1], xyz[:, 1].min(), xyz[:, 1].max()))

    def counter(name, maxname):
        def cb(m):
            with lock:
                st[name] += 1
                st[maxname] = max(st[maxname], m.width * m.height)
        return cb

    rospy.Subscriber("/lidar_slam/odom", Odometry, on_odom, queue_size=1)
    rospy.Subscriber("/cloud_registered", PointCloud2, on_scan, queue_size=1)
    rospy.Subscriber("/rm_node/rog_map/occ", PointCloud2, on_occ, queue_size=1, buff_size=1 << 26)
    rospy.Subscriber("/rm_node/rog_map/inf_occ", PointCloud2, counter("inf_msgs", "max_inf"),
                     queue_size=1, buff_size=1 << 26)
    rospy.Subscriber("/rm_node/rog_map/frontier", PointCloud2, counter("fr_msgs", "max_fr"),
                     queue_size=1, buff_size=1 << 26)
    rospy.Subscriber("/rm_node/rog_map/esdf", PointCloud2, counter("esdf_msgs", "max_esdf"),
                     queue_size=1, buff_size=1 << 26)
    pub = rospy.Publisher("/planning/pos_cmd", PositionCommand, queue_size=10)

    t0 = rospy.Time.now()
    while not rospy.is_shutdown() and (st["odom"] is None or st["scans"] < 5):
        if (rospy.Time.now() - t0).to_sec() > 60:
            print("[marsim] no odometry / scans from the simulator", flush=True)
            return 1
        rospy.sleep(0.2)
    rospy.sleep(2.0)

    ys = [float(v) for v in args.route_y.split(",")]
    rate = rospy.Rate(50)
    seq = 0
    for y0, y1 in zip(ys[:-1], ys[1:]):
        n = max(1, int(abs(y1 - y0) / args.speed * 50))
        v = np.sign(y1 - y0) * args.speed
        for i in range(n + 1):
            cmd = PositionCommand()
            cmd.header.stamp = rospy.Time.now()
            cmd.header.frame_id = "world"
            cmd.position.x, cmd.position.y, cmd.position.z = 0.0, y0 + (y1 - y0) * i / n, args.z
            cmd.velocity.y = v if i < n else 0.0
            cmd.yaw = np.pi / 2 if v > 0 else -np.pi / 2
            cmd.trajectory_id = 1
            cmd.trajectory_flag = PositionCommand.TRAJECTORY_STATUS_READY
            seq += 1
            pub.publish(cmd)
            rate.sleep()
        with lock:
            od = st["odom"]
        print("[marsim] reached waypoint y=%.1f (odom %.2f, %.2f, %.2f), scans so far %d"
              % (y1, od[0], od[1], od[2], st["scans"]), flush=True)
    rospy.sleep(2.0)

    with lock:
        s = dict(st)
        n_seen = len(occ_seen)
    prec = s["occ_hit"] / max(1, s["occ_pts"])
    slide = np.array(s["slide"]) if s["slide"] else np.zeros((0, 3))
    # sliding: the occupied cloud must always stay within the 50 m local map around the drone,
    # and must reach beyond the initial +-25 m local map at both ends of the route
    span_ok = len(slide) > 0 and bool(np.all(slide[:, 2] - slide[:, 1] <= 51.0))
    reach_ok = len(slide) > 0 and slide[:, 2].max() > 30 and slide[:, 1].min() < -30
    far = slide[np.abs(slide[:, 0]) > 30] if len(slide) else slide
    follow_ok = len(far) > 0 and bool(np.all(np.abs((far[:, 1] + far[:, 2]) / 2 - far[:, 0]) < 25))
    print("[marsim] simulator: %d LiDAR scans, %.0f pts/scan" %
          (s["scans"], s["scan_pts"] / max(1, s["scans"])), flush=True)
    print("[marsim] ROG-Map occ: %d msgs, %d distinct occupied voxels seen, precision vs ground truth "
          "%.4f (%d/%d voxel samples within 1 cell of a map point)"
          % (s["occ_msgs"], n_seen, prec, s["occ_hit"], s["occ_pts"]), flush=True)
    print("[marsim] inflated occ: %d msgs (max %d voxels); frontier: %d msgs (max %d); esdf: %d msgs (max %d)"
          % (s["inf_msgs"], s["max_inf"], s["fr_msgs"], s["max_fr"], s["esdf_msgs"], s["max_esdf"]), flush=True)
    if len(slide):
        print("[marsim] sliding: occ y-range over run [%.1f, %.1f] m, max instantaneous span %.1f m "
              "(local map 50 m), centre follows drone: %s"
              % (slide[:, 1].min(), slide[:, 2].max(), (slide[:, 2] - slide[:, 1]).max(), follow_ok), flush=True)
    checks = {
        "scans": s["scans"] > 50,
        "occ_published": s["occ_msgs"] > 10 and n_seen > 1000,
        "precision": prec >= args.min_precision,
        "inflation": s["max_inf"] > 0,
        "frontier": s["max_fr"] > 0,
        "esdf": s["max_esdf"] > 0,
        "sliding": span_ok and reach_ok and follow_ok,
    }
    print("[marsim] checks: " + ", ".join("%s=%s" % (k, "ok" if v else "FAIL") for k, v in checks.items()),
          flush=True)
    return 0 if all(checks.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
