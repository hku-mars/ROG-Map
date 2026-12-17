#!/usr/bin/env python3
"""Summarise ROG-Map's per-frame timing log (rog_map/log/rm_performance_log.csv).

Columns written by ProbMap::writeTimeConsumingToLog: Total, Raycast, Update_cache,
Inflation (seconds per frame) and PointCloudNumber, CacheNumber, InflationNumber.
Rows with zero input points (frames before the simulator starts) are skipped.
"""
import csv
import sys

import numpy as np


def main(path):
    with open(path) as f:
        rows = list(csv.reader(f, skipinitialspace=True))
    head, data = rows[0], [r for r in rows[1:] if len(r) == len(rows[0])]
    arr = np.array(data, dtype=float)
    arr = arr[arr[:, head.index("PointCloudNumber")] > 0]
    if len(arr) == 0:
        print("[perf] no frames logged")
        return 1
    ms = {k: arr[:, head.index(k)] * 1e3 for k in ("Total", "Raycast", "Update_cache", "Inflation")}
    print("[perf] %d map updates; per-frame time [ms] mean/median/p95/max:" % len(arr))
    for k, v in ms.items():
        print("[perf]   %-12s %7.2f %7.2f %7.2f %7.2f" % (k, v.mean(), np.median(v), np.percentile(v, 95), v.max()))
    print("[perf]   input points/frame %.0f, raycast cache cells/frame %.0f, inflation updates/frame %.0f"
          % tuple(arr[:, head.index(k)].mean() for k in ("PointCloudNumber", "CacheNumber", "InflationNumber")))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1]))
