#!/usr/bin/env python
"""Compare the saved MMPF and RRT runs (run.json, samples.csv) of a results directory.

A run that did not end by itself counts with its time limit and the distance driven until then.
Efficiency gain = mean RRT time / mean MMPF time; travel saved = 1 - mean MMPF distance / mean RRT distance.
"""
from __future__ import print_function

import glob
import json
import os
import sys


def mean(values):
    return sum(values) / float(len(values))


def deviation(values):
    centre = mean(values)
    return (sum((v - centre) ** 2 for v in values) / max(1.0, len(values) - 1.0)) ** 0.5


def time_to_area(folder, area):
    """Simulated time at which the free known area first reaches `area` (None if never)."""
    with open(os.path.join(folder, "samples.csv")) as handle:
        next(handle)
        for line in handle:
            row = [float(v) for v in line.split(",")]
            if row[6] >= area:
                return row[0]
    return None


def main():
    runs = {}
    for path in sorted(glob.glob(os.path.join(sys.argv[1], "*", "run.json"))):
        with open(path) as handle:
            run = json.load(handle)
        run["folder"] = os.path.dirname(path)
        runs.setdefault((run["env"], run["method"]), []).append(run)
        if "error" in run:
            print("run error:", path, run["error"])
    print("env    method tag  end   time[s] dist[m] free[m2]  RTF   code time/length")
    for key in sorted(runs):
        for run in runs[key]:
            if "time_s" in run:
                print("{:6} {:6} {:4} {:5} {:7.1f} {:7.1f} {:8.1f} {:5.2f}   {} / {}".format(
                    run["env"], run["method"], run["tag"], str(run["finished"]), run["time_s"], run["distance_m"],
                    run["free_m2"], run["rtf"], run["upstream_time_s"], run["upstream_length_m"]))
    for env in ("small", "large"):
        pair = [[r for r in runs.get((env, m), []) if "time_s" in r] for m in ("mmpf", "rrt")]
        if not all(pair):
            continue
        stats = []
        for name, group in zip(("mmpf", "rrt"), pair):
            times = [r["time_s"] if r["finished"] else r["limit_s"] for r in group]
            dists = [r["distance_m"] for r in group]
            stats.append((mean(times), mean(dists)))
            print("{} {}: n={} finished={} time {:.1f} +- {:.1f} s, distance {:.1f} +- {:.1f} m, free {:.1f} m2".format(
                env, name, len(group), sum(r["finished"] for r in group), mean(times), deviation(times),
                mean(dists), deviation(dists), mean([r["free_m2"] for r in group])))
        print("{}: efficiency gain {:.2f} x, travel saved {:.1f} %".format(
            env, stats[1][0] / stats[0][0], 100 * (1 - stats[0][1] / stats[1][1])))
        final = min(r["free_m2"] for group in pair for r in group)
        for share in (0.9, 0.95):
            row = []
            for group in pair:
                reached = [time_to_area(r["folder"], share * final) for r in group]
                row.append(" ".join("-" if t is None else "{:.0f}".format(t) for t in reached))
            print("  time to {:.0f} m2 free ({:.0f} % of the smallest final map): mmpf {} | rrt {}".format(
                share * final, 100 * share, *row))


if __name__ == "__main__":
    main()
