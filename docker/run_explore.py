#!/usr/bin/env python
"""One headless single-robot exploration run: simulator + SLAM + explorer, start click, recording.

Writes run.json, samples.csv (time, true pose, known area), final_map.npz and the node logs.
"""
from __future__ import print_function

import argparse
import json
import math
import os
import re
import signal
import subprocess
import tempfile
import threading
import time

import numpy as np
import rosgraph
import rospy
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import OccupancyGrid, Odometry

REACHABLE_M2 = {"small": 267.5, "large": 566.0}  # computed from the authors' world files
HERE = os.path.dirname(os.path.abspath(__file__))


class Recorder(object):
    """Path length from the simulator odometry (ground truth) and known area of the explorer's map."""

    def __init__(self):
        self.lock = threading.Lock()
        self.pose = None
        self.last = None
        self.path = 0.0
        self.grid = None
        self.free = 0
        self.occupied = 0
        self.costmap = False
        rospy.Subscriber("/robot1/odom", Odometry, self.on_odom, queue_size=50)
        rospy.Subscriber("/robot1/map", OccupancyGrid, self.on_map, queue_size=1)
        rospy.Subscriber("/robot1/move_base/global_costmap/costmap", OccupancyGrid, self.on_costmap, queue_size=1)

    def on_odom(self, msg):
        point = msg.pose.pose.position
        quat = msg.pose.pose.orientation
        with self.lock:
            self.pose = (point.x, point.y, 2 * math.atan2(quat.z, quat.w))
            if self.last is None:
                self.last = (point.x, point.y)
            step = math.hypot(point.x - self.last[0], point.y - self.last[1])
            if step >= 0.01:  # accumulate in steps of 1 cm, so that jitter at rest does not count
                self.path += step
                self.last = (point.x, point.y)

    def on_map(self, msg):
        data = np.array(msg.data, dtype=np.int8)
        cell = msg.info.resolution ** 2
        with self.lock:
            self.grid = (data.reshape(msg.info.height, msg.info.width), msg.info)
            self.free = int((data == 0).sum()) * cell
            self.occupied = int((data == 100).sum()) * cell

    def on_costmap(self, _msg):
        self.costmap = True


def stop(proc):
    if proc is not None and proc.poll() is None:
        os.killpg(proc.pid, signal.SIGINT)
        deadline = time.time() + 30
        while proc.poll() is None and time.time() < deadline:
            time.sleep(0.5)
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGKILL)


def launch(name, args, log):
    return subprocess.Popen(["roslaunch", os.path.join(HERE, name)] + args, stdout=log,
                            stderr=subprocess.STDOUT, preexec_fn=os.setsid)


def wait_for(condition, seconds, what):
    deadline = time.time() + seconds
    while not condition():
        if time.time() > deadline:
            raise RuntimeError("timeout waiting for " + what)
        time.sleep(0.2)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--env", choices=["small", "large"], default="small")
    parser.add_argument("--method", choices=["mmpf", "rrt"], default="mmpf")
    parser.add_argument("--tag", default="run")
    parser.add_argument("--limit", type=float, default=1500.0, help="simulated seconds after the start click")
    parser.add_argument("--settle", type=float, default=10.0, help="simulated seconds before the start click")
    args = parser.parse_args()

    base = os.environ.get("SMMR_OUT") or tempfile.mkdtemp(prefix="smmr_")
    out = os.path.join(base, "{}_{}_{}".format(args.env, args.method, args.tag))
    os.makedirs(out)
    os.environ.setdefault("ROS_LOG_DIR", os.path.join(out, "ros_logs"))
    result = {"env": args.env, "method": args.method, "tag": args.tag, "limit_s": args.limit, "finished": False}
    stack = explorer = samples = None
    stack_log = open(os.path.join(out, "stack.log"), "w")
    explorer_path = os.path.join(out, "explorer.log")
    explorer_log = open(explorer_path, "w")
    try:
        stack = launch("single_robot_headless.launch", ["env:=" + args.env], stack_log)
        wait_for(rosgraph.is_master_online, 60, "the ROS master")
        wait_for(lambda: rospy.has_param("/use_sim_time") if rosgraph.is_master_online() else False, 60, "sim time")
        rospy.init_node("smmr_recorder", disable_signals=True)
        rec = Recorder()
        click = rospy.Publisher("/clicked_point", PointStamped, queue_size=1)
        wait_for(lambda: rec.grid is not None and rec.costmap and rec.pose is not None, 180, "map and costmap")
        explorer = launch("explorer_headless.launch", ["method:=" + args.method, "out:=" + out], explorer_log)
        wait_for(lambda: "wait to start" in open(explorer_path).read(), 120, "the explorer")
        settle_end = rospy.get_time() + args.settle
        wait_for(lambda: rospy.get_time() >= settle_end, 600, "the settling time")

        start_sim, start_wall, start_path = rospy.get_time(), time.time(), rec.path
        click.publish(PointStamped())
        samples = open(os.path.join(out, "samples.csv"), "w")
        samples.write("sim_s,wall_s,x,y,yaw,path_m,free_m2,occupied_m2\n")
        next_sample = start_sim
        while True:
            sim = rospy.get_time() - start_sim
            wall = time.time() - start_wall
            ended = explorer.poll() is not None or "exploration trajectory length" in open(explorer_path).read()
            if ended or sim >= args.limit or wall > 4 * args.limit or stack.poll() is not None:
                break
            if rospy.get_time() >= next_sample:
                next_sample += 1.0
                with rec.lock:
                    samples.write("{:.2f},{:.2f},{:.3f},{:.3f},{:.3f},{:.3f},{:.3f},{:.3f}\n".format(
                        sim, wall, rec.pose[0], rec.pose[1], rec.pose[2], rec.path - start_path,
                        rec.free, rec.occupied))
                samples.flush()
            time.sleep(0.05)
        text = open(explorer_path).read()
        reported = re.search(r"exploration_time is:\s*(\S+) seconds", text)
        length = re.search(r"exploration trajectory length = (\S+) meters", text)
        with rec.lock:
            grid, info = rec.grid
            np.savez_compressed(os.path.join(out, "final_map.npz"), grid=grid, resolution=info.resolution,
                                origin=[info.origin.position.x, info.origin.position.y])
            result.update({"finished": "exploration done" in text, "time_s": sim, "wall_s": wall,
                           "rtf": sim / wall, "distance_m": rec.path - start_path, "free_m2": rec.free,
                           "occupied_m2": rec.occupied, "stack_alive": stack.poll() is None,
                           "explorer_exit": explorer.poll(),
                           "upstream_time_s": float(reported.group(1)) if reported else None,
                           "upstream_length_m": float(length.group(1)) if length else None})
    except RuntimeError as error:
        result["error"] = str(error)
    finally:
        if samples:
            samples.close()
        stop(explorer)
        stop(stack)
        with open(os.path.join(out, "run.json"), "w") as handle:
            json.dump(result, handle, indent=1, sort_keys=True)
    print("[demo] " + json.dumps(result, sort_keys=True))
    print("[demo] output: " + out)
    print("[demo] criterion: the explorer reports the end within {:.0f} simulated s: {}".format(
        args.limit, "yes" if result["finished"] else "NO"))
    if "free_m2" in result:
        print("[demo] not judged: free area {:.1f} m2 (reachable in the world file: {} m2), distance {:.1f} m, "
              "real-time factor {:.2f}".format(result["free_m2"], REACHABLE_M2[args.env], result["distance_m"],
                                               result["rtf"]))
    print("[demo] RESULT: " + ("PASS" if result["finished"] else "FAIL"))
    return 0 if result["finished"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
