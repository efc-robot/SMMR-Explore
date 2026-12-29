---
venue: ICRA
year: 2021
repo: efc-robot__SMMR-Explore
url: https://github.com/efc-robot/SMMR-Explore
commit: da9a5c0
paper: "SMMR-Explore: SubMap-based Multi-Robot Exploration System with Multi-robot Multi-target Potential Field Exploration Method"
languages: C++, Python
ros: ROS 1 Melodic
upstream_docker: none
replication_files: Dockerfile, docker/ (entrypoint.sh, single_robot_headless.launch, explorer_headless.launch, run_explore.py, analyze_runs.py)
base_image: ros:melodic-perception-bionic
gpu_required: "no for one robot; yes upstream for two and three robots (the submap network calls .cuda())"
data: bundled (the authors' two Gazebo worlds)
demo: one simulated TurtleBot3 explores the authors' small Gazebo world with the MMPF explorer, headless, until the explorer reports the end
run_command: "docker build --network=host -t osrr/efc-robot__smmr-explore:demo . && docker run --rm --cpus=3 --memory=24g -e NVIDIA_VISIBLE_DEVICES=void osrr/efc-robot__smmr-explore:demo"
result: partial
result_detail: "One robot only (network weights not obtainable), criterion FAIL. Small world, 5 runs each: MMPF 904 s vs RRT 924 s (1.02x; abstract 1.03-1.62x), but MMPF maps cover less (202 vs 251 m2; one MMPF run stuck, one ended at 45 m2). Large world, 2 runs each: no run finished in 2100 s, both MMPF robots stood still at 71 and 160 m2 (RRT 546 and 307 m2). Two- and three-robot cells not run"
fixes: "snapshots.ros.org 403 -> packages.ros.org with the current key; Abseil, Ceres and the modified Cartographer built from pinned commits without their unit tests; headless launch files without Gazebo window and RViz; matching node left out (needs the weights); start click sent by script; explorer result files sent to an existing folder"
image_size: 2.89 GB
build_minutes: 10
work_minutes: 330
date: "2026-12-28"
---

## Summary

SMMR-Explore lets several robots explore with their own Cartographer and share only submaps. The goals come from a
potential field over all frontiers (MMPF), and the paper compares it with an RRT explorer. The repository, the authors'
modified Cartographer and both Gazebo worlds build and run headless in Docker with one robot.

The multi-robot part was **not** run: the pretrained submap network (`model_test.ckpt`) could not be downloaded.
With one robot, the paper's advantage of MMPF over RRT did **not** appear. The criterion written before the runs gives
FAIL in both worlds. In the small world MMPF completed the map in 3 of 5 runs and RRT in 4 of 5. In the large world
both MMPF robots stopped moving early.

## Repository

- `src/mmpf`, `src/rrt`: the MMPF explorer and the RRT baseline (C++).
- `src/smmr_explore_wrapper`, `src/m-explore/map_merge`, `src/icp_registration`: submap matching and map merging.
- `src/graythree`: turns the Cartographer map into free / occupied / unknown for the explorers.
- `src/turtle3sim`: worlds (`small.world` 16 x 24 m, `large.world` 27 x 24 m), robot, planner and SLAM parameters.
- Second repository: `efc-robot/Cartographer-for-SMMR` (commit d305245).
- The `topoexplore` branch belongs to a later paper; its explorers differ from `main` only in logging. `main` was used.

## Steps

1. **Paper.** The authors' PDF answered 403, so it was not pursued. No other open copy was
   found (OpenAlex and Semantic Scholar list none). Only the abstract is available: MMPF is 1.03x-1.62x more efficient
   and saves 3 %-40 % travel cost. **The paper's tables were not seen**, so no cell can be compared with its own number.
2. **Weights.** The README links a Tsinghua Cloud folder and a Baidu link (Baidu not used). The
   `robots.txt` of cloud.tsinghua.edu.cn is `Disallow: /`. The share page and one API address were requested in the same
   command as `robots.txt`, before it had been read: two requests that should not have been sent. Both answered 404
   ("Library ... not found"), so the shared folder seems to be gone. Nothing was downloaded and nothing more was requested.
   The other efc-robot repositories checked (Explore-Bench, `topoexplore` branch) do not contain the weights.
3. **Scope.** Without the network no robot learns the pose of another, so only one robot was run. The upstream single-robot
   launch also starts the matching node with `required="true"` and would shut down without the weights;
   `docker/single_robot_headless.launch` leaves out only this node. No stand-in was used.
4. **Build.** Errors: `NO_PUBKEY F42ED6FBAB17C654` (fixed with a dearmored key), `Unable to locate package libgmock-dev`
   (not in Bionic; removed).
5. **Plumbing runs** of 30-60 simulated seconds (MMPF small, RRT small, RRT large).
6. **Criterion**, written before the first scored run. Per world, PASS needs all of: (a) every MMPF run ends by itself
   within the limit (1500 s small, 2100 s large); (b) mean RRT time / mean MMPF time >= 1.03; (c) MMPF distance at least
   3 % lower; (d) mean MMPF free area >= 0.90 x RRT. An unfinished run counts with its limit. Fixed plan: 3 small and
   2 large rounds, plus small rounds 4 and 5 if the 5 h budget of simulated time allowed (it did).
7. **14 scored runs**, 16058 simulated s in total. One container at a time, 3 pinned cores.
8. `docker/analyze_runs.py` first used the elapsed time for unfinished runs. This was corrected to the time limit, as the
   criterion says. It only changes the crashed run large RRT 2 (618 s -> 2100 s); large gain 0.65x -> 1.00x, still FAIL.
9. After the runs the default time limit of `run_explore.py` was changed from 900 to 1500 s and the image rebuilt without
   cache. The rebuilt image was only checked with a 15 s run (starts, drives, ends with the expected FAIL at the limit);
   its default command was not run to the end again.

## Result

Time is simulated time from the start click to "exploration done". Distance is the simulator's true path. The reachable
free area computed from the world files is 267.5 m2 (small) and 566.0 m2 (large).

| World | Method | Run | Ended | Time [s] | Distance [m] | Free area [m2] | Real-time factor |
| --- | --- | --- | --- | --- | --- | --- | --- |
| small | MMPF | 1 | yes | 892 | 144.9 | 261.1 | 0.97 |
| small | MMPF | 2 | **no, stuck** | 1500 (limit) | 75.2 | 184.2 | 0.98 |
| small | MMPF | 3 | yes | 1007 | 163.3 | 260.8 | 0.99 |
| small | MMPF | 4 | **too early** | 94 | 21.1 | 44.9 | 0.99 |
| small | MMPF | 5 | yes | 1027 | 169.0 | 261.2 | 0.98 |
| small | RRT | 1 | **too early** | 576 | 120.1 | 209.8 | 0.95 |
| small | RRT | 2 | yes | 707 | 165.2 | 260.8 | 0.99 |
| small | RRT | 3 | yes | 878 | 155.0 | 260.9 | 0.98 |
| small | RRT | 4 | no (map complete) | 1500 (limit) | 176.3 | 261.1 | 0.96 |
| small | RRT | 5 | yes | 959 | 196.4 | 260.7 | 0.97 |
| large | MMPF | 1 | **no, stuck** | 2100 (limit) | 21.2 | 71.3 | 0.98 |
| large | MMPF | 2 | **no, stuck** | 2100 (limit) | 57.4 | 159.7 | 0.98 |
| large | RRT | 1 | no | 2100 (limit) | 398.6 | 546.4 | 0.90 |
| large | RRT | 2 | **crash** (exit -11 at 618 s) | 2100 (limit) | 128.0 | 307.4 | 0.96 |

| One robot | Abstract (range over all cells) | Small world | Large world |
| --- | --- | --- | --- |
| Efficiency gain of MMPF | 1.03x-1.62x | 1.02x (904 / 924 s) | 1.00x (all at the limit) |
| Travel saved by MMPF | 3 %-40 % | 29.5 % (114.7 / 162.6 m) | 85.1 % (39.3 / 263.3 m) |
| MMPF area / RRT area | - | 0.81 | 0.27 |
| Criterion | | a FAIL, b FAIL, c pass, d FAIL | a FAIL, b FAIL, c pass, d FAIL |

The travel saving is **not** a real saving: it comes from MMPF runs that explored less. Among the runs that reached
250 m2 in the small world (computed afterwards, not part of the criterion), MMPF needed 848, 930 and 934 s and
134 m on average; RRT needed 680, 857, 666 and 584 s and 137 m.

```
small: efficiency gain 1.02 x, travel saved 29.5 %
large: efficiency gain 1.00 x, travel saved 85.1 %
```

### What was observed in the code

- **MMPF can stop for good in front of a leftover "unknown" cell** (large run 1, inspected live). Small run 2 also stood still
  with its goal inside the goal tolerance; its leftover cell was not captured. `graythree` (`graythree/src/mapmerge_node.cpp`, thresholds 50 and 51) publishes the Cartographer value 50 as unknown. In large
  run 1 one cell with value 50 was left in the middle of free space. MMPF took it as a frontier and sent a goal 0.12 m from
  the robot (0.18 m in small run 2). That is within `xy_goal_tolerance: 0.2`, so the robot does not move, the cell never
  changes, and the attraction, which grows as 1/distance, keeps the same goal.
- **Large run 2 stopped differently**: goal 0.38 m away, a plan present, but all velocity commands zero. Cause not found.
- **The end of the exploration can be reported too early.** On the final maps, 32 (small MMPF 4) and 21 (small RRT 1)
  frontier cells still pass a recomputation of the explorers' own filters (0.4 m costmap inflation approximated). In MMPF the
  branch "no targets" does not call `ros::spinOnce()` (`mmpf_node.cpp:358-404`), so one empty reading is enough: the same
  map is tested five times. Why the reading was empty is not confirmed. Perhaps the costmap index
  (`mmpf_node.cpp:336`, `rrt_node_tf.cpp:605`) goes wrong when map and costmap briefly have different origins?
- **Skipped control cycles.** TEB often reports "Could not transform the global plan" because Cartographer's map-to-odom
  transform is 1-5 ms older than the odometry. This hit 0-8 % of the control cycles in RRT runs and 0-42 % in MMPF runs,
  and slows the robot. Issue #6 of the repository shows the same message. It may be part of the time difference.
- `trajectory_length` is not initialised (`mmpf_node.cpp:366`, `rrt_node_tf.cpp:637`). The printed lengths were still
  within 1.5 % of the true path here.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/efc-robot__SMMR-Explore.git
cd efc-robot__SMMR-Explore
docker build --network=host -t osrr/efc-robot__smmr-explore:demo .
docker run --rm --cpus=3 --memory=24g -e NVIDIA_VISIBLE_DEVICES=void osrr/efc-robot__smmr-explore:demo
```

Recorded runs (`<out>` must be writable by user id 1000):

```
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -v <out>:/out -e SMMR_OUT=/out osrr/efc-robot__smmr-explore:demo \
    /catkin_ws/src/docker/run_explore.py --env small --method rrt --tag r1 --limit 1500
python3 docker/analyze_runs.py <out>
```

The demo prints PASS when the explorer reports the end within 1500 simulated seconds. That happened in 4 of 5 MMPF runs,
one of them far too early, so also read `free_m2` (about 261 when complete).

## Limitations / notes

- Not run: every two- and three-robot cell, place recognition, relative pose estimation, map merging between robots, and
  the 30 % communication saving. These need the authors' weights.
- 5 (small) and 2 (large) runs per method are few for such different outcomes; the means are uncertain.
- The lidar is the one of the released `turtlebot3_description` package that the README installs (3.5 m range). The
  authors' later `topoexplore` branch uses 5.5 m. Which range the paper used is not known.
- Build with at most 3 parallel jobs, runs with `--cpus=3 --memory=24g` on 3 fixed cores, CPU only, headless Gazebo with
  the CPU ray sensor. The host was shared (load 6-27 on 16 cores); real-time factor 0.90-0.99.
- ROS query tools were run inside the container during small MMPF 1 and 2 and large MMPF 1 and 2. In the stuck runs the robot was
  already standing still; in small MMPF 1 it was moving and the run finished normally.
- In small MMPF 5 the Gazebo spawn helper exited with an error although the robot was created; the run was kept.
- The start click is sent 10 simulated seconds after the explorer is ready.

## Reviewer note (2026-12-28)

- Recomputed from `samples.csv` and `final_map.npz` of the 14 runs with a separate script: path lengths agree within 2 m,
  free areas are identical, and the means are 904 / 924 s, 114.7 / 162.6 m and 202.4 / 250.7 m2 (small, MMPF / RRT) and
  39.3 / 263.3 m and 115.5 / 426.9 m2 (large). The criterion file is older than the first scored run.
- Standing still: large MMPF 1 did not move after 159 s, large MMPF 2 made only about 3 m after 500 s and none after about
  1300 s. **Small MMPF 2** stood still from about 700 s but drove roughly 1.5 m more after 1450 s, so it was blocked for a long time,
  not for good. Small RRT 4 also stood still, with a complete map, from about 965 s without reporting the end.
- The isolated unknown cell was captured in one run only (large MMPF 1): goal 0.116 m from the robot, tolerance 0.2 m. The
  missing `ros::spinOnce()` in the "no targets" branch and the thresholds 50 and 51 were checked in the source.
- The result stays **partial**: the system builds and explores with one robot; the multi-robot part, which is the paper's main
  subject, was not run, and the advantage of MMPF did not appear with one robot.

## Test of this branch

2026-12-29, on the same computer as the first runs (16 cores, shared, load about 20), `--cpus=3 --memory=24g`, no GPU. The image was built
from a fresh clone (9 minutes with 2 jobs). No run was repeated. Plans were written before the runs of each block. The later
blocks were added after seeing the results of the earlier ones, so they are an exploration, not a test fixed in advance.

**Demo and one RRT run, released code and the 3.5 m lidar of the installed package**

| World | Method | Ended | Time [s] | Distance [m] | Free area [m2] | Real-time factor |
| --- | --- | --- | --- | --- | --- | --- |
| small | MMPF (default demo) | yes | 769 | 169.9 | 260.8 | 1.00 |
| small | RRT | **crash** (exit -11 at 812 s) | 1500 (limit) | 140.8 | 217.2 | 1.00 |

This is the second crash of `rrt_node` (after large RRT 2), now in 8 runs with the 3.5 m lidar. The cause was not found.

**Why the robot stops: three causes, found with live checks**

1. *Unknown cells that the lidar cannot clear.* In the open parts of the large world many beams have no return within 3.5 m (223 of 360 in one
   check). `cartographer_ros` drops them, so Cartographer gets no free space in these directions and even cells 0.1 m from the robot stay unknown.
   MMPF sends a goal next to these cells, the goal is within `xy_goal_tolerance`, and nothing changes for a long time, sometimes until the limit. In both large MMPF runs of
   the first day, the wall behind the last frontier was at least 3.9 m away in the world file (5.2 m for the single cell of large MMPF 1).
2. *The local planner cannot transform the plan.* In some periods 80 to 90 % of the control cycles fail with "Could not transform the global plan",
   because the map-to-odom transform of Cartographer is 1 or 2 ms older than the requested time. The robot then hardly moves. This happened in
   large MMPF 2 (360-1080 s), small MMPF 2, and below in large C 1 and large D 2. It explains the "different" stop of large MMPF 2 before 1080 s.
3. *Leftover holes* of 1 to 3 cells inside free space. They can have the value 50 (seen but undecided) or -1 (never seen).
   They can also keep RRT from ending: small RRT 4 had a complete map and two such cells 0.23 m from the robot.

**Attempts with the 3.5 m lidar** (large world, MMPF, one run each, stopped by us when the cause was clear)

| Change | Stood still from | Free area [m2] | Seen |
| --- | --- | --- | --- |
| threshold 50 -> 51 in `graythree` | 338 s | 82.5 | one cell with -1, goal 0.18 m away |
| `docker/suggested_fixes.patch` | about 300 s (0.8 m in the next 245 s) | 119.9 | cause 1, goal 0.09 m away |

So neither change is enough with this lidar. The threshold change was dropped from the patch.

**Lidar of 5.5 m**, as in the robot file of the `topoexplore` branch (`--build-arg LIDAR_RANGE=5.5`).
C = released code, D = with `docker/suggested_fixes.patch` (it changes MMPF; in RRT only an initial value).

| World | Method | Ended | Time [s] | Distance [m] | Free area [m2] | Real-time factor |
| --- | --- | --- | --- | --- | --- | --- |
| large | MMPF, C 1 | **no**, stands still, stopped by us at 1002 s | 2100 (limit) | 113.2 | 380.7 | 1.00 |
| large | MMPF, C 2 | yes | 718 | 231.3 | 549.1 | 0.99 |
| large | RRT, C 1 | **no**, stands still, stopped by us at 1076 s | 2100 (limit) | 119.3 | 385.6 | 1.00 |
| large | RRT, C 2 | yes | 867 | 294.5 | 549.5 | 0.99 |
| large | MMPF, D 1 | yes | 654 | 220.9 | 549.3 | 0.99 |
| large | MMPF, D 2 | yes | 1490 | 216.2 | 548.1 | 1.00 |
| small | MMPF, C 1 | yes | 341 | 119.5 | 262.3 | 1.00 |
| small | RRT, C 1 | **crash** (exit -11 at 311 s) | 1500 (limit) | 90.2 | 211.4 | 1.00 |
| small | MMPF, D 1 | yes | 339 | 117.2 | 261.8 | 1.00 |

- Released code with 5.5 m: MMPF completed the large world in one of two runs (718 s) and the small world in 341 s. With 3.5 m no MMPF run completed the
  large world, and the small one took 769 to 1027 s. The other large run stood still from about 390 s because of cause 2 (goal 0.66 m away).
- With the patch: 3 of 3 runs ended with a complete map. In large D 2 the robot lost several minutes because of cause 2. With so few runs this does not
  show that the patch helps.
- RRT: large C 1 stood still after move_base gave up ("Robot is oscillating"). RRT does not send a goal again when it is nearly the same as the last
  one (`rrt_node_tf.cpp:928`), so nothing happened any more. Small C 1 is the third crash of `rrt_node`, in 11 RRT runs in total.
- One idea about the crash was tested and dropped: points that are not a number in `Steer` / `ObstacleFree`. The authors' `functions.cpp` gave none in 240000
  random iterations on the final small map.
- The only pair of complete large runs with released code (MMPF 718 s and 231 m, RRT 867 s and 295 m) would be 1.21x faster and 21 % shorter. One run each
  proves nothing.
- A run was stopped by us when the robot moved less than 0.5 m in 600 s. It counts with the limit. The final test below shows that
  a robot can move again after 13 minutes, so the stopped runs might have continued.

**Early end** (small MMPF 4). The map file that MMPF wrote at the end has 41.175 m2 of free space and 30105 cells. The published map had this area at
89 s, and the run ended at 94 s with 44.6 m2 and 34695 cells. So the last five tests used a map that was 5 s old. The recomputed filters find
10 frontier cells on the old map and 32 on the new one. Why the old map gave no target is not known (the costmap was not saved).

**Lidar range in the paper**: not known, because we could not read the paper. In `main`, `robot.launch.xml` uses the robot file of the
repository, which includes the lidar of the installed `turtlebot3_description` (3.5 m). No launch file changes it. The costmaps use
`raytrace_range: 3.5`, also in `topoexplore`; the Cartographer files use `max_range = 7`.

**Licences**: no licence file at the top level. `mmpf_node.cpp` and `rrt_node_tf.cpp` have an MIT text in the header, `m-explore` has a BSD licence
file, `robot_pose_ekf` says BSD in `package.xml`, and the other packages say `TODO`.

**Final test**: default demo from a fresh clone of the pushed branch (`docker build`, 3.5 m lidar, small world, MMPF): `PASS` after 1479 s, only 21 s
before the limit, 146.9 m, 261.5 m2, real-time factor 1.00. The robot stood still from about 360 s to 1160 s. The live check at 700 s showed cause 1: goal 0.15 m
away, 152 of 360 beams without return, 116 of them towards unknown cells.
