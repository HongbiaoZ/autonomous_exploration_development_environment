---
venue: ICRA
year: 2022
repo: HongbiaoZ__autonomous_exploration_development_environment
url: https://github.com/HongbiaoZ/autonomous_exploration_development_environment
commit: bf0cba7
paper: Autonomous Exploration Development Environment and the Planning Algorithms
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/run_demo.sh, docker/system_headless.launch, docker/metrics.py, docker/camera_dummy.sdf
base_image: osrf/ros:noetic-desktop-full
gpu_required: "no"
data: downloaded environment models (Google Drive zip, 457 MB; garage + indoor kept, ~115 MB)
demo: headless gzserver + vehicle simulator, terrain analysis, local planner, visualizationTools; TARE planner (companion repo, pinned) explores garage (or indoor) until it reports completion; MODE=waypoint runs waypoint_example on garage; prints explored volume / traveling distance over time
run_command: docker build --network=host --progress=plain -t osrr/hongbiaoz__autonomous_exploration_development_environment:demo . && docker run --rm --name osrr_aede -e ROS_DOMAIN_ID=246 osrr/hongbiaoz__autonomous_exploration_development_environment:demo
result: success
result_detail: "TARE explored garage to completion: 4314 m, 2294 s sim, 41 972 m3 explored volume (paper Fig. 7: 1839 m in 1907 s, different start and speed); indoor completed in 681 s / 1233 m / 5282 m3; waypoint following on garage reached 9/9 waypoints in 189 s / 364 m"
fixes: Google Drive download via confirm=t (upstream script scrapes a file name that no longer parses); headless launch copy without joystick, RViz, realTimePlot and camera sensor (sensorless placeholder model named camera stops vehicleSimulator error spam); TARE /runtime is in seconds, metrics scaled to ms
image_size: 4.9 GB
build_minutes: 4
work_minutes: 85
date: "2026-12-06"
---

## Summary

The noetic branch of the CMU development environment (vehicle simulator, terrain analysis, local planner, waypoint
example, visualization/metrics tools) builds in a CPU-only Noetic image in about 4 minutes, together with the paper's
TARE exploration planner (companion repository caochao39/tare_planner, branch melodic-noetic, pinned at 4450059,
OR-Tools binaries bundled). The environment models come from the authors' Google Drive file (457 MB). Gazebo runs as
gzserver only; there is no RViz and no GUI. Three runs were done. The garage waypoint example reached all 9 waypoints.
TARE explored the 5-floor garage and printed "Exploration completed" after 2294 s (sim time) and 4314 m. TARE also
explored the indoor environment to completion in 681 s and 1233 m. The paper gives one number for the
development environment plus TARE: garage explored after 1839 m of travel in 1907 s (Fig. 7). My run took about
20% longer (2294 s against 1907 s) and travelled 2.3 times as far, because the vehicle drove at about 1.9 m/s
on average against 0.96 m/s in the paper (see notes). The stack works as described, and the completion time is in the
same range.

## Repository

- `src/` is a catkin workspace: `vehicle_simulator` (Gazebo worlds, kinematic `vehicleSimulator`, launch files
  `system_<env>.launch`), `velodyne_simulator`, `terrain_analysis(_ext)`, `local_planner` (motion primitives + path
  follower), `sensor_scan_generation`, `loam_interface`, `visualization_tools` (explored volume, traveling distance,
  runtime, metrics/trajectory files), `waypoint_example`, `waypoint_rviz_plugin`, `joystick_drivers`.
- `src/vehicle_simulator/mesh/download_environments.sh` downloads the 5 environment models from Google Drive.
- No Dockerfile, no tests. The high-level planners (TARE, FAR) are separate repositories.

## Steps

1. Read the README (it points to cmu-exploration.com), launch files and visualizationTools. Got the arXiv version of
   the paper (2110.14573); its only quantitative result for the simulator is Fig. 7: TARE explores the garage and
   connected patio, completion after 1839 m in 1907 s.
2. Download: the upstream script reads the file name from the Drive warning page with a regex that no longer matches
   the current page. Requesting `drive.usercontent.google.com/download?id=...&confirm=t` returns the zip directly.
   This is done in the Dockerfile, which keeps only `garage` and `indoor` (build-arg `ENVS`).
3. Dockerfile on `osrf/ros:noetic-desktop-full`: copies `src/`, drops `waypoint_rviz_plugin` and `ps3joy`
   (GUI/hardware), clones TARE at 4450059, `catkin_make -j3` (Release). Build OK on the first try. The catkin
   layer took 218 s at host load ~11.
4. `docker/system_headless.launch`: same as `system_<env>.launch` but with no ps3 joystick, no RViz, gzserver only
   (`headless`), no realTimePlot.py, and metrics/trajectory files written to /tmp/demo. The first waypoint run worked
   (PASS) but logged "Updating ModelState: model [camera] does not exist" every step (4 MB in 3 min), because I had
   not spawned the camera model (its camera sensor needs a GL context). I added `docker/camera_dummy.sdf`, a
   sensorless model named `camera`, and the log stayed at 12 KB after that.
5. `docker/metrics.py` records the environment's own metrics (`/explored_volume`, `/traveling_distance`,
   `/time_duration`, `/runtime`) and TARE's `/sensor_coverage_planner/exploration_finish`. It stops at the finish
   flag (TARE) or when the last waypoint is reached (waypoint mode). TARE publishes `/runtime` in seconds, so the
   first garage run printed 0 ms. I fixed the scaling, and computed the garage runtime from the metrics file instead.
6. Ran waypoint mode (garage), TARE on garage (TIMEOUT 2700) and TARE on indoor.

## Result

All times are simulated seconds counted from when the vehicle starts moving. Gazebo ran at about real time. Host load
(uptime) was 8 to 12 during the garage run and 10 to 17 during the indoor run, with other replications running in parallel.

| Run | Ended | Time (s) | Distance (m) | Explored volume (m3) | Mean TARE runtime | Wall |
|---|---|---|---|---|---|---|
| waypoint_example, garage | 9/9 waypoints | 189.1 | 363.4 | 5952 | - | 230 s |
| TARE, garage | exploration completed | 2294.0 | 4313.5 | 41 969 | 258 ms (11 470 cycles) | 2571 s |
| TARE, indoor | exploration completed | 680.7 | 1232.0 | 5281 | 331 ms | 766 s |
| Paper Fig. 7, TARE, garage + patio | completed | 1907 | 1839 | - | - | - |

Garage explored volume over time (TARE): 50% at 685 s / 1294 m, 80% at 1766 s / 3310 m, 90% at 1939 s / 3645 m,
95% at 2032 s / 3819 m, 99% at 2251 s / 4234 m. The vehicle started at (0, 0, 0.75) and covered heights from 0.7 m up
to 18.1 m (all floors).

```
[demo] mode=tare world=garage timeout=2700s ROS_MASTER_URI=http://localhost:11546 GAZEBO_MASTER_URI=http://localhost:11591
[demo] simulation stack up (gzserver, vehicleSimulator, localPlanner, terrainAnalysis, visualizationTools)
[metrics] t=61s dist=112.3m explored_volume=3129m3 planner_runtime=0ms
...
[metrics] t=1861s dist=3493.2m explored_volume=34815m3 planner_runtime=0ms
...
[metrics] TARE exploration_finish at t=2294.0s dist=4313.5m volume=41969m3
[metrics] FINAL t=2295.0s dist=4315.2m explored_volume=41972m3 mean_planner_runtime=0ms (n=2296)
[tare] Exploration completed, returning home
[demo] wall time 2571s, status: finished, host load: 5.34 5.08 6.12
[demo] RESULT: PASS (TARE explored garage and reported completion)
```
(The `planner_runtime=0ms` in this run comes from the seconds/ms scaling bug, which is now fixed. The indoor run prints 186 to 468 ms.)

```
[metrics] reached waypoint 9/9 (0.0, 0.0, 0.8) at t=189.1s dist=363.4m volume=5952m3
[metrics] FINAL t=189.5s dist=364.0m explored_volume=5955m3 mean_planner_runtime=-1ms (n=0)
[demo] RESULT: PASS (waypoint following on garage finished)
```

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/HongbiaoZ__autonomous_exploration_development_environment.git
cd HongbiaoZ__autonomous_exploration_development_environment
docker build --network=host --progress=plain -t osrr/hongbiaoz__autonomous_exploration_development_environment:demo .
docker run --rm --name osrr_aede -e ROS_DOMAIN_ID=246 osrr/hongbiaoz__autonomous_exploration_development_environment:demo                 # TARE, garage (~40 min)
docker run --rm --name osrr_aede -e ROS_DOMAIN_ID=246 -e WORLD=indoor osrr/hongbiaoz__autonomous_exploration_development_environment:demo  # TARE, indoor (~13 min)
docker run --rm --name osrr_aede -e ROS_DOMAIN_ID=246 -e MODE=waypoint osrr/hongbiaoz__autonomous_exploration_development_environment:demo # waypoints (~4 min)
# keep logs, metrics_*.txt, trajectory_*.txt and curve.csv: -v $PWD/out:/tmp/demo
```

## Limitations / notes

- I ran one trial per configuration. The paper reports a single TARE run in the garage and gives no table.
  My distance is 2.3 times the paper's but the time is only 20% longer. The local planner's
  default speed is 2 m/s (`autonomySpeed`/`maxSpeed`), and my vehicle averaged 1.88 m/s, while the paper's
  average was 0.96 m/s. This suggests the paper ran at a lower speed or with an earlier TARE/local-planner version.
  The start point also differs. The paper starts "from the entrance of the garage on the top floor", while the
  default launch starts at (0, 0) near ground level, so the result is not directly comparable. TARE is under active
  development, and the pinned HEAD of melodic-noetic is newer than the paper.
- FAR planner (route planning) was not run, and nor were the Unity/Matterport environments (they need a GPU/photorealistic
  rendering). Campus, tunnel and forest can be added with `--build-arg ENVS=...` but were not tested.
- CPU only (host GPU down). No GPU is needed: the Velodyne plugin is the CPU ray sensor, and the camera sensor is not used
  headless.
- TARE's mean cycle time on this loaded host (load 8 to 17) was 258 ms (garage) and 331 ms (indoor). The paper does not report
  a comparable number for this setup.
