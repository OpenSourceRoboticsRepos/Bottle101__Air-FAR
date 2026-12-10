# CLAUDE.md

## What this is

Air-FAR (ICRA 2025, He et al.): a 3D route planner for aerial robots in large, complex, unknown
environments. It builds a multi-layer 3D visibility graph (V-graph) from registered lidar/depth
scans (contours extracted per height layer with OpenCV, polygon vertices connected within and
across layers), and searches it every planning cycle (divide-and-conquer path pruning + heuristic
sampling). Unknown space is treated optimistically ("attemptable" navigation); explored space is
reused (known environment). Output is a waypoint on `/way_point` for a local planner.

ROS 1 Noetic, catkin workspace in `src/`:
- `airfar_planner/` - the planner (C++, PCL, OpenCV, bundled Eigen). Entry `src/airfar_planner.cpp`
  (`DPMaster`), V-graph in `dynamic_graph.cpp`/`contour_graph.cpp`, layer images + contours in
  `contour_detector.cpp`, map grid in `map_handler.cpp`, graph search in `graph_planner.cpp`.
  Configs `config/default.yaml` (indoor/default) and `config/outdoor.yaml`.
- `graph_decoder/`, `*_msg/` - graph save/load and message packages.
- `waypoint_rviz_plugin/` (Goalpoint3D tool, needs `multi_map_server`), `teleop_rviz_plugin/` - RViz UI.

## Inputs / outputs (airfar_planner node)

Subscribes `/odom_world` (<- `/state_estimation`), `/scan_cloud` (<- `/registered_scan`, map frame),
`/terrain_cloud` (<- `/terrain_map_ext`, drives the mapping loop), `/terrain_local_cloud`,
`/goal` (PointStamped), `/joy` (button 4 = reset graph). Publishes `/way_point`,
`/far_planning_time` (graph search ms), `/far_mapping_time` (V-graph update ms),
`/far_reach_goal_status`, `/viz_*` markers. stdout prints `Path_planning Time`, `Graph_mapping Time`.

## Upstream build / run

Needs the Aerial Autonomy Development Environment
(github.com/Bottle101/aerial_autonomy_development_environment, branch noetic) for vehicle
kinematics, local planner, terrain analysis, and a prebuilt Unity binary (GPU) that renders the lidar.
`catkin_make`, then `roslaunch vehicle_simulator system_unity.launch` and
`roslaunch airfar_planner airfar.launch` (opens RViz).

## Docker (replication, CPU-only, headless)

`Dockerfile` (root): osrf/ros:noetic-desktop-full; builds the dev environment (pinned commit,
only local_planner, terrain_analysis[_ext], vehicle_simulator, visualization_tools) and Air-FAR
(with `docker/patches/contour_graph_knn_guard.patch`, which fixes an OpenCV flann abort),
and bakes the factory `map.ply` into `/maps`.

The Unity renderer is replaced by `docker/airfar_demo/scripts/map_lidar_sim.py`: it simulates the
registered scan from the environment's prior point-cloud map (360 deg x +-60 deg, 0.5/1 deg bins,
nearest point per bin, 30 m range, 5 Hz) and reports clearance/collisions.
`docker/airfar_demo/scripts/demo_runner.py` sends goals (plus the /joy message the RViz tool sends),
waits for arrival, and prints per-goal flown distance, path-search and V-graph-update times and a
final `[demo] RESULT: PASS|FAIL`. `docker/demo.launch` wires everything; `docker/run_demo.sh` is
the entrypoint (ROS master on port 11549).

```
docker build --progress=plain -t osrr/bottle101__air-far:demo .
docker run --rm --name osrr_airfar -e ROS_DOMAIN_ID=249 osrr/bottle101__air-far:demo
docker run --rm --name osrr_airfar -e GOALS="-130,-120,3;100,47,3;-130,-120,3" osrr/bottle101__air-far:demo
```
Env vars: `MAP` (factory baked; others fetched by `docker/fetch_map.sh`), `GOALS`, `START`,
`AIRFAR_CONFIG` (outdoor = image default, or default), `LOCAL_CONFIG` (indoor|outdoor), `GOAL_TIMEOUT`, `DEMO_LOG`.

`docker/grid_reference_path.py` (host python with numpy/scipy/scikit-image) computes a 26-connected
grid shortest path on the full map (A*-like ground truth for path-quality comparisons).

### GPU variant: upstream Unity simulator (`docker/Dockerfile.unity`)

Layered on the CPU image. Adds the authors' Unity factory environment (Unity 2022.3.11f1 player,
downloaded with gdown), `ros_tcp_endpoint` (Unity connects to 127.0.0.1:10000; needs
`python-is-python3`), Xvfb and VirtualGL 3.1.1. `docker/run_demo_unity.sh` starts Xvfb, runs
`docker/demo_unity.launch` (endpoint + same stack as demo.launch; map_lidar_sim runs with
`publish_scan:=false` only as clearance/collision monitor) and starts the player with
`vglrun -d egl` so its GLX/OpenGL calls render on the NVIDIA GPU via EGL (no Xorg).
Unity publishes `/registered_scan` (~30k points, ~3.8 Hz at --cpus=3) and reads
`/unity_sim/set_model_state` from vehicleSimulator.

```
docker build --progress=plain -f docker/Dockerfile.unity -t osrr/bottle101__air-far:unity .
docker run --rm --name osrr_airfar_unity --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all osrr/bottle101__air-far:unity
```
Extra env: `UNITY_GL=vgl|mesa`, `UNITY_ARGS`, `UNITY_LOG`. Both variants accept
`STALL_RECOVERY=nudge|resend` (nudge, the default since the 2026-12-10 rerun = 1.5 s manual teleop
back-off through `/joy` (axes[5]=-1 manual mode, axes[4]=-0.5) before clearing the local cloud and
re-sending the goal; resend = the old behaviour without the back-off).

Known issue (both simulators): on long missions the drone sometimes stops for good (the
local planner finds no free path and Air-FAR only replans when the vehicle moves). Clearing the
local cloud and re-sending the goal does not free it; the teleop back-off (`nudge`) does.
The same deadlock happens with the Unity lidar, so it is not a scan-simulator artifact: Air-FAR's
waypoint is within ~0.5-1.5 m of an obstacle (often above/below an edge), all local-planner paths
in the +-40 deg forward cone are blocked, and pathFollower only rotates in place when the waypoint
is >10 deg off heading (it stops at ~10 deg), so nothing moves and Air-FAR does not replan. The
runner prints a `stall diag` line (waypoint distance/bearing/dz, local path poses, scan points on
the line of sight).

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/bottle101__air-far:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/bottle101__air-far:demo osrr/bottle101__air-far:unity`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
