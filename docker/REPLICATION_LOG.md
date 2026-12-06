---
venue: RAL
year: 2020
repo: leggedrobotics__perceptive_mpc
url: https://github.com/leggedrobotics/perceptive_mpc
commit: acf0d79
paper: Perceptive Model Predictive Control for Continuous Mobile Manipulation
languages: C++, Python
ros: ROS 1 Melodic
upstream_docker: "Dockerfile broken (unpinned kindr_ros master is now ROS 2 -> \"perceptive_mpc Depends on unknown jobs: kindr_ros\")"
replication_files: CLAUDE.md, docker/Dockerfile.demo, docker/demo/run_demo.sh, docker/demo/demo_client.py, docker/demo/demo_headless.launch, docker/demo/targets_tracking.yaml, docker/demo/targets_collision.yaml
base_image: osrf/ros:melodic-desktop-full
gpu_required: "no"
data: bundled (example/example_map.esdf, 26 MB voxblox map)
demo: headless kinematic simulation of the MABI mobile manipulator; OCS2 SLQ-MPC tracks 3 EE pose targets in free space and 3 in the bundled ESDF room map (collision cost), reports convergence, pose error, ZMP, clearance
run_command: docker build --progress=plain -f docker/Dockerfile.demo -t osrr/leggedrobotics__perceptive_mpc:demo . && docker run --rm --name osrr_pmpc -e ROS_DOMAIN_ID=234 -e ROS_MASTER_PORT=11534 osrr/leggedrobotics__perceptive_mpc:demo
result: success
result_detail: tracking 3/3 targets (final err 3.6-11.9 mm, converge 1.4-6.4 s) + collision 3/3 (min clearance -0.016 m vs -0.169 m with collision cost off); with 300 N EE force max |ZMP| 0.299 m (constraint on) vs 0.403 m (off), support r=0.30
fixes: pin unpinned ethz-asl deps (kindr_ros, kindr, minkindr, eigen_catkin, glog_catkin, ...) to last commit before 2021-12-30; add autoconf/automake/libtool (glog_catkin) and protobuf; build only the needed ocs2/voxblox packages with -j3; headless launch + scripted client replacing RViz interactive marker
image_size: 3.16 GB
build_minutes: 9
work_minutes: 55
date: "2026-12-06"
---

## Summary

The repository is the ROS Melodic code of Pankert & Hutter's perceptive whole-body MPC for a mobile
manipulator. It is built on OCS2 SLQ-MPC and includes a ZMP stability soft constraint and voxblox
ESDF collision avoidance. The upstream Dockerfile no longer builds, because the rosinstall leaves
the ethz-asl dependencies unpinned and kindr_ros master is now ROS 2. `docker/Dockerfile.demo`
repeats the same recipe with those dependencies pinned to 2021-12-30 and builds in about 9 minutes
on CPU. The headless demo replaces the RViz interactive marker with a scripted client.

Results:
- The MPC drives base and arm to all free-space end-effector targets, with final errors of 4 to 12 mm.
- In the bundled room map it reaches all 3 targets. The collision spheres keep about one voxel of clearance, whereas they cut 17 cm into the table when the collision cost is set to 0.
- Under a 300 N end-effector force, the ZMP constraint keeps the ZMP inside the 0.30 m support circle (0.299 m). Without it the ZMP reaches 0.403 m.

## Repository

- `src/`, `include/perceptive_mpc/`: system dynamics (unicycle base + 6-DoF arm, CppAD), costs (EE tracking, ZMP stability, voxblox ESDF with collision spheres, base avoidance), RobCoGen kinematics (MABI, UR3/5/10), ESDF caching server, admittance module.
- `example/`: `PerceptiveMpcInterface` (OCS2 SLQ-MPC setup from `config/task.info`), `KinematicSimulation`. The optimal MPC state is fed back as the observation, so there is no physics. Also `interactive_marker.py` and `example_map.esdf`.
- `launch/demo.launch`, `launch/collision_avoidance_demo.launch`: both need RViz plus an interactive marker.
- Dependencies via `perceptive_mpc_https.rosinstall`: ocs2 tag 8.0 and voxblox `feature/cache_gradient_hessian` are pinned. catkin_simple, eigen_catkin, eigen_checks, gflags_catkin, glog_catkin, minkindr(_ros) and kindr(_ros) are not pinned.

## Steps

1. Read the README, CMakeLists, launch files and `KinematicSimulation.cpp`. Checked that the ocs2 tag `8.0` and the voxblox branch still exist on GitHub. They do.
2. **Tried the upstream Dockerfile** (legacy builder, `--cpuset-cpus=0-2`). apt works on the current `osrf/ros:melodic-desktop-full`. `wstool` then clones today's masters, and catkin reports
   `Abandoned <<< perceptive_mpc [ Depends on unknown jobs: kindr_ros ]`. kindr_ros master has become a ROS 2 package. I stopped the build at that point.
3. **Wrote `docker/Dockerfile.demo`**. It uses the same base and rosinstall, then checks out every unpinned repo at `git rev-list -1 --before=2021-12-30` (the date of the repo HEAD). Resulting versions: kindr_ros 4fc11cf (2021-11-26), kindr 22a19dd (2019-12), minkindr ac31f47, glog_catkin 40a9eda, eigen_catkin 3323b38, and so on. It builds only the needed ocs2/voxblox packages and then perceptive_mpc, with `-j3`.
   - First error: `glog_catkin: /bin/sh: 1: autoreconf: not found`. Fixed by adding autoconf, automake and libtool, plus protobuf for voxblox.
   - The second attempt built everything in 8m55s (load average about 10 from parallel jobs).
4. **Headless demo**:
   - `docker/demo/demo_headless.launch` is `demo.launch` / `collision_avoidance_demo.launch` without RViz or the marker. It takes the arguments `collision`, `mpc_task_file` and `ext_force`.
   - `run_demo.sh` starts roscore on `ROS_MASTER_PORT` (11534). In collision mode it loads `example_map.esdf` through `/voxblox_node/load_map`, as `scripts/load_map.sh` does. It then runs `demo_client.py`.
   - The client sends pose targets to `/perceptive_mpc/desired_end_effector_pose`. It reads `/measured_end_effector_pose`, `/perceptive_mpc/zmp`, `/perceptive_mpc/collision_points` and `/voxblox_node/surface_pointcloud`.
   - A target passes when position error < 5 cm and angle error < 0.1 rad, and in collision mode when min clearance ≥ -0.05 m (one voxel).
   - CppAD code generation at startup takes only a few seconds on this host.
5. **Collision targets.** I dumped the map's surface cloud. It is a 5×5 m room (walls, floor) with a table/box block at x∈[0.75,2.5], y∈[-1,0.75], z∈[0.8,1.3].
   - My first targets included one outside the room wall, (3.0,1.5), and one above the table, (1.5,-0.1,1.65). Both are unreachable or cause a local minimum. The MPC got stuck in front of the table, which is the expected behaviour of a local MPC.
   - The final targets are (-1.5,1.5,1.0), then (1.5,-1.6,1.0), whose straight-line path crosses the table corner, then (-1.5,-1.5,1.0).
6. **Ablations.** Variants generated with sed inside the image:
   - `task_nostab.info`: `stability_soft_constraint.activate 0`.
   - `task_nocoll.info`: `voxblox_cost.mu 0`.
   With zero external wrench the ZMP stays below 0.17 m, so the constraint is inactive and both variants are identical. I added `DEMO_EXT_FORCE`, which overrides the `default_external_force` parameter.
   - With `[150,0,0]` N and the constraint on, the MPC aborted with `Integration terminated since the maximum number of function calls is reached`, an ODE45 stiffness problem.
   - With `[0,0,300]` N both variants ran cleanly. Results are below.

## Result

Default run (`DEMO_MODE=all`, 55 s wall, host load 5.9→5.0):
```
[demo] ===== mode=tracking task=task.info ext_force=[0, 0, 0] =====
[demo] target 1 (1.00, 0.00, 0.60): start dist 0.56 m -> final pos err 0.0036 m, ang err 0.0359 rad, converged in 1.4 s, max |ZMP| 0.116 m (support r=0.30) -> OK
[demo] target 2 (3.00, 1.50, 0.80): start dist 2.51 m -> final pos err 0.0091 m, ang err 0.0469 rad, converged in 4.5 s, max |ZMP| 0.159 m (support r=0.30) -> OK
[demo] target 3 (0.00, -2.00, 0.50): start dist 4.61 m -> final pos err 0.0119 m, ang err 0.0379 rad, converged in 6.4 s, max |ZMP| 0.169 m (support r=0.30) -> OK
[demo] RESULT: PASS
[demo] ===== mode=collision task=task.info ext_force=[0, 0, 0] =====
[demo] map surface voxels received: 52044
[demo] target 1 (-1.50, 1.50, 1.00): ... final pos err 0.0333 m, ang err 0.0687 rad, converged in 5.4 s, max |ZMP| 0.136 m, min clearance 0.043 m -> OK
[demo] target 2 (1.50, -1.60, 1.00): ... final pos err 0.0141 m, ang err 0.0602 rad, converged in 6.3 s, max |ZMP| 0.145 m, min clearance -0.016 m -> OK
[demo] target 3 (-1.50, -1.50, 1.00): ... final pos err 0.0407 m, ang err 0.0804 rad, converged in 8.1 s, max |ZMP| 0.145 m, min clearance 0.345 m -> OK
[demo] RESULT: PASS
[demo] OVERALL RESULT: PASS
```

Ablation of the collision cost (same targets, `DEMO_TASK=task_nocoll.info`). Min clearance is the distance from sphere centre to the nearest map-surface voxel centre, minus the sphere radius:

| target | collision cost on (task.info) | off (mu=0) |
|---|---|---|
| 1 (-1.5, 1.5, 1.0) | +0.043 m | +0.027 m |
| 2 (1.5, -1.6, 1.0), path crosses table | **-0.016 m** (≈ voxel discretisation) | **-0.169 m** (arm sweeps through table) |
| 3 (-1.5, -1.5, 1.0) | +0.345 m | +0.244 m |

All targets are reached in both cases, with convergence times within about 1 s of each other. In an earlier run, a target placed through the table at (1.6,1.6,1.0) was reached without the collision cost (penetration -0.19 m). With the cost on, the MPC got stuck in front of the obstacle, which is a local minimum.

Ablation of the ZMP stability constraint, tracking mode with `DEMO_EXT_FORCE="[0, 0, 300]"` (load average about 6):

| target | constraint on: max \|ZMP\| | off: max \|ZMP\| |
|---|---|---|
| 1 | 0.267 m | 0.281 m |
| 2 | 0.299 m | 0.391 m |
| 3 | 0.299 m | 0.403 m |

The support circle radius is 0.30 m. With the constraint off, the ZMP leaves the support polygon on the long base motions. With it on, the ZMP is held at the boundary while the targets are still reached (errors 4 to 10 mm, convergence in the same 1.5 to 6.4 s).

Comparison with the paper: the paper's evaluation is hardware experiments (MABI arm on a mobile base, with a real voxblox map and forces). No dataset or tables can be reproduced numerically here. Qualitatively, the claims reproduce in the kinematic simulation:
- continuous base-plus-arm motion to EE targets,
- collision avoidance with the ESDF,
- the ZMP is kept in the support circle under external wrenches when the constraint is active.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/leggedrobotics__perceptive_mpc.git
cd leggedrobotics__perceptive_mpc
docker build --progress=plain -f docker/Dockerfile.demo -t osrr/leggedrobotics__perceptive_mpc:demo .
docker run --rm --name osrr_pmpc -e ROS_DOMAIN_ID=234 -e ROS_MASTER_PORT=11534 osrr/leggedrobotics__perceptive_mpc:demo
# ablations
docker run --rm --name osrr_pmpc -e ROS_MASTER_PORT=11534 -e DEMO_MODE=collision -e DEMO_TASK=task_nocoll.info osrr/leggedrobotics__perceptive_mpc:demo
docker run --rm --name osrr_pmpc -e ROS_MASTER_PORT=11534 -e DEMO_MODE=tracking -e "DEMO_EXT_FORCE=[0, 0, 300]" -e DEMO_TASK=task_nostab.info osrr/leggedrobotics__perceptive_mpc:demo
```
Build logs: `/data/ecervera/replication_scratch/leggedrobotics__perceptive_mpc/build_upstream.log` (upstream failure), `build_demo*.log`. Run logs: `final2_*.log`, `final_*.log`, `force2_*.log`.

## Limitations / notes

- It is a kinematic simulation only: the MPC's optimal state is the next observation, as in upstream. The admittance controller is hardware-only and was not exercised.
- The clearance metric is my own approximation from the 5 cm surface voxels, so about ±2.5 cm. The MPC's own voxblox cost is a relaxed-barrier soft constraint, so small negative values are expected.
- A lateral 150 N force with the stability constraint made the OCS2 ODE45 rollout hit `maxNumStepsPerSecond` and the MPC stopped. This is a numerical-robustness limitation of the default settings.
- No MPC solve-time statistics are printed by ocs2 8.0 in this configuration. The MPC is configured at 20 Hz on 4 threads.
- CPU only; no GPU is used or needed. The upstream Dockerfile is kept untouched. The prebuilt `rslethz/perceptive_mpc` image was not used.
