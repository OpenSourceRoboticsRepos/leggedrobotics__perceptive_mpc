# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

`perceptive_mpc` is the code of "Perceptive Model Predictive Control for Continuous Mobile
Manipulation" (J. Pankert, M. Hutter, IEEE RA-L 5(4), 2020). It is a ROS 1 (Melodic) catkin package
implementing a whole-body MPC for a mobile manipulator (wheeled base + 6-DoF arm, MABI Speedy 12 by
default; UR3/5/10 kinematics also provided) on top of the OCS2 SLQ/DDP solver (ocs2 tag 8.0). The
MPC tracks end-effector pose (+ wrench) references and includes:

- a ZMP-based mechanical stability soft constraint (support circle, `stability_soft_constraint` in
  `config/task.info`),
- collision avoidance against a voxblox Euclidean Signed Distance Field (ESDF), using collision
  spheres on the arm (`collision_points` in `config/voxblox.yaml`) and cached ESDF gradients
  (voxblox fork, branch `feature/cache_gradient_hessian`),
- joint position/velocity limits as soft constraints, base avoidance cost,
- an admittance reference module (hardware only).

There is no physics simulation: `example/KinematicSimulation.cpp` feeds the MPC's optimal state
back as the next observation (kinematic simulation).

## Build (native, as in the README)

Ubuntu 18.04 + ROS Melodic: catkin workspace, `wstool init . perceptive_mpc/perceptive_mpc_https.rosinstall`,
`catkin config --cmake-args -DCMAKE_BUILD_TYPE=Release`, `catkin build perceptive_mpc`. Needs
`libglpk-dev`. The rosinstall pins only ocs2 and voxblox; the ethz-asl deps (kindr_ros, kindr,
minkindr, eigen_catkin, glog_catkin, ...) must be checked out at their ~2021 state today (kindr_ros
master is ROS 2 now).

## Run

- `roslaunch perceptive_mpc demo.launch`: kinematic simulation + RViz + interactive marker
  (`example/interactive_marker.py` publishes `/perceptive_mpc/desired_end_effector_pose`).
- `roslaunch perceptive_mpc collision_avoidance_demo.launch` + `rosservice call /voxblox_node/load_map
  "file_path: '.../example/example_map.esdf'"`: same with the ESDF collision cost.
- At start the CppAD auto-differentiated libraries are generated and compiled into
  `<pkg>/auto_generated/<task file>` (`recompileLibraries 1` in task.info), which takes minutes.

Topics: in `/perceptive_mpc/desired_end_effector_pose` (PoseStamped, odom frame) and
`/perceptive_mpc/desired_end_effector_wrench_pose_trajectory` (WrenchPoseTrajectory); out
`/measured_end_effector_pose`, `/joint_states`, TF odom->base_link, `/perceptive_mpc/{com,zmp,collision_points}`.

## Architecture

- `include/perceptive_mpc/Definitions.h`: state = base quaternion(4) + base position(3) + 6 arm
  joints (13); input = base forward/turn velocity + 6 joint velocities (8).
- `src/SystemDynamics.cpp`: kinematic unicycle base + integrator arm (CppAD).
- `src/costs/`: `QuadraticEndeffectorTrackingCost`, `StabilitySoftConstraint` (ZMP),
  `VoxbloxCost` + `PointsOnRobot` (collision spheres), `BaseAvoidanceCost`.
- `src/kinematics/`: `KinematicsInterface` + RobCoGen-generated FK for MABI/UR robots.
- `src/EsdfCachingServer.cpp`: voxblox EsdfServer subclass caching gradients for the cost.
- `example/PerceptiveMpcInterface.cpp`: assembles the OCS2 SLQ-MPC from task.info;
  `example/KinematicSimulation.cpp`: MPC/MRT threads (MPC 20 Hz, tracker 200 Hz, TF 10 Hz).
- `config/task.info`: horizon 4 s, SLQ settings, weights, constraints, initial state.

## Docker (replication)

The upstream `Dockerfile` is kept untouched but fails today (unpinned kindr_ros master is ROS 2 →
`perceptive_mpc [ Depends on unknown jobs: kindr_ros ]`). `docker/Dockerfile.demo` repeats its recipe
with the unpinned deps checked out at 2021-12-30, builds with -j3, and runs a headless demo:

```
docker build --progress=plain -f docker/Dockerfile.demo -t osrr/leggedrobotics__perceptive_mpc:demo .
docker run --rm --name osrr_pmpc -e ROS_DOMAIN_ID=234 -e ROS_MASTER_PORT=11534 osrr/leggedrobotics__perceptive_mpc:demo
```

- `docker/demo/run_demo.sh`: starts roscore, `docker/demo/demo_headless.launch` (demo launch files
  without RViz/marker), optionally loads `example/example_map.esdf`, then runs
  `docker/demo/demo_client.py`, which sends the targets in `docker/demo/targets_<mode>.yaml` and
  reports convergence time, final pose error, max |ZMP| and (collision mode) min clearance;
  ends with `[demo] OVERALL RESULT: PASS|FAIL`.
- `DEMO_MODE=all(default)|tracking|collision`, `DEMO_TASK=task.info|task_nostab.info|task_nocoll.info`
  (ablations generated in the image: stability constraint off / collision cost weight 0),
  `DEMO_EXT_FORCE="[0, 0, 300]"` (constant end-effector force in EE frame, to exercise the ZMP
  constraint), `DEMO_MIN_CLEARANCE` (collision pass threshold, default -0.05 m).
- CPU only; no GPU needed.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/leggedrobotics__perceptive_mpc:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/leggedrobotics__perceptive_mpc:demo osrr/leggedrobotics__perceptive_mpc:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
