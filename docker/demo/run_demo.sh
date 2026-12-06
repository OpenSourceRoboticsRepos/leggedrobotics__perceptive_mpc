#!/bin/bash
# Headless perceptive_mpc demo (kinematic simulation of the MABI mobile manipulator).
#   DEMO_MODE=tracking            MPC tracks a sequence of end-effector targets (base + arm),
#                        stability (ZMP) soft constraint active  -> launch/demo.launch without RViz
#   DEMO_MODE=collision  loads example/example_map.esdf into voxblox and runs the MPC with the
#                        ESDF collision cost (launch/collision_avoidance_demo.launch without RViz)
#   DEMO_MODE=all        (default) both, one after the other
#   DEMO_TASK=task.info  task file in config/ (task_nostab.info: stability constraint off,
#                        task_nocoll.info: collision cost weight 0; generated in the image)
#   DEMO_MIN_CLEARANCE   collision mode: a target fails if a collision sphere comes closer than
#                        this to a map surface voxel centre (default -0.05 m = one 5 cm voxel; the cost is a soft constraint)
#   DEMO_EXT_FORCE       constant end-effector force [N] in EE frame, e.g. "[0, 0, 150]" (default zero)
#   ROS_MASTER_PORT      default 11311
set -u
source /usr/src/perceptive_mpc_ws/devel/setup.bash
MODE=${DEMO_MODE:-all}
TASK=${DEMO_TASK:-task.info}
EXT_FORCE=${DEMO_EXT_FORCE:-[0, 0, 0]}
PORT=${ROS_MASTER_PORT:-11311}
export ROS_MASTER_URI=http://localhost:${PORT}
export ROS_HOSTNAME=localhost
PKG=$(rospack find perceptive_mpc)
D=/usr/src/perceptive_mpc_ws/src/perceptive_mpc/docker/demo

roscore -p ${PORT} >/tmp/roscore.log 2>&1 &
RC=$!
until rosparam list >/dev/null 2>&1; do sleep 0.5; done

run_one() {
  local mode=$1
  echo "[demo] ===== mode=${mode} task=${TASK} ext_force=${EXT_FORCE} ====="
  local coll=false
  [ "$mode" = collision ] && coll=true
  roslaunch ${D}/demo_headless.launch collision:=${coll} mpc_task_file:=${TASK} ext_force:="${EXT_FORCE}" >/tmp/launch_${mode}.log 2>&1 &
  local LP=$!
  if [ "$mode" = collision ]; then
    # load the bundled ESDF map once voxblox is up (same as scripts/load_map.sh)
    until rosservice list 2>/dev/null | grep -q /voxblox_node/load_map; do sleep 0.5; done
    sleep 2
    rosservice call /voxblox_node/load_map "file_path: '${PKG}/example/example_map.esdf'"
    rosservice call /voxblox_node/publish_pointclouds 2>/dev/null || true
    rosservice call /voxblox_node/publish_map 2>/dev/null || true
  fi
  python ${D}/demo_client.py __name:=demo_client _check_collision:=${coll} \
      _min_clearance_req:=${DEMO_MIN_CLEARANCE:--0.05} _targets:="$(cat ${D}/targets_${mode}.yaml)"
  local rc=$?
  grep -E "MPC|rror|exception|Mpc update failed" /tmp/launch_${mode}.log | grep -v "^\s*$" | tail -5
  kill -INT $LP 2>/dev/null; wait $LP 2>/dev/null
  return $rc
}

RES=0
if [ "$MODE" = all ]; then
  run_one tracking || RES=1
  run_one collision || RES=1
else
  run_one $MODE || RES=1
fi
kill -INT $RC 2>/dev/null; wait $RC 2>/dev/null
if [ $RES = 0 ]; then echo "[demo] OVERALL RESULT: PASS"; else echo "[demo] OVERALL RESULT: FAIL"; fi
exit $RES
