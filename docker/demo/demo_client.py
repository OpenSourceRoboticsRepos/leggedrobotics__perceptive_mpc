#!/usr/bin/env python
"""Headless client for the perceptive_mpc kinematic simulation.

Replaces the RViz interactive marker: sends a sequence of end-effector pose targets to
/perceptive_mpc/desired_end_effector_pose and measures how the MPC (whose optimal state is
fed back as the observation, as in the upstream KinematicSimulation) tracks them:
convergence time, final position/orientation error, base travel, ZMP distance from the base
centre (support circle radius 0.3 m in config/task.info) and, if an ESDF map is loaded, the
minimum distance between the collision spheres on the arm and the obstacles.
Prints one line per target and a final "[demo] RESULT: PASS|FAIL".
"""
import math
import sys
import threading

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped, PointStamped
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import MarkerArray
import sensor_msgs.point_cloud2 as pc2

lock = threading.Lock()
state = {'ee': None, 'zmp': None, 'com': None, 'markers': None, 'esdf': None, 'n_ee': 0}


def ee_cb(msg):
    with lock:
        state['ee'] = msg.pose
        state['n_ee'] += 1


def zmp_cb(msg):
    with lock:
        state['zmp'] = (msg.point.x, msg.point.y)


def com_cb(msg):
    with lock:
        state['com'] = (msg.point.x, msg.point.y)


def markers_cb(msg):
    pts = [(m.pose.position.x, m.pose.position.y, m.pose.position.z, 0.5 * m.scale.x) for m in msg.markers]
    with lock:
        state['markers'] = np.array(pts) if pts else None


def esdf_cb(msg):
    arr = np.array(list(pc2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)))
    if arr.size:
        with lock:
            state['esdf'] = arr


def quat_angle(q1, q2):
    d = abs(q1.x * q2.x + q1.y * q2.y + q1.z * q2.z + q1.w * q2.w)
    return 2.0 * math.acos(min(1.0, d))


def min_clearance():
    """Distance between the collision spheres and the nearest surface voxel of the map
    (sphere centre to voxel centre minus sphere radius; negative = sphere penetrates)."""
    with lock:
        m, esdf = state['markers'], state['esdf']
    if m is None or esdf is None:
        return None
    occ = esdf
    if occ.shape[0] == 0:
        return None
    best = float('inf')
    for p in m:
        d = np.sqrt(((occ - p[:3]) ** 2).sum(axis=1)).min() - p[3]
        best = min(best, d)
    return best


def main():
    rospy.init_node('demo_client')
    targets = rospy.get_param('~targets')
    pos_tol = rospy.get_param('~pos_tol', 0.05)
    ang_tol = rospy.get_param('~ang_tol', 0.1)
    timeout = rospy.get_param('~timeout_per_target', 40.0)
    startup_timeout = rospy.get_param('~startup_timeout', 900.0)
    support_radius = rospy.get_param('~support_radius', 0.3)
    check_collision = rospy.get_param('~check_collision', False)
    min_clearance_req = rospy.get_param('~min_clearance_req', -1e9)

    rospy.Subscriber('/measured_end_effector_pose', PoseStamped, ee_cb)
    rospy.Subscriber('/perceptive_mpc/zmp', PointStamped, zmp_cb)
    rospy.Subscriber('/perceptive_mpc/com', PointStamped, com_cb)
    rospy.Subscriber('/perceptive_mpc/collision_points', MarkerArray, markers_cb)
    rospy.Subscriber('/voxblox_node/surface_pointcloud', PointCloud2, esdf_cb)
    pub = rospy.Publisher('/perceptive_mpc/desired_end_effector_pose', PoseStamped, queue_size=1, latch=True)

    rospy.loginfo('[demo] waiting for the MPC (CppAD code generation can take several minutes) ...')
    t0 = rospy.Time.now()
    while not rospy.is_shutdown() and state['n_ee'] < 5:
        if (rospy.Time.now() - t0).to_sec() > startup_timeout:
            print('[demo] RESULT: FAIL (no end-effector pose within %.0f s)' % startup_timeout)
            sys.stdout.flush()
            return 1
        rospy.sleep(0.5)
    print('[demo] MPC running after %.1f s; initial EE position: %.3f %.3f %.3f' % (
        (rospy.Time.now() - t0).to_sec(), state['ee'].position.x, state['ee'].position.y, state['ee'].position.z))
    if check_collision:
        t1 = rospy.Time.now()
        while not rospy.is_shutdown() and state['esdf'] is None and (rospy.Time.now() - t1).to_sec() < 60:
            rospy.sleep(0.5)
        print('[demo] map surface voxels received: %s' % (0 if state['esdf'] is None else state['esdf'].shape[0]))
    sys.stdout.flush()

    ok_all = True
    results = []
    for i, t in enumerate(targets):
        goal = PoseStamped()
        goal.header.frame_id = 'odom'
        goal.header.stamp = rospy.Time.now()
        goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = t[0:3]
        goal.pose.orientation.x, goal.pose.orientation.y, goal.pose.orientation.z, goal.pose.orientation.w = t[3:7]
        with lock:
            start = state['ee']
        dist0 = math.sqrt((start.position.x - t[0]) ** 2 + (start.position.y - t[1]) ** 2 + (start.position.z - t[2]) ** 2)
        pub.publish(goal)
        ts = rospy.Time.now()
        conv_time = None
        max_zmp = 0.0
        min_clr = float('inf')
        rate = rospy.Rate(20)
        while not rospy.is_shutdown():
            el = (rospy.Time.now() - ts).to_sec()
            with lock:
                ee, zmp = state['ee'], state['zmp']
            if zmp is not None:
                max_zmp = max(max_zmp, math.hypot(zmp[0], zmp[1]))
            if check_collision:
                c = min_clearance()
                if c is not None:
                    min_clr = min(min_clr, c)
            perr = math.sqrt((ee.position.x - t[0]) ** 2 + (ee.position.y - t[1]) ** 2 + (ee.position.z - t[2]) ** 2)
            aerr = quat_angle(ee.orientation, goal.pose.orientation)
            if conv_time is None and perr < pos_tol and aerr < ang_tol:
                conv_time = el
            if el > timeout or (conv_time is not None and el > conv_time + 2.0):
                break
            rate.sleep()
        ok = conv_time is not None and perr < pos_tol and aerr < ang_tol
        if check_collision and min_clr < min_clearance_req:
            ok = False
        ok_all = ok_all and ok
        line = '[demo] target %d (%.2f, %.2f, %.2f): start dist %.2f m -> final pos err %.4f m, ang err %.4f rad, ' \
               'converged in %s, max |ZMP| %.3f m (support r=%.2f)' % (
                   i + 1, t[0], t[1], t[2], dist0, perr, aerr,
                   ('%.1f s' % conv_time) if conv_time is not None else 'NOT', max_zmp, support_radius)
        if check_collision:
            line += ', min clearance %s' % ('%.3f m' % min_clr if min_clr != float('inf') else 'n/a')
        line += ' -> %s' % ('OK' if ok else 'FAIL')
        print(line)
        sys.stdout.flush()
        results.append(ok)
    print('[demo] %d/%d targets reached' % (sum(results), len(results)))
    print('[demo] RESULT: %s' % ('PASS' if ok_all else 'FAIL'))
    sys.stdout.flush()
    return 0 if ok_all else 1


if __name__ == '__main__':
    sys.exit(main())
