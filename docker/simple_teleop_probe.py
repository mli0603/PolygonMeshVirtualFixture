#!/usr/bin/env python3
"""OSRR replication helper: drive the upstream `rosrun dvrk_mesh_vf simpleTeleop` demo
headless, playing the role of 3D Slicer over OpenIGTLink (port 18944, pyigtl client):
  1. sends the "Skull To PSM" TRANSFORM of slicer-scene/Demo-Scene.mrml (README step
     "In I/O Configuration, select Skull to PSM transformation and click on Send"),
  2. sends POINT "servo_cp" goals (the red sphere, mm) that lie 5 mm / 20 mm *inside* the
     skull, behind the first surface hit on the line from the robot to the skull centroid,
  3. records the robot position (/simple_robot/measured_cp, ROS) and checks whether the
     robot crossed the skull surface.
(The ROS input /simple_robot/servo_cp of simpleTeleop is not usable: its mtsROSBridge is
created without spin and ros::spin() is commented out in main_teleop.cpp.)
Robot starts at (200, 10, 70) mm as in simple_teleop.cpp.

usage: simple_teleop_probe.py <Skull.stl> [depth_mm ...]
"""
import sys, time, json
import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
sys.path.insert(0, __file__.rsplit('/', 1)[0])
from dvrk_sim_vf import seg_hits, load_stl, is_inside, dist_to_mesh, R_SK, T_SK  # noqa: E402
import pyigtl  # noqa: E402


def main():
    T, _ = load_stl(sys.argv[1])  # skull in the PSM frame (m)
    depths = [float(d) for d in sys.argv[2:]] or [5.0, 20.0]
    rospy.init_node('osrr_simple_teleop_probe', anonymous=True)
    pos = {}
    log = []

    def cb(m):
        p = np.array([m.pose.position.x, m.pose.position.y, m.pose.position.z])
        pos['p'] = p
        log.append(p)
    rospy.Subscriber('/simple_robot/measured_cp', PoseStamped, cb, queue_size=1000)
    igtl = pyigtl.OpenIGTLinkClient(host='127.0.0.1', port=18944)
    t0 = time.time()
    while not igtl.is_connected() and time.time() - t0 < 20:
        time.sleep(0.2)
    print('[teleop] OpenIGTLink connected: %s' % igtl.is_connected(), flush=True)
    M = np.eye(4); M[:3, :3] = R_SK; M[:3, 3] = T_SK * 1e3
    igtl.send_message(pyigtl.TransformMessage(M, device_name='Skull To PSM'), wait=True)
    time.sleep(1.0)

    def send_goal(x):
        igtl.send_message(pyigtl.PointMessage(positions=list(x * 1e3), names='servo_cp', device_name='servo_cp'), wait=True)
    t0 = time.time()
    while 'p' not in pos and time.time() - t0 < 30:
        time.sleep(0.1)
    if 'p' not in pos:
        print('TELEOP {"error": "no /simple_robot/measured_cp"}'); return 1
    start = pos['p'].copy()
    centroid = T.reshape(-1, 3).mean(0)
    d = (centroid - start) / np.linalg.norm(centroid - start)
    hits = seg_hits(T, start, centroid)
    # first surface hit along the ray
    e1 = T[hits, 1] - T[hits, 0]; e2 = T[hits, 2] - T[hits, 0]
    nrm = np.cross(e1, e2)
    t_hit = np.einsum('ij,ij->i', nrm, T[hits, 0] - start) / (nrm @ d)
    hit = start + d * t_hit.min()
    print('[teleop] robot start %s mm, first skull surface hit at %.1f mm along the probe line'
          % (np.round(start * 1e3, 1), t_hit.min() * 1e3), flush=True)
    out = []
    for depth in depths:
        goal = hit + d * depth * 1e-3
        log.clear()
        t0 = time.time()
        while time.time() - t0 < 12.0:  # 12.5 mm/s max speed (0.25 mm per 20 ms cycle)
            send_goal(goal); time.sleep(0.05)
        P = np.array(log)
        pen = 0.0; n_in = 0
        for p in P[::2]:
            if is_inside(T, p):
                n_in += 1; pen = max(pen, dist_to_mesh(T, p))
        g_cross = len(seg_hits(T, start, goal))
        final = P[-1]
        res = dict(goal_depth_mm=depth, goal_surface_crossings=g_cross, samples=len(P),
                   samples_tip_inside=n_in, max_penetration_mm=round(pen * 1e3, 4),
                   final_pos_mm=[round(x, 2) for x in final * 1e3],
                   final_dist_to_first_hit_mm=round(float(np.linalg.norm(final - hit)) * 1e3, 3),
                   final_dist_to_surface_mm=round(dist_to_mesh(T, final) * 1e3, 4),
                   final_dist_to_goal_mm=round(float(np.linalg.norm(final - goal)) * 1e3, 3))
        print('TELEOP ' + json.dumps(res), flush=True)
        out.append(res)
        # back to start
        t0 = time.time()
        while time.time() - t0 < 12.0:
            send_goal(start); time.sleep(0.05)
    # the robot must end on the skull surface (< 0.1 mm) without ever going in (> 0.01 mm)
    ok = all(r['max_penetration_mm'] <= 0.01 and r['goal_surface_crossings'] > 0
             and r['final_dist_to_surface_mm'] < 0.1 for r in out)
    igtl.stop()
    print('TELEOP_SUMMARY ' + json.dumps(dict(probes=len(out), ok=ok)), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
