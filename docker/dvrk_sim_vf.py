#!/usr/bin/env python3
"""OSRR replication helper: headless test of the mesh virtual fixture on the dVRK
simulated PSM2 (mtsDerivedIntuitiveResearchKitPSM, KINEMATIC simulation), launched with
  rosrun dvrk_robot dvrk_console_json -t -j share/console-MTMR_KIN_SIMULATED-PSM2Derived_KIN_SIMULATED-TeleopDerived.json

Replaces the GUI steps of the README ("Simulated dVRK") by ROS topics:
  /PSM2/set_simulation true, /console/power_on, /console/home,
  /Transform/skull_to_psm (Skull To PSM transform of slicer-scene/Demo-Scene.mrml;
  enables the constrained motion), then streams /PSM2/servo_cp goals that push 5 mm
  into the skull and slide 20 mm along it, records /PSM2/measured_cp and checks whether
  the tool tip ever crossed the skull surface.  Repeated with the mesh constraint
  disabled (/PSM2/mesh_constraint_status_set false) as a baseline.

usage: dvrk_sim_vf.py <Skull.stl> [trials]
prints "DVRK {json}" lines.
"""
import sys, time, json
import numpy as np
import rospy
from std_msgs.msg import Bool, Empty
from geometry_msgs.msg import PoseStamped, Transform
from crtk_msgs.msg import OperatingState

R_SK = np.array([[-0.969957, 0.173716, -0.17031],
                 [-0.0382713, 0.582395, 0.812004],
                 [0.240246, 0.794128, -0.55825]])
T_SK = np.array([276.218, -90.2836, 83.1379]) * 1e-3
U, _, Vt = np.linalg.svd(R_SK)
R_SK = U @ Vt  # normalize as cisst does (VCT_NORMALIZE / FromNormalized)


def load_stl(path):
    v, n = [], []
    for line in open(path):
        s = line.split()
        if s and s[0] == 'vertex':
            v.append([float(x) for x in s[1:4]])
        elif s and s[0] == 'facet':
            n.append([float(x) for x in s[2:5]])
    T = np.asarray(v).reshape(-1, 3, 3) * 1e-3
    T = T @ R_SK.T + T_SK
    N = np.asarray(n) @ R_SK.T
    return T, N / np.linalg.norm(N, axis=1)[:, None]


def seg_hits(T, p0, p1):
    """indices of triangles crossed by segment p0->p1 (Moller-Trumbore, vectorized)"""
    d = p1 - p0
    e1 = T[:, 1] - T[:, 0]; e2 = T[:, 2] - T[:, 0]
    h = np.cross(d, e2); a = np.einsum('ij,ij->i', e1, h)
    ok = np.abs(a) > 1e-15
    f = np.where(ok, 1.0 / np.where(ok, a, 1.0), 0.0)
    s = p0 - T[:, 0]; u = f * np.einsum('ij,ij->i', s, h)
    q = np.cross(s, e1); v = f * (q @ d); t = f * np.einsum('ij,ij->i', e2, q)
    m = ok & (u >= 0) & (u <= 1) & (v >= 0) & (u + v <= 1) & (t >= 0) & (t <= 1)
    return np.nonzero(m)[0]


RAY = np.array([1.0, 1.1e-3, 1.7e-3]) / np.linalg.norm([1.0, 1.1e-3, 1.7e-3])


def is_inside(T, p):
    """parity of the crossings of a 2 m ray (slightly tilted from +x) with the closed mesh"""
    return len(seg_hits(T, p, p + RAY * 2.0)) % 2 == 1


def _seg_dist(p, a, b):
    ab = b - a
    t = np.clip(np.einsum('ij,ij->i', p - a, ab) / np.maximum(np.einsum('ij,ij->i', ab, ab), 1e-30), 0, 1)
    return np.linalg.norm(p - (a + ab * t[:, None]), axis=1)


def dist_to_mesh(T, p):
    """unsigned distance from point p to the triangle soup T (N,3,3)"""
    a, b, c = T[:, 0], T[:, 1], T[:, 2]
    n = np.cross(b - a, c - a); nn = np.linalg.norm(n, axis=1); n = n / np.maximum(nn, 1e-30)[:, None]
    h = np.einsum('ij,ij->i', p - a, n)
    q = p - n * h[:, None]
    # barycentric test of the projection
    v0, v1, v2 = b - a, c - a, q - a
    d00 = np.einsum('ij,ij->i', v0, v0); d01 = np.einsum('ij,ij->i', v0, v1); d11 = np.einsum('ij,ij->i', v1, v1)
    d20 = np.einsum('ij,ij->i', v2, v0); d21 = np.einsum('ij,ij->i', v2, v1)
    den = np.maximum(d00 * d11 - d01 * d01, 1e-30)
    v = (d11 * d20 - d01 * d21) / den; w = (d00 * d21 - d01 * d20) / den
    inside = (v >= 0) & (w >= 0) & (v + w <= 1)
    P = np.broadcast_to(p, a.shape)
    e = np.minimum(np.minimum(_seg_dist(P, a, b), _seg_dist(P, b, c)), _seg_dist(P, c, a))
    return float(np.min(np.where(inside, np.abs(h), e)))


def quat_from_R(R):
    w = np.sqrt(max(1e-12, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    return np.array([(R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w), (R[1, 0] - R[0, 1]) / (4 * w), w])


class PSM:
    def __init__(self):
        self.cp = None
        self.log = None
        rospy.Subscriber('/PSM2/measured_cp', PoseStamped, self.cb, queue_size=100)
        self.servo = rospy.Publisher('/PSM2/servo_cp', PoseStamped, queue_size=10)

    def cb(self, m):
        p = m.pose.position
        self.cp = m
        if self.log is not None:
            self.log.append((time.time(), np.array([p.x, p.y, p.z])))

    def pos(self):
        p = self.cp.pose.position
        return np.array([p.x, p.y, p.z])

    def send(self, x):
        m = PoseStamped()
        m.header.stamp = rospy.Time.now()
        m.header.frame_id = self.cp.header.frame_id
        m.pose.orientation = self.cp_orientation
        m.pose.position.x, m.pose.position.y, m.pose.position.z = x
        self.servo.publish(m)

    def stream(self, a, b, speed=0.01, rate=100.0):
        """stream servo_cp goals on a straight line a -> b at speed (m/s)"""
        n = max(1, int(np.linalg.norm(b - a) / speed * rate))
        r = rospy.Rate(rate)
        for i in range(1, n + 1):
            self.send(a + (b - a) * i / n)
            r.sleep()


def main():
    stl = sys.argv[1]
    trials = int(sys.argv[2]) if len(sys.argv) > 2 else 3
    rospy.init_node('osrr_dvrk_sim_vf', anonymous=True)
    T, N = load_stl(stl)
    C = T.mean(1)
    psm = PSM()
    state = {}

    def os_cb(m):
        state['state'] = m.state; state['homed'] = m.is_homed
    rospy.Subscriber('/PSM2/operating_state', OperatingState, os_cb)
    pub = lambda t, typ: rospy.Publisher(t, typ, queue_size=1, latch=True)
    p_sim = pub('/PSM2/set_simulation', Bool)
    p_power = pub('/console/power_on', Empty)
    p_home = pub('/console/home', Empty)
    p_tf = pub('/Transform/skull_to_psm', Transform)
    p_mesh = pub('/PSM2/mesh_constraint_status_set', Bool)
    # measured_cp is only published once the arm is homed: power on and home first
    time.sleep(2.0)
    p_sim.publish(Bool(True)); time.sleep(0.5)
    p_power.publish(Empty()); time.sleep(3.0)
    p_home.publish(Empty())
    t0 = time.time()
    while time.time() - t0 < 90 and not (state.get('state') == 'ENABLED' and state.get('homed')):
        time.sleep(0.2)
    print('[dvrk] PSM2 operating state %s homed %s after %.1f s' % (state.get('state'), state.get('homed'), time.time() - t0), flush=True)
    t0 = time.time()
    while psm.cp is None and time.time() - t0 < 30:
        time.sleep(0.2)
    if psm.cp is None:
        print('DVRK {"error": "no /PSM2/measured_cp"}'); return 1
    time.sleep(2.0)
    psm.cp_orientation = psm.cp.pose.orientation
    p0 = psm.pos()
    print('[dvrk] PSM2 homed, tip at %s m (frame %s)' % (np.round(p0, 4), psm.cp.header.frame_id), flush=True)

    # choose trial faces near the home position whose 3 mm-offset start is in free space
    starts = C + N * 3e-3
    order = np.argsort(np.linalg.norm(starts - p0, axis=1))
    chosen = []
    for f in order:
        s = starts[f]
        if len(seg_hits(T, s, s + N[f] * 2.0)) % 2:  # parity: inside
            continue
        if len(seg_hits(T, C[f] + N[f] * 1e-5, s)) or len(seg_hits(T, p0, s)):
            continue
        if any(np.linalg.norm(C[f] - C[g]) < 0.015 for g in chosen):
            continue
        chosen.append(f)
        if len(chosen) == trials:
            break
    rng = np.random.default_rng(0)
    results = []
    enabled = False
    prev_n = None
    for mode in ('vf_on', 'vf_off'):
        for f in chosen:
            n = N[f]; c = C[f]; s = c + n * 3e-3
            r = rng.normal(size=3); tng = r - n * (r @ n); tng /= np.linalg.norm(tng)
            # go to start (free space): retreat along the previous normal first
            if prev_n is not None:
                psm.stream(psm.pos(), psm.pos() + prev_n * 0.01, speed=0.02)
            psm.stream(psm.pos(), s, speed=0.02)
            prev_n = n
            time.sleep(1.0)
            if not enabled:
                tf = Transform()
                tf.translation.x, tf.translation.y, tf.translation.z = T_SK
                q = quat_from_R(R_SK)
                tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w = q
                p_tf.publish(tf)
                time.sleep(1.0)
                enabled = True
            p_mesh.publish(Bool(mode == 'vf_on')); time.sleep(0.5)
            psm.log = []
            g_in = c - n * 5e-3
            psm.stream(s, g_in, speed=0.005)             # push 5 mm into the bone
            time.sleep(1.0)
            psm.stream(g_in, g_in + tng * 0.02, speed=0.005)  # slide 20 mm while pushing
            time.sleep(1.0)
            log = psm.log; psm.log = None
            P = np.array([p for _, p in log])
            depth = 0.0; n_inside = 0
            start_inside = bool(is_inside(T, P[0])) if len(P) else False
            for p in P:
                if is_inside(T, p):
                    n_inside += 1
                    depth = max(depth, dist_to_mesh(T, p))
            dist_goal = float(np.linalg.norm(P[-1] - (g_in + tng * 0.02)))
            surf = float((P[-1] - c) @ n)
            res = dict(mode=mode, face=int(f), samples=len(P), start_inside=start_inside, samples_tip_inside=n_inside,
                       max_penetration_mm=round(depth * 1e3, 3),
                       final_height_above_face_plane_mm=round(surf * 1e3, 3),
                       final_dist_to_goal_mm=round(dist_goal * 1e3, 3))
            print('DVRK ' + json.dumps(res), flush=True)
            results.append(res)
    on = [r for r in results if r['mode'] == 'vf_on']
    off = [r for r in results if r['mode'] == 'vf_off']
    summary = dict(trials=len(on),
                   vf_on_trials_penetrated=sum(r['max_penetration_mm'] > 0.01 for r in on),
                   vf_on_max_penetration_mm=max([r['max_penetration_mm'] for r in on] + [0]),
                   vf_off_trials_penetrated=sum(r['max_penetration_mm'] > 0.01 for r in off),
                   vf_off_max_penetration_mm=max([r['max_penetration_mm'] for r in off] + [0]))
    print('DVRK_SUMMARY ' + json.dumps(summary), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
