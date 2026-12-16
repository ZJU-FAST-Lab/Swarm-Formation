#!/usr/bin/env python3
"""Headless evaluator for the Swarm-Formation hexagon demo.

Waits for the random-forest map and the odometry of all drones, sends the
start trigger, then samples the swarm at 20 Hz until every drone is within
GOAL_TOL of its goal (or a timeout) and prints the paper's Table I metrics:

* e_sim : formation similarity distance ||L^ - L^_des||_F^2 (Eq. 4), mean over the flight
* e_dist: position error after the best Sim(3) alignment with the desired
          formation (Eq. 37, closed form by Umeyama), mean over the flight
plus collision checks against the ground-truth obstacle cloud and between drones.

The summary is printed as one ``[demo] TRIAL ...`` line and written as JSON to
``$DEMO_OUT_DIR`` (or a temporary directory).
"""
import json
import os
import tempfile

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from scipy.spatial import cKDTree
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2

N = 7
DESIRED = np.array([[0, 0, 0], [1.7321, -1, 0], [0, -2, 0], [-1.7321, -1, 0],
                    [-1.7321, 1, 0], [0, 2, 0], [1.7321, 1, 0]], dtype=float)
STARTS = np.array([[-26.0, 0.0], [-23.4, -1.5], [-26.0, -3.0], [-28.6, -1.5],
                   [-28.6, 1.5], [-26.0, 3.0], [-23.4, 1.5]])
GOALS = np.hstack([STARTS + np.array([52.0, 0.0]), np.full((N, 1), 0.5)])


def snl(p):
    """Symmetric normalised Laplacian with squared-distance weights (Eqs. 1-3)."""
    d2 = ((p[:, None, :] - p[None, :, :]) ** 2).sum(-1)
    deg = d2.sum(1)
    m = -d2 / np.sqrt(np.outer(deg, deg))
    np.fill_diagonal(m, 1.0)
    return m


SNL_DES = snl(DESIRED)


def e_sim(p):
    return float(((snl(p) - SNL_DES) ** 2).sum())


def e_dist(p):
    """min_{s,R,t} sum ||p_des - (s R p + t)||; returns (sum of norms, rms)."""
    mu_c, mu_d = p.mean(0), DESIRED.mean(0)
    xc, xd = p - mu_c, DESIRED - mu_d
    cov = xd.T @ xc / N
    u, sig, vt = np.linalg.svd(cov)
    s_mat = np.eye(3)
    if np.linalg.det(u) * np.linalg.det(vt) < 0:
        s_mat[2, 2] = -1
    rot = u @ s_mat @ vt
    var_c = (xc ** 2).sum() / N
    scale = np.trace(np.diag(sig) @ s_mat) / var_c
    res = DESIRED - (scale * (rot @ p.T).T + (mu_d - scale * rot @ mu_c))
    norms = np.linalg.norm(res, axis=1)
    return float(norms.sum()), float(np.sqrt((norms ** 2).mean()))


class Monitor:
    def __init__(self):
        self.pos = [None] * N
        self.tree = None
        self.subs = [rospy.Subscriber('/drone_%d_visual_slam/odom' % i, Odometry,
                                      self.odom_cb, i, queue_size=1) for i in range(N)]
        self.map_sub = rospy.Subscriber('/map_generator/global_cloud', PointCloud2,
                                        self.map_cb, queue_size=1)
        self.trig_pub = rospy.Publisher('/traj_start_trigger', PoseStamped,
                                        queue_size=1, latch=True)

    def odom_cb(self, msg, i):
        p = msg.pose.pose.position
        self.pos[i] = np.array([p.x, p.y, p.z])

    def map_cb(self, msg):
        if self.tree is None:
            pts = np.array(list(point_cloud2.read_points(msg, ('x', 'y', 'z'), skip_nans=True)))
            self.tree = cKDTree(pts)
            self.n_pts = len(pts)
            rospy.loginfo('[demo] map received: %d points', len(pts))


def main():
    rospy.init_node('formation_monitor')
    timeout = float(rospy.get_param('~timeout', 240.0))
    obs_coll = float(rospy.get_param('~obstacle_collision_dist', 0.1))
    swarm_coll = float(rospy.get_param('~swarm_collision_dist', 0.3))
    goal_tol = float(rospy.get_param('~goal_tol', 1.0))
    label = rospy.get_param('~label', 'trial')
    mon = Monitor()

    t0 = rospy.Time.now()
    while not rospy.is_shutdown() and (mon.tree is None or any(p is None for p in mon.pos)):
        if (rospy.Time.now() - t0).to_sec() > 120:
            rospy.logerr('[demo] map or odometry not received')
            break
        rospy.sleep(0.2)
    rospy.sleep(5.0)  # let the planners finish their start-up wait
    mon.trig_pub.publish(PoseStamped())
    rospy.loginfo('[demo] start trigger sent')

    t_start = rospy.Time.now()
    rate = rospy.Rate(20)
    sims, dists, rms = [], [], []
    min_obs, min_swarm = np.inf, np.inf
    reached_t = [None] * N
    flight_time = None
    while not rospy.is_shutdown():
        t = (rospy.Time.now() - t_start).to_sec()
        p = np.array(mon.pos)
        sims.append(e_sim(p))
        d_sum, d_rms = e_dist(p)
        dists.append(d_sum)
        rms.append(d_rms)
        if mon.tree is not None:
            min_obs = min(min_obs, float(mon.tree.query(p)[0].min()))
        dd = np.linalg.norm(p[:, None] - p[None], axis=-1) + np.eye(N) * 1e9
        min_swarm = min(min_swarm, float(dd.min()))
        for i in range(N):
            if reached_t[i] is None and np.linalg.norm(p[i] - GOALS[i]) < goal_tol:
                reached_t[i] = t
        if all(r is not None for r in reached_t):
            flight_time = max(reached_t)
            break
        if t > timeout:
            break
        rate.sleep()

    n_reached = sum(r is not None for r in reached_t)
    collided = min_obs < obs_coll or min_swarm < swarm_coll
    success = n_reached == N and not collided
    res = dict(label=label, success=success, reached=n_reached,
               flight_time_s=flight_time, e_sim_mean=float(np.mean(sims)),
               e_sim_max=float(np.max(sims)), e_dist_mean=float(np.mean(dists)),
               e_dist_rms_mean=float(np.mean(rms)), min_obstacle_dist=min_obs,
               min_interdrone_dist=min_swarm, samples=len(sims))
    out_dir = os.environ.get('DEMO_OUT_DIR') or tempfile.mkdtemp(prefix='swarm_formation_')
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, '%s.json' % label), 'w') as f:
        json.dump(res, f, indent=1)
    print('[demo] TRIAL %s success=%s reached=%d/%d time=%s e_sim=%.4f e_dist=%.3f m '
          '(rms %.3f m) min_obs=%.2f m min_swarm=%.2f m' % (
              label, success, n_reached, N,
              'n/a' if flight_time is None else '%.1fs' % flight_time,
              res['e_sim_mean'], res['e_dist_mean'], res['e_dist_rms_mean'],
              min_obs, min_swarm), flush=True)
    rospy.signal_shutdown('done')


if __name__ == '__main__':
    main()
