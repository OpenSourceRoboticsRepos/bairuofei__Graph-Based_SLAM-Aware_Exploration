#!/usr/bin/env python3
"""Watch a running exploration and evaluate it (Docker demo helper, not part of upstream).

Stops after --sim-seconds of simulated time or when the Navigator logs 'Exploration has finished'.
Metrics (paper Table II style): n_pose, average node degree k, APE RMSE (SLAM vs Stage ground truth,
no alignment, as evo_ape default), total time and distance, plus explored free area vs the ground-truth
floor plan and D-opt of the reduced, D-opt-weighted pose-graph Laplacian (paper's reliability measure).
"""
import argparse, json, math, os, sys, time
import numpy as np, yaml, rospy
from PIL import Image
from nav_msgs.msg import OccupancyGrid
from rosgraph_msgs.msg import Log

ap = argparse.ArgumentParser()
ap.add_argument('--map'); ap.add_argument('--robot-position'); ap.add_argument('--sim-seconds', type=float)
ap.add_argument('--suffix'); ap.add_argument('--results'); ap.add_argument('--launch-log')
a = ap.parse_args()
PKG = '/ws/src/cpp_solver'

state = {'map': None, 'finished': None}
def on_map(m): state['map'] = m
def on_log(l):
    if 'Exploration has finished' in l.msg: state['finished'] = 'finished'
    elif 'Exploration has failed' in l.msg and state['finished'] is None: state['finished'] = 'failed'
rospy.init_node('demo_evaluator')
rospy.Subscriber('/map', OccupancyGrid, on_map)
rospy.Subscriber('/rosout_agg', Log, on_log)
while rospy.Time.now().to_sec() == 0 and not rospy.is_shutdown(): time.sleep(0.1)
t0 = rospy.Time.now().to_sec(); w0 = time.time(); last = 0
while not rospy.is_shutdown():
    t = rospy.Time.now().to_sec() - t0
    if t - last >= 60:
        last = t
        m = state['map']
        free = (np.array(m.data) == 0).sum() * m.info.resolution ** 2 if m else 0
        print(f'[demo] sim t={t:6.0f}s wall={time.time()-w0:6.0f}s explored_free={free:7.1f} m^2', flush=True)
    if state['finished'] or t >= a.sim_seconds: break
    time.sleep(0.5)
t_end = rospy.Time.now().to_sec() - t0
stop_reason = state['finished'] or 'time budget'
time.sleep(3)  # let trajectory/g2o files flush

res = {'map': a.map, 'suffix': a.suffix, 'stop_reason': stop_reason, 'sim_time_s': round(t_end, 1),
       'wall_time_s': round(time.time() - w0, 1)}
# Explored area
yml = yaml.safe_load(open(f'{PKG}/world/{a.map}/{a.map}.yaml'))
img = np.array(Image.open(f'{PKG}/world/{a.map}/{yml["image"]}').convert('L')).astype(float)
occ_p = (255 - img) / 255.0
gt_free = (occ_p < yml['free_thresh']).sum() * yml['resolution'] ** 2
m = state['map']
if m:
    d = np.array(m.data); r = m.info.resolution
    res['explored_free_m2'] = round(float((d == 0).sum() * r * r), 1)
    res['explored_known_m2'] = round(float((d >= 0).sum() * r * r), 1)
res['gt_free_m2'] = round(float(gt_free), 1)
if m: res['explored_free_ratio'] = round(res['explored_free_m2'] / gt_free, 3)

def load(p):
    try: return np.loadtxt(p, ndmin=2)
    except Exception: return np.zeros((0, 8))
gt = load(f'{a.results}/gt_traj{a.suffix}.txt'); sl = load(f'{a.results}/slam_traj{a.suffix}.txt')
if len(gt) > 1:
    res['path_length_m'] = round(float(np.linalg.norm(np.diff(gt[:, 1:3], axis=0), axis=1).sum()), 2)
if len(gt) > 1 and len(sl) > 0:
    idx = np.clip(np.searchsorted(gt[:, 0], sl[:, 0]), 1, len(gt) - 1)
    idx = np.where(np.abs(gt[idx - 1, 0] - sl[:, 0]) < np.abs(gt[idx, 0] - sl[:, 0]), idx - 1, idx)
    ok = np.abs(gt[idx, 0] - sl[:, 0]) < 0.1
    e = np.linalg.norm(gt[idx[ok], 1:3] - sl[ok, 1:3], axis=1)
    res['ape_pairs'] = int(ok.sum())
    if ok.sum():
        res['ape_rmse_m'] = round(float(np.sqrt((e ** 2).mean())), 3)
        res['ape_mean_m'] = round(float(e.mean()), 3); res['ape_max_m'] = round(float(e.max()), 3)
# Pose graph
g2o = f'{a.results}/graph{a.suffix}.g2o'
if os.path.exists(g2o):
    V, E = [], []
    for line in open(g2o):
        s = line.split()
        if not s: continue
        if s[0] == 'VERTEX_SE2': V.append(int(s[1]))
        elif s[0] == 'EDGE_SE2':
            c = list(map(float, s[3:9]))
            C = np.array([[c[0], c[1], c[2]], [c[1], c[3], c[4]], [c[2], c[4], c[5]]])
            E.append((int(s[1]), int(s[2]), C))
    if V:
        ix = {v: i for i, v in enumerate(sorted(V))}; n = len(V)
        res['n_pose'] = n; res['n_edges'] = len(E)
        res['n_loop_edges'] = sum(1 for u, v, _ in E if abs(u - v) > 1)
        res['avg_degree_k'] = round(2 * len(E) / n, 2)
        L = np.zeros((n, n))
        for u, v, C in E:
            if u not in ix or v not in ix: continue
            try: w = np.linalg.det(np.linalg.inv(C)) ** (1 / 3)
            except np.linalg.LinAlgError: continue
            i, j = ix[u], ix[v]
            L[i, i] += w; L[j, j] += w; L[i, j] -= w; L[j, i] -= w
        Lr = L[1:, 1:]
        ev = np.linalg.eigvalsh(Lr); ev = ev[ev > 1e-9]
        if len(ev):
            res['logdet_reduced_laplacian'] = round(float(np.log(ev).sum()), 2)
            res['d_opt_reduced_laplacian'] = round(float(np.exp(np.log(ev).sum() / Lr.shape[0])), 4)
            res['algebraic_connectivity'] = round(float(ev.min()), 6) if len(ev) == Lr.shape[0] else 0.0
json.dump(res, open(f'{a.results}/metrics{a.suffix}.json', 'w'), indent=1)
print('[demo] METRICS ' + json.dumps(res), flush=True)
ok = res.get('explored_free_m2', 0) > 0.2 * gt_free and 'ape_rmse_m' in res and res.get('n_pose', 0) > 10
print('[demo] RESULT: ' + ('PASS' if ok else 'FAIL'), flush=True)
sys.exit(0 if ok else 1)
