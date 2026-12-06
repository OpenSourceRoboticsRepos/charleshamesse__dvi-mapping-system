#!/usr/bin/env python3
"""Compare recorded odometry topics against the synthetic ground truth (ATE after SE3 alignment)."""
import argparse
import sys
import numpy as np
import rosbag


def umeyama(src, dst):
    mu_s, mu_d = src.mean(0), dst.mean(0)
    S = (dst - mu_d).T @ (src - mu_s) / len(src)
    U, _, Vt = np.linalg.svd(S)
    D = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        D[2, 2] = -1
    R = U @ D @ Vt
    return R, mu_d - R @ mu_s


def load(bagfile, topic):
    t, p = [], []
    with rosbag.Bag(bagfile) as b:
        for _, m, _ in b.read_messages(topics=[topic]):
            t.append(m.header.stamp.to_sec())
            pp = m.pose.pose.position
            p.append([pp.x, pp.y, pp.z])
    return np.array(t), np.array(p)


def evaluate(name, t, p, gt_t, gt_p):
    if len(t) < 10:
        print('[eval] %-28s only %d poses' % (name, len(t)))
        return None
    # keep last estimate per stamp, match to GT stamps within 2 ms
    d = {}
    for ti, pi in zip(t, p):
        d[round(ti, 3)] = pi
    idx, est = [], []
    for ti, pi in d.items():
        j = np.argmin(np.abs(gt_t - ti))
        if abs(gt_t[j] - ti) < 0.002 and np.all(np.isfinite(pi)):
            idx.append(j)
            est.append(pi)
    idx = np.array(idx)
    est = np.array(est)
    o = np.argsort(idx)
    idx, est = idx[o], est[o]
    gt = gt_p[idx]
    R, tr = umeyama(est, gt)
    al = est @ R.T + tr
    err = np.linalg.norm(al - gt, axis=1)
    L = np.sum(np.linalg.norm(np.diff(gt, axis=0), axis=1))
    Le = np.sum(np.linalg.norm(np.diff(est, axis=0), axis=1))
    res = dict(n=len(idx), cover=len(idx) / len(gt_t), ate=np.sqrt(np.mean(err ** 2)), maxe=err.max(),
               L=L, Le=Le, final=err[-1], tspan=gt_t[idx[-1]] - gt_t[idx[0]])
    print('[eval] %-28s poses=%4d (%.0f%% of frames, %.1f s)  GT length=%.2f m  est length=%.2f m  '
          'ATE RMSE=%.3f m  max=%.3f m  final=%.3f m' % (name, res['n'], 100 * res['cover'], res['tspan'], L, Le,
                                                         res['ate'], res['maxe'], res['final']))
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bag', required=True)
    ap.add_argument('--gt', required=True)
    ap.add_argument('--max_ate', type=float, default=0.15)
    ap.add_argument('--min_cover', type=float, default=0.7)
    a = ap.parse_args()
    g = np.load(a.gt)
    gt_t, gt_p = g['t'], g['p']
    results = {}
    for name, topic in [('dvi_ms (/vilain_odometry)', '/vilain_odometry'),
                        ('VINS-Mono (/vins_estimator/odometry)', '/vins_estimator/odometry')]:
        t, p = load(a.bag, topic)
        results[topic] = evaluate(name, t, p, gt_t, gt_p)
    r = results['/vilain_odometry']
    ok = r is not None and r['cover'] >= a.min_cover and r['ate'] <= a.max_ate
    print('[demo] dvi_ms ATE RMSE %s m over %s m (thresholds: ATE <= %.2f m, coverage >= %.0f%%)' % (
        '%.3f' % r['ate'] if r else '-', '%.1f' % r['L'] if r else '-', a.max_ate, 100 * a.min_cover))
    print('[demo] RESULT: %s' % ('PASS' if ok else 'FAIL'))
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
