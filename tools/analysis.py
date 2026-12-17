"""Analyse the logged runs: per-exercise metrics (metrics.json) and figures."""
import csv
import json
import os
import re
import sys

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from models import FK, DOF, jacobian, rot_err, quat_to_R  # noqa: E402

S = os.path.dirname(os.path.abspath(__file__))
FIG = os.path.join(S, 'report', 'figures')
os.makedirs(FIG, exist_ok=True)
ROBOTS = ['kr16', 'turret', 'ur10']
NAMES = {'kr16': 'KUKA KR16', 'turret': 'Turret (RRP)', 'ur10': 'UR-10'}
COL = {'kr16': '#d9480f', 'turret': '#1c7ed6', 'ur10': '#5c940d'}
plt.rcParams.update({'font.size': 9, 'axes.grid': True, 'grid.alpha': 0.3,
                     'figure.dpi': 150, 'savefig.bbox': 'tight'})


def load(robot):
    rows = list(csv.DictReader(open(f'{S}/runs/{robot}/log.csv')))
    n = DOF[robot]
    data = []
    for r in rows:
        try:
            q = [float(r[f'q{i+1}']) for i in range(n)]
        except ValueError:
            continue
        d = dict(t=float(r['t']), mode=r['mode'], q=np.array(q),
                 p=np.array([float(r[c]) for c in 'xyz']),
                 R=quat_to_R(*[float(r[c]) for c in ('qx', 'qy', 'qz', 'qw')]))
        if r['tx']:
            d['pt'] = np.array([float(r[c]) for c in ('tx', 'ty', 'tz')])
            d['Rt'] = quat_to_R(*[float(r[c]) for c in ('tqx', 'tqy', 'tqz', 'tqw')])
        data.append(d)
    events = []
    for line in open(f'{S}/runs/{robot}/events.csv'):
        t, e = line.strip().split(',', 1)
        events.append((float(t), e))
    return data, events


def window(events, start_pred, end_pred=None):
    t0 = next(t for t, e in events if start_pred(e))
    later = [t for t, e in events if t > t0 and (end_pred(e) if end_pred else e.startswith('mode'))]
    return t0, (later[0] if later else 1e9)


# ---------------------------------------------------------------- Ex1
def ex1(robot):
    txt = open(f'{S}/runs/{robot}/control.log').read()
    comp = re.findall(r'Computed:\s+t = ([^/]+)/ RPY = (.+)', txt)
    gt = re.findall(r'Ground truth: t = ([^/]+)/ RPY = (.+)', txt)
    errs_t, errs_r = [], []
    for (ct, cr), (gt_t, gr) in zip(comp, gt):
        a = np.array(ct.split(), float)
        b = np.array(gt_t.split(), float)
        errs_t.append(np.abs(a - b).max())
        ra, rb = np.array(cr.split(), float), np.array(gr.split(), float)
        d = np.abs((ra - rb + np.pi) % (2 * np.pi) - np.pi)
        errs_r.append(d.max())
    e = np.maximum(errs_t, errs_r)
    exact = e < 1e-6
    return dict(pairs=len(comp), exact=int(exact.sum()),
                max_err_exact=float(e[exact].max()) if exact.any() else None)


# ---------------------------------------------------------------- Ex2
def ex2(robot, data, events):
    out = {}
    tw = [(t, e) for t, e in events if e.startswith('twist')]
    for (t0, e0), (t1, _) in zip(tw[::2], tw[1::2]):
        axis, val = e0.split()[1], float(e0.split()[2])
        seg = [d for d in data if t0 + 0.4 <= d['t'] <= t1]
        a, b = seg[0], seg[-1]
        dt = b['t'] - a['t']
        R0 = a['R']
        dp_tool = R0.T @ (b['p'] - a['p'])           # displacement in the start tool frame
        dth = rot_err(R0.T @ b['R'])                  # rotation in the start tool frame
        k = 'xyz'.index(axis[1])
        if axis[0] == 'v':
            achieved = dp_tool[k] / dt
            cross = np.linalg.norm(np.delete(dp_tool, k)) / max(abs(dp_tool[k]), 1e-9)
            out[axis] = dict(cmd=val, achieved=float(achieved), ratio=float(achieved / val),
                             off_axis=float(cross), rot_deg=float(np.degrees(np.linalg.norm(dth))))
        else:
            achieved = dth[k] / dt
            out[axis] = dict(cmd=val, achieved=float(achieved), ratio=float(achieved / val),
                             tip_drift_mm=float(1000 * np.linalg.norm(b['p'] - a['p'])))
    return out


# ---------------------------------------------------------------- targets
def target_segments(data, mode):
    seg = [d for d in data if d['mode'] == mode and 'pt' in d]
    out, cur = [], []
    for d in seg:
        if cur and (np.linalg.norm(d['pt'] - cur[-1]['pt']) > 1e-6 or
                    np.linalg.norm(rot_err(cur[-1]['Rt'].T @ d['Rt'])) > 1e-6):
            out.append(cur)
            cur = []
        cur.append(d)
    if cur:
        out.append(cur)
    return out


def errors(seg):
    t = np.array([d['t'] - seg[0]['t'] for d in seg])
    ep = np.array([np.linalg.norm(d['p'] - d['pt']) for d in seg])
    er = np.array([np.linalg.norm(rot_err(d['Rt'].T @ d['R'])) for d in seg])
    return t, ep, er


def path_dev(seg):
    """Max distance of the tool path from the chord start->target (mm), path length ratio."""
    P = np.array([d['p'] for d in seg])
    a, b = P[0], seg[0]['pt']
    chord = np.linalg.norm(b - a)
    if chord < 1e-4:
        return 0.0, 1.0, chord
    u = (b - a) / chord
    rel = P - a
    dev = np.linalg.norm(rel - np.outer(rel @ u, u), axis=1).max()
    length = np.linalg.norm(np.diff(P, axis=0), axis=1).sum()
    return 1000 * dev, length / chord, chord


def settle(t, e, tol):
    idx = np.where(e > tol)[0]
    if len(idx) == 0:
        return 0.0
    return float(t[idx[-1] + 1]) if idx[-1] + 1 < len(t) else None


def p2p(robot, data):
    res = {}
    for mode in ('p2p_direct', 'p2p_interp', 'p2p_line', 'p2p_vel'):
        segs = target_segments(data, mode)[1:]  # skip the partial first one
        rows = []
        for s in segs:
            if len(s) < 20:
                continue
            t, ep, er = errors(s)
            dev, ratio, chord = path_dev(s)
            rows.append(dict(final_pos_mm=float(1000 * ep[-1]), final_rot_deg=float(np.degrees(er[-1])),
                             settle_1mm=settle(t, ep, 1e-3), dev_mm=float(dev), len_ratio=float(ratio),
                             chord_mm=float(1000 * chord), dur=float(t[-1])))
        res[mode] = rows
    return res


# ---------------------------------------------------------------- Ex6 gain
def ex6(robot, data, events):
    tg = [t for t, e in events if e.startswith('lambda 5')][0]
    out = {}
    for name, sel in (('lam2', lambda d: d['t'] < tg), ('lam5', lambda d: d['t'] >= tg)):
        sub = [d for d in data if sel(d)]
        segs = target_segments(sub, 'p2p_vel')
        segs = [s for s in segs[1:] if len(s) > 30]
        curves = [errors(s) for s in segs]
        out[name] = curves
    return out


def fit_tau(t, e):
    m = (e > 0.05 * e[0]) & (e < 0.9 * e[0]) & (t < 3)
    if m.sum() < 4:
        return None
    k = np.polyfit(t[m], np.log(e[m]), 1)[0]
    return float(-k)


# ---------------------------------------------------------------- analysis: singularities
def kr16_singular_factors(q):
    """Factors of det J for the KR16 (from the decoupled spherical wrist)."""
    a2, a3, a4, r4 = 0.26, 0.68, 0.035, 0.67
    th3 = q[2] + np.pi / 2
    elbow = a3 * (r4 * np.cos(th3) - a4 * np.sin(th3))          # forearm normal to upper arm
    wrist = np.sin(q[4])
    return elbow, wrist


def singular_table():
    rng = np.random.default_rng(0)
    out = {}
    # KR16: det J (6x6, tool point) vs factors
    ratios, Ws = [], []
    for _ in range(400):
        q = rng.uniform(-2, 2, 6)
        J = jacobian('kr16', q)
        d = np.linalg.det(J)
        Pw = FK['kr16'](q) @ np.linalg.inv(np.eye(4))
        Ws.append(d)
        # shoulder factor: horizontal distance from axis 1 minus a2 ... computed numerically:
        Jw = np.zeros((3, 3))
        eps = 1e-7
        from models import kr16_frames
        p0 = kr16_frames(q)[-1][:3, 3]
        for i in range(3):
            dq = q.copy(); dq[i] += eps
            Jw[:, i] = (kr16_frames(dq)[-1][:3, 3] - p0) / eps
        dw = np.linalg.det(Jw)
        ratios.append(abs(d) / max(abs(dw * np.sin(q[4])), 1e-12))
    out['kr16_ratio_spread'] = [float(np.min(ratios)), float(np.max(ratios))]
    # UR10: det J vs -a3 a4 s3 s5 A (Hawkins form)
    a3, a4, d5 = 0.612, 0.5723, 0.1157
    rr = []
    for _ in range(400):
        q = rng.uniform(-3, 3, 6)
        d = np.linalg.det(jacobian('ur10', q))
        A = a3 * np.cos(q[1]) + a4 * np.cos(q[1] + q[2]) - d5 * np.sin(q[1] + q[2] + q[3])
        f = a3 * a4 * np.sin(q[2]) * np.sin(q[4]) * A
        if abs(f) > 1e-3:
            rr.append(d / f)
    out['ur10_ratio'] = [float(np.min(rr)), float(np.max(rr))]
    # Turret: det of linear 3x3 at wrist vs -q3^2 s2 (wrist = q3, tool = q3+d)
    tt = []
    for _ in range(400):
        q = np.array([rng.uniform(-3, 3), rng.uniform(-1.2, 1.2), rng.uniform(0.005, 0.04)])
        Jv = jacobian('turret', q)[:3]
        f = -((q[2] + 0.1) ** 2) * np.sin(q[1])
        tt.append(np.linalg.det(Jv) / f)
    out['turret_ratio'] = [float(np.min(tt)), float(np.max(tt))]
    # start configurations
    out['kr16_q0_sigma_min'] = float(np.linalg.svd(jacobian('kr16', np.zeros(6)), compute_uv=False)[-1])
    out['ur10_q0_sigma_min'] = float(np.linalg.svd(jacobian('ur10', np.zeros(6)), compute_uv=False)[-1])
    out['turret_q0_sigma_min'] = float(np.linalg.svd(jacobian('turret', np.array([0, 0, 0.02])), compute_uv=False)[-1])
    return out


# ---------------------------------------------------------------- numerical IK solution count
LIMITS = {
    'kr16': (np.array([-3.2289, -2.7053, -2.2689, -6.1087, -2.2689, -6.1087]),
             np.array([3.2289, 0.6109, 2.6878, 6.1087, 2.2689, 6.1087])),
    'ur10': (np.full(6, -2 * np.pi), np.full(6, 2 * np.pi)),
}


def newton_ik(robot, Md, q, iters=60):
    for _ in range(iters):
        M = FK[robot](q)
        e = np.concatenate([Md[:3, 3] - M[:3, 3], M[:3, :3] @ rot_err(M[:3, :3].T @ Md[:3, :3])])
        if np.linalg.norm(e) < 1e-10:
            return q, True
        J = jacobian(robot, q)
        q = q + np.linalg.lstsq(J, e, rcond=None)[0]
    return q, np.linalg.norm(e) < 1e-8


def ik_count(robot, n_pose=150, n_seed=48, seed=1):
    rng = np.random.default_rng(seed)
    counts = []
    for _ in range(n_pose):
        if robot == 'kr16':
            lo, hi = LIMITS['kr16']
            q0 = rng.uniform(np.maximum(lo, -np.pi), np.minimum(hi, np.pi))
        else:
            q0 = rng.uniform(-np.pi, np.pi, 6)
        Md = FK[robot](q0)
        sols = []
        for _ in range(n_seed):
            q, ok = newton_ik(robot, Md, rng.uniform(-np.pi, np.pi, 6))
            if not ok:
                continue
            q = (q + np.pi) % (2 * np.pi) - np.pi       # wrap to (-pi, pi]
            if not any(np.abs(((q - s) + np.pi) % (2 * np.pi) - np.pi).max() < 1e-4 for s in sols):
                sols.append(q)
        counts.append(len(sols))
    vals, cnt = np.unique(counts, return_counts=True)
    return {int(v): int(c) for v, c in zip(vals, cnt)}


# ---------------------------------------------------------------- figures
def fig_ex2(all_ex2):
    fig, axes = plt.subplots(1, 3, figsize=(9, 2.4), sharey=True)
    for ax, r in zip(axes, ROBOTS):
        keys = list(all_ex2[r].keys())
        ratios = [all_ex2[r][k]['ratio'] for k in keys]
        ax.bar(keys, ratios, color=COL[r])
        ax.axhline(1, color='k', lw=0.8, ls='--')
        ax.set_title(NAMES[r])
        for i, v in enumerate(ratios):
            ax.text(i, v + 0.03, f'{v:.2f}', ha='center', fontsize=8)
    axes[0].set_ylabel('achieved / commanded')
    fig.suptitle('Exercise 2: tool-frame velocity achieved along the commanded axis', fontsize=10)
    fig.savefig(f'{FIG}/ex2_ratio.png')
    plt.close(fig)


def fig_paths(robot, data):
    """Tool path for one transition in Ex4 (joint interpolation) vs Ex5 (straight line)."""
    fig = plt.figure(figsize=(4.2, 3.4))
    ax = fig.add_subplot(projection='3d')
    for mode, c, lab in (('p2p_interp', '#e8590c', 'Ex4 joint interpolation'),
                         ('p2p_line', '#1971c2', 'Ex5 straight line'),
                         ('p2p_vel', '#2f9e44', 'Ex6 velocity (λ=2)')):
        segs = [s for s in target_segments(data, mode)[1:] if len(s) > 20]
        if not segs:
            continue
        P = np.array([d['p'] for d in segs[0]])
        ax.plot(P[:, 0], P[:, 1], P[:, 2], color=c, lw=1.6, label=lab)
        ax.scatter(*P[0], color=c, s=10)
        ax.scatter(*segs[0][0]['pt'], color='k', marker='x', s=30)
    ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]'); ax.set_zlabel('z [m]')
    ax.set_title(NAMES[robot], fontsize=10)
    ax.legend(fontsize=7, loc='upper left')
    fig.savefig(f'{FIG}/paths_{robot}.png')
    plt.close(fig)


def fig_ex6(all6):
    fig, axes = plt.subplots(2, 3, figsize=(9.5, 4.6))
    for j, r in enumerate(ROBOTS):
        for name, ls, lab in (('lam2', '-', 'λ = 2'), ('lam5', '--', 'λ = 5')):
            for k, (t, ep, er) in enumerate(all6[r][name][:2]):
                axes[0, j].semilogy(t, np.maximum(ep * 1000, 1e-2), ls, color=COL[r], alpha=0.9 - 0.35 * k,
                                    label=lab if k == 0 else None)
                axes[1, j].semilogy(t, np.maximum(np.degrees(er), 1e-3), ls, color=COL[r], alpha=0.9 - 0.35 * k)
        lam = 2
        tt = np.linspace(0, 4, 50)
        e0 = all6[r]['lam2'][0][1][0] * 1000
        if e0 > 1:
            axes[0, j].semilogy(tt, e0 * np.exp(-lam * tt), ':', color='k', lw=0.8, label='ideal e₀e^(−2t)')
        axes[0, j].set_title(NAMES[r])
        axes[0, j].set_ylim(1e-2, 2e3)
        axes[1, j].set_ylim(1e-3, 3e2)
        axes[1, j].set_xlabel('time since target switch [s]')
        axes[0, j].legend(fontsize=7)
    axes[0, 0].set_ylabel('position error [mm]')
    axes[1, 0].set_ylabel('orientation error [deg]')
    fig.suptitle('Exercise 6: pose error after each target switch (logged)', fontsize=10)
    fig.savefig(f'{FIG}/ex6_convergence.png')
    plt.close(fig)


def fig_timelaws():
    x = np.linspace(0, 1, 400)
    laws = {'cubic (my Ex4)': (3 * x**2 - 2 * x**3, 6 * x - 6 * x**2, 6 - 12 * x),
            'quintic': (10 * x**3 - 15 * x**4 + 6 * x**5, 30 * x**2 - 60 * x**3 + 30 * x**4,
                        60 * x - 180 * x**2 + 120 * x**3)}
    fig, axes = plt.subplots(1, 3, figsize=(9, 2.3))
    for name, (p, v, a) in laws.items():
        for ax, y in zip(axes, (p, v, a)):
            ax.plot(x, y, label=name)
    # trapezoid with same duration and peak velocity 1.5 (accel time 1/3)
    ta = 1 / 3
    vt = np.where(x < ta, x / ta * 1.5, np.where(x > 1 - ta, (1 - x) / ta * 1.5, 1.5))
    at = np.where(x < ta, 4.5, np.where(x > 1 - ta, -4.5, 0))
    pt = np.cumsum(vt) * (x[1] - x[0])
    for ax, y in zip(axes, (pt, vt, at)):
        ax.plot(x, y, label='trapezoid (v̇ steps)')
    for ax, t in zip(axes, ('position p(x)', 'velocity p\'(x)', 'acceleration p\'\'(x)')):
        ax.set_title(t)
        ax.set_xlabel('x = t / t_f')
    axes[2].legend(fontsize=7)
    fig.savefig(f'{FIG}/timelaws.png')
    plt.close(fig)


def main():
    metrics = {}
    all_ex2, all6 = {}, {}
    for r in ROBOTS:
        data, events = load(r)
        m = {'ex1': ex1(r), 'ex2': ex2(r, data, events), 'p2p': p2p(r, data)}
        all_ex2[r] = m['ex2']
        all6[r] = ex6(r, data, events)
        m['ex6'] = {}
        for name in ('lam2', 'lam5'):
            taus = [fit_tau(t, e) for t, e, _ in all6[r][name]]
            m['ex6'][name] = dict(tau=[x for x in taus if x],
                                  final_mm=[float(1000 * e[-1]) for _, e, _ in all6[r][name]],
                                  final_deg=[float(np.degrees(o[-1])) for _, _, o in all6[r][name]])
        txt = open(f'{S}/runs/{r}/control.log').read()
        m['ex4_tf'] = sorted(set(round(float(x), 3) for x in re.findall(r'duration: ([\d.]+)', txt)))
        m['scaling_msgs'] = txt.count('scaling v')
        qs = np.array([d['q'] for d in data if d['mode'] == 'p2p_vel'])
        m['ex6_qrange'] = [[float(qs[:, i].min()), float(qs[:, i].max())] for i in range(qs.shape[1])]
        metrics[r] = m
        fig_paths(r, data)
    fig_ex2(all_ex2)
    fig_ex6(all6)
    fig_timelaws()
    metrics['singular'] = singular_table()
    prev = os.path.join(S, 'report', 'metrics_prev.json')
    if os.path.exists(prev) and 'ik_count' in json.load(open(prev)):
        metrics['ik_count'] = json.load(open(prev))['ik_count']   # slow; reuse
    else:
        metrics['ik_count'] = {r: ik_count(r) for r in ('kr16', 'ur10')}
    json.dump(metrics, open(f'{S}/report/metrics.json', 'w'), indent=1)
    print(json.dumps(metrics, indent=1)[:6000])


if __name__ == '__main__':
    main()
