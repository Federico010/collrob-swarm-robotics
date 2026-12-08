#!/usr/bin/env python3
"""Top view of a logged Gazebo run as frames for a GIF: robots as oriented boxes (0.2 x 0.4 m), colour = near another robot."""
import sys, csv, os, numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Polygon
from collections import defaultdict
f, outdir, title = sys.argv[1], sys.argv[2], sys.argv[3]
world = sys.argv[4] if len(sys.argv) > 4 else 'swarm'
t0, t1, step = (float(sys.argv[5]), float(sys.argv[6]), float(sys.argv[7])) if len(sys.argv) > 7 else (0, 1e9, 1.0)
T = defaultdict(dict)
for r in csv.DictReader(open(f)):
    T[round(float(r['t']), 1)][r['name']] = (float(r['x']), float(r['y']), float(r['yaw']))
ts = [t for t in sorted(T) if t0 <= t <= t1]
os.makedirs(outdir, exist_ok=True)
W, H = (10, 6) if world == 'swarm' else (5, 3)
hist = defaultdict(list); k = 0; next_t = ts[0]
for t in ts:
    for n, p in T[t].items(): hist[n].append(p[:2])
    if t < next_t: continue
    next_t = t + step
    fig, ax = plt.subplots(figsize=(8, 8 * H / W + 0.6), dpi=90)
    fig.patch.set_facecolor('#f4f4f4'); ax.set_facecolor('#ffffff')
    for cx, cy, hx, hy in [(0, H, W, 0.05), (0, -H, W, 0.05), (W, 0, 0.05, H), (-W, 0, 0.05, H)]:
        ax.add_patch(Rectangle((cx - hx, cy - hy), 2 * hx, 2 * hy, color='#555555'))
    if world != 'swarm':
        ax.add_patch(Rectangle((-0.25, 0.5), 0.5, 0.5, color='#999999')); ax.add_patch(plt.Circle((0, -0.75), 0.2, color='#999999'))
    P = T[t]; names = sorted(P); X = np.array([P[n][:2] for n in names])
    for i, n in enumerate(names):
        x, y, yaw = P[n]
        near = len(names) > 1 and np.sort(np.hypot(*(X - X[i]).T))[1] < 1.0
        c, s = np.cos(yaw), np.sin(yaw)
        pts = [(x + c * a - s * b, y + s * a + c * b) for a, b in ((0.1, 0.2), (0.1, -0.2), (-0.1, -0.2), (-0.1, 0.2))]
        h = np.array(hist[n][-60:])
        ax.plot(h[:, 0], h[:, 1], color='#257de0' if not near else '#f47230', lw=0.8, alpha=0.35)
        ax.add_patch(Polygon(pts, closed=True, color='#f47230' if near else '#257de0'))
        ax.plot([x, x + 0.22 * c], [y, y + 0.22 * s], color='#191919', lw=1)
    ax.set_xlim(-W - 0.3, W + 0.3); ax.set_ylim(-H - 0.3, H + 0.3); ax.set_aspect('equal'); ax.axis('off')
    ax.set_title(f'{title}   t = {t:5.0f} s', loc='left', fontsize=11, color='#191919')
    fig.tight_layout(); fig.savefig(f'{outdir}/f_{k:04d}.png', facecolor=fig.get_facecolor()); plt.close(fig); k += 1
print(k, 'frames')
