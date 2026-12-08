#!/usr/bin/env python3
import sys, csv, numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle
f, out, title = sys.argv[1], sys.argv[2], sys.argv[3]
rows = [r for r in csv.DictReader(open(f))]
x = np.array([float(r['x']) for r in rows]); y = np.array([float(r['y']) for r in rows]); t = np.array([float(r['t']) for r in rows])
fig, ax = plt.subplots(figsize=(8, 5), dpi=150)
for cx, cy, hx, hy in [(0,3,5,0.05),(0,-3,5,0.05),(5,0,0.05,3),(-5,0,0.05,3)]:
    ax.add_patch(Rectangle((cx-hx, cy-hy), 2*hx, 2*hy, color='#666666'))
ax.add_patch(Rectangle((-0.25, 0.5), 0.5, 0.5, color='#999999')); ax.add_patch(Circle((0, -0.75), 0.2, color='#999999'))
sc = ax.scatter(x, y, c=t, s=2, cmap='viridis'); plt.colorbar(sc, label='time [s]')
ax.set_aspect('equal'); ax.set_xlim(-5.3, 5.3); ax.set_ylim(-3.3, 3.3); ax.set_title(title)
fig.tight_layout(); fig.savefig(out)
