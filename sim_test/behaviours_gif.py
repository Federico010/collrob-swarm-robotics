#!/usr/bin/env python3
"""
Animated top view of the single-robot behaviours from the logged ground-truth poses (room_sim).
Usage: python3 sim_test/behaviours_gif.py out.gif "title 1" a.csv "title 2" b.csv ... [--frames 90] [--dark]
Every panel plays its whole run in the same number of frames; its simulated time is shown under it.
"""
import argparse
import csv
import io

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Circle, Polygon, Rectangle
from PIL import Image

p = argparse.ArgumentParser()
p.add_argument('out')
p.add_argument('pairs', nargs='+', help='title csv title csv ...')
p.add_argument('--frames', type=int, default=90, help='frames per run')
p.add_argument('--fps', type=int, default=10)
p.add_argument('--dark', action='store_true')
a = p.parse_args()
runs = []
for title, f in zip(a.pairs[::2], a.pairs[1::2]):
    rows = list(csv.DictReader(open(f)))
    t = np.array([float(r['t']) for r in rows]); t -= t[0]
    runs.append((title, t, np.array([[float(r['x']), float(r['y']), float(r['yaw'])] for r in rows])))
surf, ink, wall, obst, trail, body = (('#191919', '#efefef', '#9c9c9c', '#5a5a5a', '#338ced', '#e76624') if a.dark else
                                      ('#ffffff', '#191919', '#666666', '#b0b0b0', '#257de0', '#f47230'))
frames = []
for f in np.linspace(0, 1, a.frames):
    fig, axes = plt.subplots(1, len(runs), figsize=(4.2 * len(runs), 3.3), dpi=90)
    fig.patch.set_facecolor(surf)
    for ax, (title, t, P) in zip(np.atleast_1d(axes), runs):
        ax.set_facecolor(surf)
        for cx, cy, hx, hy in [(0, 3, 5, 0.05), (0, -3, 5, 0.05), (5, 0, 0.05, 3), (-5, 0, 0.05, 3)]:
            ax.add_patch(Rectangle((cx - hx, cy - hy), 2 * hx, 2 * hy, color=wall))
        ax.add_patch(Rectangle((-0.25, 0.5), 0.5, 0.5, color=obst)); ax.add_patch(Circle((0, -0.75), 0.2, color=obst))
        now = f * t[-1]; k = max(1, np.searchsorted(t, now))
        ax.plot(P[:k, 0], P[:k, 1], color=trail, lw=1.4, alpha=0.8)
        x, y, yaw = P[k - 1]
        c, s = np.cos(yaw), np.sin(yaw)
        corners = [(x + c * u - s * v, y + s * u + c * v) for u, v in [(0.15, 0), (-0.1, 0.2), (-0.1, -0.2)]]
        ax.add_patch(Polygon(corners, color=body, zorder=3))
        ax.set_title(title, color=ink, fontsize=10)
        ax.text(0, -3.45, f't = {now:3.0f} s', ha='center', va='top', color=ink, fontsize=8)
        ax.set_xlim(-5.2, 5.2); ax.set_ylim(-3.9, 3.2); ax.set_aspect('equal'); ax.axis('off')
    fig.tight_layout(pad=1.2)
    buf = io.BytesIO(); fig.savefig(buf, format='png', facecolor=surf); plt.close(fig)
    frames.append(Image.open(buf).convert('P', palette=Image.ADAPTIVE, colors=64))
frames[0].save(a.out, save_all=True, append_images=frames[1:] + [frames[-1]] * a.fps * 2,
               duration=int(1000 / a.fps), loop=0, optimize=True)
print(f'{a.out}: {len(frames)} frames')
