#!/usr/bin/env python3
"""Share of the free floor of room_sim swept by the robot's 0.4 m width (5 cm grid)."""
import sys, csv, numpy as np
rows = [r for r in csv.DictReader(open(sys.argv[1]))]
P = np.array([[float(r['x']), float(r['y']), float(r['yaw'])] for r in rows])
xs, ys = np.meshgrid(np.arange(-4.95, 4.95, 0.05), np.arange(-2.95, 2.95, 0.05))
free = ~((np.abs(xs) <= 0.25) & (ys >= 0.5) & (ys <= 1.0)) & ~(np.hypot(xs, ys + 0.75) <= 0.2)
cov = np.zeros_like(free)
for x, y, yaw in P[::2]:
    dx, dy = xs - x, ys - y
    a = dx * np.cos(yaw) + dy * np.sin(yaw); b = -dx * np.sin(yaw) + dy * np.cos(yaw)
    cov |= (np.abs(a) <= 0.1) & (np.abs(b) <= 0.2)
print(f'{sys.argv[1].split("/")[-1]}: covered {100 * (cov & free).sum() / free.sum():.1f} % of the free floor in {P.shape[0] / 10:.0f} s')
