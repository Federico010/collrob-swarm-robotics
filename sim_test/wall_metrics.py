#!/usr/bin/env python3
"""
Wall following quality in room_sim from the logged ground-truth poses:
distance of the robot centre from the nearest outer wall, share of time in the 0.3-0.8 m band after the first wall
is reached, and how much of the room's perimeter was travelled along.
Usage: python3 sim_test/wall_metrics.py out/wall.csv
"""
import csv
import sys

import numpy as np

rows = [r for r in csv.DictReader(open(sys.argv[1]))]
x = np.array([float(r['x']) for r in rows]); y = np.array([float(r['y']) for r in rows])
d = np.minimum.reduce([5 - x, x + 5, 3 - y, y + 3])          # inner faces of the walls at x = +-5, y = +-3
start = int(np.argmax(d < 0.8)) if np.any(d < 0.8) else len(d)
f = d[start:]
band = 100 * np.mean((f > 0.3) & (f < 0.8)) if f.size else 0.0
# perimeter travelled: angle swept around the room centre while near a wall
ang = np.unwrap(np.arctan2(y[start:] / 3, x[start:] / 5)) if f.size else np.zeros(1)
laps = abs(ang[-1] - ang[0]) / (2 * np.pi)
print(f'{sys.argv[1].split("/")[-1]}: first wall after {start / 10:.0f} s; then {band:.0f} % of the time 0.3-0.8 m from a wall '
      f'(median {np.median(f):.2f} m, max {np.max(f):.2f} m); {laps:.2f} laps of the room')
