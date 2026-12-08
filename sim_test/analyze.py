#!/usr/bin/env python3
import sys, numpy as np, csv
from collections import defaultdict
f = sys.argv[1]; world = sys.argv[2] if len(sys.argv) > 2 else 'room'
R = defaultdict(list)
for r in csv.DictReader(open(f)):
    R[r['name']].append((float(r['t']), float(r['x']), float(r['y']), float(r['yaw'])))
def obstacles(world):
    if world == 'room':   # walls as boxes (cx,cy,hx,hy), cylinder, box
        return [(0,3,5,0.05),(0,-3,5,0.05),(5,0,0.05,3),(-5,0,0.05,3),(0,0.75,0.25,0.25)], [(0,-0.75,0.2)]
    return [(0,6,10,0.05),(0,-6,10,0.05),(10,0,0.05,6),(-10,0,0.05,6)], []
boxes, cyls = obstacles(world)
def clearance(x, y, yaw):
    # robot footprint 0.2 (x, forward) x 0.4 (y) -> sample its outline, min distance to obstacles (negative = touching/penetrating)
    c, s = np.cos(yaw), np.sin(yaw)
    pts = [(x + c*a - s*b, y + s*a + c*b) for a in (-0.1, 0.1) for b in np.linspace(-0.2, 0.2, 5)] + \
          [(x + c*a - s*b, y + s*a + c*b) for a in np.linspace(-0.1, 0.1, 3) for b in (-0.2, 0.2)]
    d = 1e9
    for px, py in pts:
        for cx, cy, hx, hy in boxes:
            dx, dy = max(abs(px-cx)-hx, 0), max(abs(py-cy)-hy, 0)
            inside = abs(px-cx) < hx and abs(py-cy) < hy
            d = min(d, -0.0 if inside else np.hypot(dx, dy))
        for cx, cy, r in cyls:
            d = min(d, np.hypot(px-cx, py-cy) - r)
    return d
for n, rows in R.items():
    a = np.array(rows); t = a[:,0]
    v = np.hypot(np.diff(a[:,1]), np.diff(a[:,2])) / np.maximum(np.diff(t), 1e-3)
    w = np.abs(np.angle(np.exp(1j*np.diff(a[:,3])))) / np.maximum(np.diff(t), 1e-3)
    cl = np.array([clearance(*r[1:]) for r in rows])
    still = (v < 0.02) & (w < 0.05)
    # longest still interval
    best = cur = 0.0
    for i, s_ in enumerate(still):
        cur = cur + (t[i+1]-t[i]) if s_ else 0.0; best = max(best, cur)
    dist = np.sum(np.hypot(np.diff(a[:,1]), np.diff(a[:,2])))
    print(f'{n}: {t[-1]:.0f} s, path {dist:.1f} m, min clearance {cl.min()*100:.1f} cm, time within 2 cm of an obstacle {np.sum(cl<0.02)*0.1:.0f} s, longest motionless {best:.0f} s, end ({a[-1,1]:.2f},{a[-1,2]:.2f})')
