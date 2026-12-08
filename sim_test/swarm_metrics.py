#!/usr/bin/env python3
"""Aggregation metrics of a swarm run: clusters = connected components of robots closer than R (centre distance)."""
import sys, csv, numpy as np
from collections import defaultdict
f = sys.argv[1]; R = float(sys.argv[2]) if len(sys.argv) > 2 else 1.0
T = defaultdict(dict)
for r in csv.DictReader(open(f)):
    T[round(float(r['t']), 1)][r['name']] = (float(r['x']), float(r['y']))
ts = sorted(T); out = []
for t in ts:
    P = T[t]; names = sorted(P); n = len(names)
    if n < 2: continue
    X = np.array([P[k] for k in names])
    D = np.hypot(X[:, None, 0] - X[None, :, 0], X[:, None, 1] - X[None, :, 1])
    parent = list(range(n))
    def find(a):
        while parent[a] != a: parent[a] = parent[parent[a]]; a = parent[a]
        return a
    for i in range(n):
        for j in range(i + 1, n):
            if D[i, j] < R: parent[find(i)] = find(j)
    sizes = np.bincount([find(i) for i in range(n)])
    sizes = sizes[sizes > 0]
    wall = np.sum((np.abs(X[:, 0]) > 10 - 0.8) | (np.abs(X[:, 1]) > 6 - 0.8))
    out.append((t, n, sizes.max(), np.sum(sizes[sizes >= 2]), np.sum(sizes >= 2), wall))
a = np.array(out)
if len(a) == 0: print('no data'); sys.exit()
last = a[a[:, 0] >= a[-1, 0] - 60]
print(f'{f.split("/")[-1]}: {a[-1,0]:.0f} s sim, {int(a[-1,1])} robots; last 60 s mean: largest cluster {last[:,2].mean():.1f}, '
      f'robots in clusters {last[:,3].mean():.1f}, clusters {last[:,4].mean():.1f}, robots within 0.8 m of a wall {last[:,5].mean():.1f}')
np.savetxt(f.replace('.csv', '_metrics.txt'), a, fmt='%.2f', header='t n largest in_clusters n_clusters near_wall')
