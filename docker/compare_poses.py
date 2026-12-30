"""Print how far two trajectories (TUM format, same scans) are apart.

usage: compare_poses.py <poses A> <poses B>
"""

import sys

import numpy as np

a, b = (np.loadtxt(name) for name in sys.argv[1:3])
count = min(len(a), len(b))
distance = np.linalg.norm(a[:count, 1:4] - b[:count, 1:4], axis=1)
path = np.linalg.norm(np.diff(a[:, 1:4], axis=0), axis=1).sum()
print(
    f"largest distance {distance.max():.3f} m, at the end {distance[-1]:.3f} m "
    f"(path {path:.1f} m)"
)
