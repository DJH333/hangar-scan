"""Merging: from many registered scan blocks to ONE stitched point cloud.

Streaming, so memory stays bounded on large objects:
  1. Each block arrives already localized (world frame, estimated poses).
  2. Hangar returns are removed: points closer to the hangar map than the
     sensor's noise allows (background subtraction).
  3. The points are binned into a 2.5 cm voxel grid, keyed also by the
     dominant viewing direction (6 bins). Two sides of a thin part, such as a
     wing trailing edge, then don't get averaged into the middle.
  4. Each bin keeps an inverse-variance weighted mean. Averaging N
     independent measurements cuts random noise by about sqrt(N); this is the
     main lever on RMS error.
At the end: drop bins with weak support, remove statistical outliers (distance
to the local plane), drop small isolated clusters, and write the PLY.
"""
from __future__ import annotations

import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree

SENSOR_CODES = {"blk360": 1, "crane_rigid": 2, "crane_head": 3, "husky": 4}


class VoxelAccumulator:
    def __init__(self, vox=0.025, lo=(-41.0, -37.0, -1.0)):
        self.vox = vox
        self.lo = np.array(lo)
        self.parts = []
        self.n_rows = 0

    def _key(self, p, view):
        i = np.floor((p - self.lo) / self.vox).astype(np.int64)
        a = np.argmax(np.abs(view), axis=1)
        s = (np.take_along_axis(view, a[:, None], 1)[:, 0] > 0).astype(np.int64)
        vb = a * 2 + s
        return ((i[:, 0] * 4096 + i[:, 1]) * 2048 + i[:, 2]) * 8 + vb

    def add(self, p, sigma, origin, sensor_code):
        if len(p) == 0:
            return
        view = p - origin
        k = self._key(p, view)
        w = 1.0 / np.maximum(sigma, 1e-4) ** 2
        rows = np.empty((len(p), 9))
        rows[:, 0:3] = p * w[:, None]
        rows[:, 3] = w
        rows[:, 4] = 1.0
        rows[:, 5:9] = 0.0
        rows[:, 4 + sensor_code] = w
        self.parts.append((k, rows))
        self.n_rows += len(k)
        if self.n_rows > 6_000_000:
            self._reduce()

    def _reduce(self):
        if not self.parts:
            return
        k = np.concatenate([p[0] for p in self.parts])
        r = np.concatenate([p[1] for p in self.parts])
        self.parts = []
        uk, inv = np.unique(k, return_inverse=True)
        del k
        out = np.empty((len(uk), r.shape[1]))
        _bincount_sum(out, inv, r)                              # one column at a time: low peak memory
        del r, inv
        self.parts = [(uk, out)]
        self.n_rows = len(uk)

    def result(self):
        self._reduce()
        if not self.parts:
            return np.zeros((0, 3)), np.zeros(0), np.zeros(0, np.uint8), np.zeros(0)
        k, r = self.parts[0]
        p = r[:, 0:3] / r[:, 3:4]
        cnt = r[:, 4]
        sensor = np.argmax(r[:, 5:9], axis=1).astype(np.uint8) + 1
        sig = 1.0 / np.sqrt(r[:, 3])
        return p, cnt, sensor, sig


def _bincount_sum(out, inv, r):
    for c in range(r.shape[1]):
        out[:, c] = np.bincount(inv, weights=r[:, c], minlength=len(out))


def remove_hangar(hmap, p, sigma, base=0.04, nsig=3.0, as_built=0.035):
    """Keep points farther from the hangar than its noise and as-built tolerance."""
    thr = np.maximum(base, nsig * sigma + as_built)
    thr = np.broadcast_to(thr, (len(p),))
    # Fast path: the map's floor is the plane z = 0 over the clear floor, so a
    # point that close to it is a floor return without any KD-tree lookup.
    floor = (p[:, 2] < thr) & (np.abs(p[:, 0]) < 39.5) & (np.abs(p[:, 1]) < 35.5)
    # Same for the four inner wall planes (x = +-40, y = +-36) of the map.
    lo, hi = hmap.inner_lo, hmap.inner_hi
    wall = ((p[:, 0] < lo[0] + thr) | (p[:, 0] > hi[0] - thr) |
            (p[:, 1] < lo[1] + thr) | (p[:, 1] > hi[1] - thr))
    keep = np.zeros(len(p), bool)
    rest = np.flatnonzero(~(floor | wall))
    if len(rest):
        d = hmap.distance(p[rest], exact_above=thr[rest])
        keep[rest] = d > thr[rest]
    return keep


def final_filter(p, cnt, sensor, sig, log, k=12):
    n0 = len(p)
    if n0 == 0:
        return p, sensor
    # (a) support: single-hit bins far from their neighbours are suspicious
    # (b) distance to the local best-fit plane of the k neighbours
    # Processed in chunks so memory stays bounded for millions of points.
    tree = cKDTree(p)
    keep = np.zeros(n0, bool)
    res = np.zeros(n0)
    d4 = np.zeros(n0)
    for s0 in range(0, n0, 400_000):
        sl = slice(s0, min(n0, s0 + 400_000))
        d, idx = tree.query(p[sl], k=min(k, n0), workers=-1)
        d4[sl] = d[:, min(4, d.shape[1] - 1)]
        nb = p[idx]
        c = nb.mean(axis=1)
        X = nb - c[:, None, :]
        C = np.einsum("nki,nkj->nij", X, X) / X.shape[1]
        _, v = np.linalg.eigh(C)
        res[sl] = np.abs(np.einsum("ni,ni->n", p[sl] - c, v[:, :, 0]))
    med = np.median(res)
    keep = ~((cnt <= 1) & (d4 > 0.08)) & (d4 < 0.25) & (res < max(6.0 * med, 0.03))
    p1, s1 = p[keep], sensor[keep]
    # (c) small isolated clusters (0.3 m connectivity)
    lo = p1.min(0)
    ijk = np.floor((p1 - lo) / 0.3).astype(int)
    grid = np.zeros(ijk.max(0) + 1, bool)
    grid[tuple(ijk.T)] = True
    lab, nl = ndimage.label(grid, structure=np.ones((3, 3, 3)))
    if nl > 1:
        pl = lab[tuple(ijk.T)]
        counts = np.bincount(pl)
        good = counts[pl] >= 200
        p1, s1 = p1[good], s1[good]
    log(f"final filter: {n0} -> {len(p1)} points")
    return p1, s1
