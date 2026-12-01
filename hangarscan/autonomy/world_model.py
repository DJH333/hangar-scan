"""World model built ONLY from sensor data (plus the hangar map).

A voxel grid (0.25 m) over the hangar interior with three states:
  unknown (never observed), free (a ray passed through it), occupied (an
  object return landed in it). Unknown space counts as occupied wherever it
  matters for safety, which is inside the object's region.

Object detection = background subtraction against the hangar map: a measured
point that is farther from every hangar surface than the sensor's noise allows
is an object return. Occupied voxels are grouped into connected components, and
tiny components (spurious returns) are dropped. What survives is "the object",
whatever it is. No size, shape or position is assumed.
"""
from __future__ import annotations

import numpy as np
from scipy import ndimage

VOX = 0.25


def _popcount(a):
    a = a.astype(np.uint32)
    c = np.zeros(a.shape, np.uint8)
    while a.any():
        c += (a & 1).astype(np.uint8)
        a = a >> 1
    return c


class WorldModel:
    def __init__(self, lo=(-40.0, -36.0, 0.0), hi=(40.0, 36.0, 31.0), vox=VOX):
        self.lo = np.array(lo, float)
        self.vox = vox
        self.shape = tuple(np.ceil((np.array(hi) - self.lo) / vox).astype(int))
        self.free = np.zeros(self.shape, bool)
        self.hits = np.zeros(self.shape, np.uint16)
        self.seen_by = np.zeros(self.shape, np.uint16)   # bitmask of fixed scanners that hit the voxel

    # ------------------------------------------------------------- indexing
    def idx(self, p):
        i = np.floor((p - self.lo) / self.vox).astype(np.int64)
        ok = np.all((i >= 0) & (i < np.array(self.shape)), axis=1)
        return i, ok

    def center(self, ijk):
        return self.lo + (np.asarray(ijk) + 0.5) * self.vox

    # ------------------------------------------------------------- updates
    def add_object_points(self, p, source_bit=None):
        i, ok = self.idx(p)
        i = i[ok]
        np.add.at(self.hits, (i[:, 0], i[:, 1], i[:, 2]), 1)
        if source_bit is not None and len(i):
            self.seen_by[i[:, 0], i[:, 1], i[:, 2]] |= np.uint16(1 << source_bit)

    def carve(self, origins, ends, rng, max_rays=150000, step=0.2, stop_short=0.35, z_band=None):
        """Mark voxels along rays (origin -> just before the hit) as free.

        z_band=(z0, z1) carves only the part of each ray inside that height band.
        Ground robots care about the band just above the floor, so every ray can
        be used there cheaply."""
        n = len(ends)
        if n == 0:
            return
        if n > max_rays:
            k = rng.choice(n, max_rays, replace=False)
            origins, ends = origins[k] if origins.ndim == 2 else origins, ends[k]
        o = np.broadcast_to(origins, ends.shape)
        v = ends - o
        L = np.linalg.norm(v, axis=1)
        L2 = np.maximum(L - stop_short, 0.0)
        f0 = np.zeros(len(L))
        if z_band is not None:   # parameter range [f0, f1] of each ray inside the band
            vz = v[:, 2]; oz = o[:, 2]
            with np.errstate(divide="ignore", invalid="ignore"):
                ta = (z_band[0] - oz) / vz; tb = (z_band[1] - oz) / vz
            lo_ = np.where(vz != 0, np.minimum(ta, tb), np.where((oz >= z_band[0]) & (oz <= z_band[1]), 0.0, 2.0))
            hi_ = np.where(vz != 0, np.maximum(ta, tb), np.where((oz >= z_band[0]) & (oz <= z_band[1]), 1.0, -1.0))
            f0 = np.clip(lo_, 0, 1)
            f1 = np.clip(hi_, 0, 1)
            L2 = np.minimum(L2, f1 * L) - f0 * L
            L2 = np.maximum(L2, 0.0)
        ns = (L2 / step).astype(np.int64)
        tot = ns.sum()
        if tot == 0:
            return
        for s in range(0, len(ns), 20000):
            nn = ns[s:s + 20000]
            rep = np.repeat(np.arange(s, s + len(nn)), nn)
            k = np.arange(len(rep)) - np.repeat(np.cumsum(nn) - nn, nn)
            f = f0[rep] + (k * step) / np.maximum(L[rep], 1e-9)
            p = o[rep] + v[rep] * f[:, None]
            i, ok = self.idx(p)
            i = i[ok]
            self.free[i[:, 0], i[:, 1], i[:, 2]] = True

    # ------------------------------------------------------------- queries
    def occupied(self, min_hits=2):
        return self.hits >= min_hits

    def object_components(self, min_points=30, min_hits=2, small_min_points=8, min_views=2):
        """Connected occupied components that are real objects, not noise.

        Kept if a component has >= min_points returns, OR (for small parts) has
        >= small_min_points returns AND was seen by >= min_views different fixed
        scanners. Spurious returns come from one scanner at a time, so
        multi-view agreement separates a small real part from noise."""
        occ = (self.hits >= min_hits) | ((self.hits >= 1) & (_popcount(self.seen_by) >= min_views))
        lab, n = ndimage.label(occ, structure=np.ones((3, 3, 3)))
        if n == 0:
            return np.zeros_like(occ), []
        idx = np.arange(1, n + 1)
        counts = ndimage.sum(self.hits, lab, index=idx)
        views = np.zeros(n, int)
        ll = lab[occ]; sb = self.seen_by[occ]
        agg = np.zeros(n + 1, np.uint32)
        np.bitwise_or.at(agg, ll, sb.astype(np.uint32))
        views = _popcount(agg[1:])
        keep = np.flatnonzero((counts >= min_points) | ((counts >= small_min_points) & (views >= min_views))) + 1
        mask = np.isin(lab, keep)
        return mask, keep

    def object_mask(self, min_points=30):
        return self.object_components(min_points)[0]

    def bbox(self, mask):
        ijk = np.argwhere(mask)
        if len(ijk) == 0:
            return None
        lo = self.center(ijk.min(0)) - self.vox / 2
        hi = self.center(ijk.max(0)) + self.vox / 2
        return lo, hi

    def unknown(self, mask):
        return ~self.free & ~mask
