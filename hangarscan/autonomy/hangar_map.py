"""The hangar map: the ONLY geometry the pipeline is allowed to read (Rule 07).

We turn the hangar STL into dense surface samples with normals and a KD-tree.
Two uses:
  * classification: a measured point within a few cm of the hangar surface is
    a hangar return. Anything else is a candidate object return.
  * map-based localization: the hangar returns of a scan block are matched to
    the map to correct that block's estimated pose (localization.py).
"""
from __future__ import annotations

import numpy as np
import trimesh
from scipy.spatial import cKDTree


class HangarMap:
    def __init__(self, stl_path: str, spacing: float = 0.12, seed: int = 0):
        self.mesh = trimesh.load(stl_path, force="mesh")
        n = int(self.mesh.area / spacing ** 2)
        pts, fid = trimesh.sample.sample_surface(self.mesh, n, seed=seed)
        self.pts = pts
        self.nrm = self.mesh.face_normals[fid]
        self.tree = cKDTree(pts)
        self._prox = trimesh.proximity.ProximityQuery(self.mesh)
        self.spacing = spacing
        lo, hi = self.mesh.bounds
        self.bounds = (lo, hi)
        # Inner wall planes of the shell (outer bounds minus the 0.5 m wall).
        self.inner_lo = lo + 0.5
        self.inner_hi = hi - 0.5

    def distance(self, p: np.ndarray, k: int = 4, exact_above=None, exact_below=0.20) -> np.ndarray:
        """Approximate distance from points to the hangar surface.

        Point-to-plane distance to the k nearest map samples, with a loose
        Euclidean guard. If exact_above is given (a scalar or a per-point
        array), points whose approximate distance lies between exact_above and
        exact_below get the exact closest-point distance. Thin parts (guardrail
        rails, posts, toe boards) are under-sampled, so there the approximation
        would call a hangar return an object return."""
        if len(p) == 0:
            return np.zeros(0)
        # Bounded search: anything with no map sample within 0.5 m is "far"
        # (this keeps the KD-tree fast for object points in mid-air).
        far_cut = 0.5
        d, i = self.tree.query(p, k=k, distance_upper_bound=far_cut, workers=-1)
        miss = ~np.isfinite(d)
        i = np.where(miss, 0, i)
        diff = p[:, None, :] - self.pts[i]
        pl = np.abs(np.einsum("nkj,nkj->nk", diff, self.nrm[i]))
        # Random samples leave gaps of ~2-3x the mean spacing, so the guard is loose.
        dist = np.maximum(pl, d - 3.0 * self.spacing)
        dist[miss] = far_cut
        dist = dist.min(axis=1)
        if exact_above is not None:
            band = np.flatnonzero((dist > exact_above) & (dist < exact_below))
            # small chunks: near the hangar's huge floor/wall triangles trimesh's
            # candidate search returns thousands of faces per point (memory)
            for s in range(0, len(band), 300):
                b = band[s:s + 300]
                _, dex, _ = self._prox.on_surface(p[b])
                dist[b] = dex
        return dist

    def nearest_planes(self, p: np.ndarray):
        d, i = self.tree.query(p)
        return self.pts[i], self.nrm[i], d
