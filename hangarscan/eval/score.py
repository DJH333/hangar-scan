"""Our own scorer, mirroring GMR's stated metric (email of 1 Dec 2026).

* Coverage@100mm: share of the ground-truth surface (area-weighted) that has a
  cloud point within 100 mm. This is the official coverage.
* Coverage@3mm: the same with a 3 mm threshold (the 'ideal' accuracy).
* RMS: root mean square of the point-to-surface distance over all VALID points
  (points <= 100 mm from the surface). Points farther away are ignored by the
  judges; we report how many there are, because they mean wasted data.

This module reads the object STL, which is allowed for scoring only. The
pipeline never calls it.

Usage: python -m hangarscan.eval.score --object obj.stl --cloud scan.ply
"""
from __future__ import annotations

import argparse
import json

import numpy as np
import trimesh
from scipy.spatial import cKDTree

from ..io_ply import read_ply


def score(object_stl, cloud_xyz, n_samples=1_500_000, seed=0, sensor=None):
    mesh = trimesh.load(object_stl, force="mesh")
    rng = np.random.default_rng(seed)
    # surface samples, area-weighted (uniform per unit area)
    S, fid = trimesh.sample.sample_surface(mesh, n_samples, seed=seed)
    tree_c = cKDTree(cloud_xyz)
    d_s, _ = tree_c.query(S, distance_upper_bound=0.1001)
    cov100 = float(np.mean(d_s <= 0.100))
    cov3 = float(np.mean(d_s <= 0.003))
    # point-to-surface distance: nearest dense sample + point-to-plane refinement
    D, fd = trimesh.sample.sample_surface(mesh, 4_000_000, seed=seed + 1)
    N = mesh.face_normals[fd]
    tree_s = cKDTree(D)
    dd, j = tree_s.query(cloud_xyz, k=3)
    pl = np.abs(np.einsum("nkj,nkj->nk", cloud_xyz[:, None, :] - D[j], N[j]))
    # point-to-plane is only valid close to the sampled face; cap by Euclidean distance
    dist = np.minimum(np.maximum(pl, dd - 0.02), dd).min(axis=1)
    near = dist < 0.12
    if near.any():  # exact distances for points near the 100 mm cut-off
        band = near & (dist > 0.05)
        if band.any():
            _, dex, _ = trimesh.proximity.closest_point(mesh, cloud_xyz[band])
            dist[band] = dex
    valid = dist <= 0.100
    rms = float(np.sqrt(np.mean(dist[valid] ** 2))) if valid.any() else float("nan")
    out = {
        "coverage_100mm_pct": round(100 * cov100, 2),
        "coverage_3mm_pct": round(100 * cov3, 3),
        "rms_mm": round(1000 * rms, 2),
        "coverage_to_rms_ratio": round(100 * cov100 / (1000 * rms), 3) if valid.any() else None,
        "points_total": int(len(cloud_xyz)),
        "points_valid": int(valid.sum()),
        "points_rejected_gt_100mm": int((~valid).sum()),
        "median_err_mm": round(1000 * float(np.median(dist[valid])), 2) if valid.any() else None,
        "p95_err_mm": round(1000 * float(np.percentile(dist[valid], 95)), 2) if valid.any() else None,
        "surface_area_m2": round(float(mesh.area), 1),
    }
    if sensor is not None:
        per = {}
        for s in np.unique(sensor):
            m = (sensor == s) & valid
            if m.any():
                per[int(s)] = {"points": int(m.sum()), "rms_mm": round(1000 * float(np.sqrt(np.mean(dist[m] ** 2))), 2)}
        out["per_sensor"] = per
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--object", required=True)
    ap.add_argument("--cloud", required=True)
    a = ap.parse_args()
    xyz, data = read_ply(a.cloud)
    sensor = data["sensor"] if "sensor" in data.dtype.names else None
    print(json.dumps(score(a.object, xyz, sensor=sensor), indent=2))


if __name__ == "__main__":
    main()
