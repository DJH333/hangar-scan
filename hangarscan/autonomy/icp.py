"""Point-to-plane ICP with a pose prior (Gauss-Newton, small-angle update).

Used in two places:
  * localization.py: a scan block's hangar points vs the hangar map, which
    corrects the block's odometry pose.
  * registration.py: a block's object points vs the fixed-scanner anchor
    cloud, which removes the residual misalignment between sensors.

The prior term keeps directions that the geometry can't constrain (for example
along a long, flat wall) at the odometry value instead of letting them slide.
The solved correction is a world-frame rigid motion about the block centroid c:
  p' = R (p - c) + c + t
"""
from __future__ import annotations

import numpy as np
from scipy.spatial import cKDTree

from ..geometry import exp_so3, make_T


def icp_point_to_plane(src, tgt_pts, tgt_nrm, tgt_tree=None, prior_sigma_t=0.02,
                       prior_sigma_r_deg=0.2, iters=12, max_corr=0.25, min_corr=0.03,
                       huber=0.02, meas_sigma=0.01, center=None, degeneracy_ratio=None):
    """Return (T_corr 4x4 world-frame, info dict).

    center: rotation centre of the correction (default: the source centroid). For
            localization we use the sensor position, so a small rotation error
            does not swing the sensor by metres-times-angle.
    degeneracy_ratio: if set, the update is applied only along directions whose
            information (eigenvalue of J^T J, in units of the prior) exceeds
            this ratio (degeneracy-aware ICP, Zhang et al. 2016). Directions
            the geometry can't pin down stay at the odometry value."""
    tree = tgt_tree if tgt_tree is not None else cKDTree(tgt_pts)
    c = src.mean(axis=0) if center is None else np.asarray(center, float)
    R = np.eye(3); t = np.zeros(3)
    # prior information, expressed relative to the measurement noise
    lam = (meas_sigma ** 2) * np.diag([(180 / np.pi) ** 2 / prior_sigma_r_deg ** 2] * 3
                                      + [1 / prior_sigma_t ** 2] * 3)
    corr = max_corr
    info = {"n": 0, "rms_before": None, "rms_after": None, "converged": False}
    x_acc = np.zeros(6)
    for it in range(iters):
        p = (src - c) @ R.T + c + t
        d, j = tree.query(p, distance_upper_bound=corr)
        ok = np.isfinite(d)
        if ok.sum() < 50:
            break
        q, n = tgt_pts[j[ok]], tgt_nrm[j[ok]]
        pp = p[ok]
        r = np.einsum("ij,ij->i", pp - q, n)
        if info["rms_before"] is None:
            info["rms_before"] = float(np.sqrt(np.mean(r ** 2)))
        w = np.where(np.abs(r) < huber, 1.0, huber / np.maximum(np.abs(r), 1e-12))
        J = np.hstack([np.cross(pp - c, n), n])          # d r / d [w, t]
        H = (J * w[:, None]).T @ J
        g = (J * w[:, None]).T @ r
        if degeneracy_ratio is not None and it == 0:
            # whiten by the prior so rotation and translation are comparable
            Ls = np.sqrt(np.diag(lam))
            Hw = H / np.outer(Ls, Ls)
            ev, V = np.linalg.eigh(Hw)
            good = ev > degeneracy_ratio
            Pw = V[:, good] @ V[:, good].T                 # projector onto well-constrained subspace
            P_proj = np.diag(1 / Ls) @ Pw @ np.diag(Ls)
            info["constrained_dims"] = int(good.sum())
        # prior on the accumulated correction
        H = H + lam
        g = g + lam @ x_acc
        dx = -np.linalg.solve(H, g)
        if degeneracy_ratio is not None:
            dx = P_proj @ dx
        x_acc = x_acc + dx
        dR = exp_so3(dx[:3])
        R = dR @ R
        t = t + dx[3:]
        info["n"] = int(ok.sum())
        info["rms_after"] = float(np.sqrt(np.mean(r ** 2)))
        corr = max(min_corr, corr * 0.6)
        if np.linalg.norm(dx[3:]) < 1e-5 and np.linalg.norm(dx[:3]) < 1e-6:
            info["converged"] = True
            break
    T = make_T(R, c + t - R @ c)
    return T, info
