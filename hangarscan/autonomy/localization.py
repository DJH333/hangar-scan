"""Map-based localization of mobile scan blocks (crane, hoisted head, Huskies).

A "block" is a few seconds of continuous lidar data from one sensor. The
platform's own localization (encoders, laser distance sensors, odometry, IMU)
gives an estimated pose per revolution. Over a few seconds that estimate's
error is almost a constant offset, so we correct each block with one rigid
transform:

  1. Put every point of the block in the world with its estimated pose.
  2. Keep the points that lie within 0.25 m of the hangar map. These are
     returns from the floor, walls, catwalks, roof and crane runways.
  3. Run point-to-plane ICP of those points against the hangar map, with a
     prior equal to the odometry uncertainty. The hangar is the only map we may
     use, and it is enough: floor, walls and decks constrain all six degrees
     of freedom in most blocks, and the prior holds any direction they don't.
  4. Apply the correction to the whole block, object points included.

This is the same idea as lidar localization against a prior map, which
production AMRs use. It never uses the simulator's true poses.
"""
from __future__ import annotations

import numpy as np

from ..geometry import apply_T
from .icp import icp_point_to_plane


def localize_block(hmap, pts_world, prior, rng, max_pts=10000, gate=0.25):
    """Return (T_corr, info). pts_world = block points placed with estimated poses."""
    # Only a random subset is needed to find map returns (saves KD-tree time).
    cand = np.arange(len(pts_world))
    if len(cand) > 4 * max_pts:
        cand = rng.choice(cand, 4 * max_pts, replace=False)
    d = hmap.distance(pts_world[cand])
    sel = cand[d < gate]
    if len(sel) < 300:
        return np.eye(4), {"status": "too_few_map_points", "n": int(len(sel))}
    if len(sel) > max_pts:
        sel = rng.choice(sel, max_pts, replace=False)
    T, info = icp_point_to_plane(
        pts_world[sel], hmap.pts, hmap.nrm, hmap.tree,
        prior_sigma_t=prior["t"], prior_sigma_r_deg=prior["r_deg"],
        max_corr=gate, min_corr=0.05, huber=0.02, meas_sigma=0.01)
    info["status"] = "ok"
    return T, info


def apply_block(T_corr, pts_world):
    return apply_T(T_corr, pts_world)
