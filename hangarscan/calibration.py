"""Fixed-scanner calibration: how each BLK360's pose is arrived at.

GMR confirmed (email, 1 Dec 2026) that fixed sensors may use localized transforms
derived from surveyed mounting poses with a realistic calibration error, as long
as the simulator's true poses are not used, and asked for a detailed description
of how the error is modelled. This module is that description, in code.

THREE POSES PER SCANNER
-----------------------
1. Design pose (config/system.yaml): where the drawing says the bracket goes.
2. True pose (simulator only): the design pose plus INSTALLATION error. A
   bracket clamped to a catwalk rail is not placed to the millimetre, so
   sigma = 10 mm in position and 0.3 deg in each angle. Only the ray caster uses
   this pose. The pipeline never sees it.
3. Estimated pose (pipeline): the result of a SURVEY of the installed scanner.
   The pipeline stitches every BLK360 scan with this pose.

ASSUMED SURVEY METHOD (one-time commissioning, repeated after any bump)
-----------------------------------------------------------------------
a. A surveyor sets up a total station (e.g. Leica TS16 1", +-1 mm + 1.5 ppm)
   and places >= 4 permanent targets (checkerboard or sphere) on the hangar walls
   and columns, tied into the hangar coordinate frame (origin at the floor
   centre).
b. Each BLK360 scans the targets from its bracket. A resection (least-squares
   fit of the scanner pose to the >= 4 known target positions) gives its
   position and heading. The BLK360 measures its own tilt automatically, which
   constrains roll and pitch.
c. The result is stored as the scanner's extrinsic calibration.

ERROR BUDGET (1 sigma), with justification
------------------------------------------
* Position, 2 mm per axis: total-station target coordinates at 10-40 m are
  good to about 1-2 mm. Target-based TLS registration typically reaches 2-4 mm
  RMS, and a resection over >= 4 well-spread targets averages down part of that.
* Roll/pitch, 0.005 deg: dual-axis tilt measurement plus the vertical spread of
  the targets. At 35 m this gives about 3 mm of height error.
* Heading (yaw), 0.010 deg: the weakest direction. It comes from the horizontal
  spread of the targets: about 3 mm target error over a ~20 m baseline is
  roughly 0.01 deg. At 35 m this is about 6 mm of lateral error, which sets the
  scale of the residual misalignment between scanners.
The sigmas are configured in config/system.yaml (survey_error_sigma). VERIFY the
total-station spec against the chosen instrument's datasheet.

HOW THE ERROR IS SAMPLED
------------------------
Once per run and per scanner (a calibration is a constant offset, not noise
that changes per point): dxyz ~ N(0, sigma_xyz), droll, dpitch ~ N(0, sigma_rp),
dyaw ~ N(0, sigma_yaw). This is applied in the scanner's own frame:
T_est = T_true @ dT. The seed is fixed in the config, so a run is reproducible
and nothing is tuned per object.

HOW IT PROPAGATES INTO STITCHING
--------------------------------
Each scan is placed in the world with T_est. The calibration error therefore
moves the whole scan rigidly, by about sigma_xyz + range * sigma_angle (2 mm
plus 3-6 mm at 35 m). The fixed scanners are the reference frame for the cross-
sensor registration in autonomy/registration.py, so their small errors also set
the floor for how well the mobile sensors can align. We do NOT re-register the
BLK360s to each other by ICP on the object, because that would let an unknown
object's shape pull the reference frame. Their survey is trusted, within its
stated uncertainty. This error goes into the RMS that the judges measure.
"""
from __future__ import annotations

import numpy as np

from .geometry import make_T, rot_x, rot_z, small_T


def design_pose(mount):
    """Design (drawing) pose of a BLK360 mount from config/system.yaml."""
    R = rot_z(np.radians(mount["yaw"]))
    if mount.get("inverted", False):
        R = R @ rot_x(np.pi)
    return make_T(R, np.asarray(mount["xyz"], dtype=float))


def _perturb(T, sig_xyz, sig_rp_deg, sig_yaw_deg, rng):
    dxyz = rng.normal(0.0, sig_xyz, 3)
    drpy = np.radians([rng.normal(0.0, sig_rp_deg), rng.normal(0.0, sig_rp_deg),
                       rng.normal(0.0, sig_yaw_deg)])
    return T @ small_T(dxyz, drpy)


# ----------------------------------------------------------------- truth side
def simulate_installation(T_design, cfg, rng):
    """TRUE pose of the installed scanner (simulator only)."""
    s = cfg["install_error_sigma"]
    return _perturb(T_design, s["xyz_m"], s["rpy_deg"], s["rpy_deg"], rng)


def simulate_survey(T_true, cfg, rng):
    """What the commissioning survey reports (the true pose plus the survey error).
    This stands in for the surveyor's instrument, so it needs the true pose,
    like any simulated measurement."""
    s = cfg["survey_error_sigma"]
    return _perturb(T_true, s["xyz_m"], s["roll_pitch_deg"], s["yaw_deg"], rng)


# -------------------------------------------------------------- pipeline side
def extrinsics_from_survey(T_survey, cfg):
    """Extrinsic calibration used for stitching, with its 1-sigma uncertainty.
    The pipeline uses this and nothing else for the fixed scanners."""
    s = cfg["survey_error_sigma"]
    sigma = {"xyz_m": s["xyz_m"], "roll_pitch_deg": s["roll_pitch_deg"], "yaw_deg": s["yaw_deg"]}
    return T_survey.copy(), sigma
