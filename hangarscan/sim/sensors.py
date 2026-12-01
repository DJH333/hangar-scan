"""Simulated sensor models (truth side): ray patterns plus measurement noise.

Each model does two things:
  1. gives the ray directions of one measurement in the SENSOR frame
     (scan pattern = field of view x angular resolution), and
  2. turns the true ranges from the ray caster into noisy sensor-frame points,
     using the derated noise values in config/sensors.yaml.

The pipeline only ever receives the noisy sensor-frame points.
"""
from __future__ import annotations

import numpy as np

from ..geometry import apply_R, apply_T


def sph_dirs(az_deg, el_deg):
    az, el = np.radians(az_deg), np.radians(el_deg)
    ce = np.cos(el)
    return np.stack([ce * np.cos(az), ce * np.sin(az), np.sin(el)], axis=-1)


class _NoiseMixin:
    def _measure(self, rng_true, cosi, dirs_s, rng, extra_bias=None):
        """Apply validity tests and noise. Returns (points_sensor, valid_mask, sigma_m)."""
        sim = self.sim
        rmin, rmax = sim["range_m"]["min"], sim["range_m"]["max"]
        max_inc = np.cos(np.radians(sim["max_incidence_deg"]))
        valid = np.isfinite(rng_true) & (rng_true >= rmin) & (rng_true <= rmax) & (cosi >= max_inc)
        r = rng_true[valid]
        d = dirs_s[valid]
        c = np.clip(cosi[valid], 0.15, 1.0)
        a = sim["range_noise_mm"]["a"] / 1000.0
        b = sim["range_noise_mm"]["b_per_m"] / 1000.0
        sig_r = (a + b * r) / np.sqrt(c)               # grazing incidence widens the footprint
        rm = r + rng.normal(0.0, 1.0, len(r)) * sig_r
        if extra_bias is not None:
            rm = rm + extra_bias[valid]
        # angular noise: perturb the direction by a small random rotation
        sa = np.radians(sim["angular_noise_deg"])
        d = d + rng.normal(0.0, sa, d.shape)
        d /= np.linalg.norm(d, axis=1, keepdims=True)
        # spurious returns (mixed pixels, multipath): a small fraction, up to +-1 m off
        n_out = rng.binomial(len(rm), sim["outlier_fraction"])
        if n_out:
            k = rng.choice(len(rm), n_out, replace=False)
            rm[k] += rng.uniform(-1.0, 1.0, n_out)
        sigma = np.sqrt(sig_r ** 2 + (r * sa) ** 2)
        return d * rm[:, None], valid, sigma


class BLK360(_NoiseMixin):
    """Leica BLK360 G2 terrestrial laser scanner (stop-and-scan, full dome)."""

    kind = "tls"

    def __init__(self, spec):
        self.spec = spec
        self.sim = spec["simulated"]
        self.step = self.sim["angular_step_deg"]
        self.scan_time = self.sim["scan_time_s"]

    def dome_dirs(self, subsample=1, az_win=None, el_win=None):
        """Sensor-frame directions. Upright frame: z = scanner axis; elevation -45..90 deg.
        az_win / el_win restrict to a window (deg) when the pipeline crops to an ROI."""
        st = self.step * subsample
        az0, az1 = az_win if az_win is not None else (0.0, 360.0)
        el0, el1 = el_win if el_win is not None else (-45.0, 90.0)
        el0, el1 = max(el0, -45.0), min(el1, 90.0)
        az = np.arange(az0, az1, st)
        el = np.arange(el0, el1, st)
        A, E = np.meshgrid(az, el, indexing="ij")
        return sph_dirs(A.ravel(), E.ravel())

    def scan(self, truth, T_true, dirs_s, rng):
        o = np.broadcast_to(T_true[:3, 3], dirs_s.shape)
        d_w = apply_R(T_true, dirs_s)
        r, ci = truth.cast(np.ascontiguousarray(o), d_w)
        return self._measure(r, ci, dirs_s, rng)


class XT32(_NoiseMixin):
    """Hesai XT32M2X 32-channel spinning lidar. Sensor frame: z = spin axis."""

    kind = "spinning"

    def __init__(self, spec, rng):
        self.spec = spec
        self.sim = spec["simulated"]
        ce = self.sim["channel_elevations_deg"]
        self.elev = ce["start"] + ce["step"] * np.arange(ce["count"])
        self.hstep = self.sim["horizontal_step_deg"]
        self.rate = self.sim["frame_rate_hz"]
        # per-unit, per-channel constant range bias (datasheet accuracy +-1 cm)
        self.ch_bias = rng.normal(0.0, self.sim["channel_bias_mm_sigma"] / 1000.0, len(self.elev))

    def rev_dirs(self, az_sub=1, az_win=None):
        """Directions of one revolution; az_win (deg, sensor frame) crops to a sector."""
        az = np.arange(0.0, 360.0, self.hstep * az_sub)
        if az_win is not None:
            a0, a1 = az_win
            az = az[((az - a0) % 360.0) <= ((a1 - a0) % 360.0)]
        A, E = np.meshgrid(az, self.elev, indexing="ij")
        ch = np.broadcast_to(np.arange(len(self.elev)), A.shape)
        return sph_dirs(A.ravel(), E.ravel()), ch.ravel()

    def scan_revs(self, truth, T_list, dirs_s, ch, rng):
        """Simulate several revolutions (one pose each). Returns per-rev lists."""
        n = len(dirs_s)
        O = np.concatenate([np.broadcast_to(T[:3, 3], (n, 3)) for T in T_list])
        D = np.concatenate([apply_R(T, dirs_s) for T in T_list])
        r, ci = truth.cast(np.ascontiguousarray(O), np.ascontiguousarray(D))
        out = []
        bias = self.ch_bias[ch]
        for k in range(len(T_list)):
            sl = slice(k * n, (k + 1) * n)
            out.append(self._measure(r[sl], ci[sl], dirs_s, rng, extra_bias=bias))
        return out
