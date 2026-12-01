"""True motion of the mobile platforms (truth side) and their odometry errors.

* Crane: the bridge (x), trolley (y) and hoist (head z) follow trapezoidal
  velocity profiles at the configured speed and acceleration limits. The hoisted
  head also sways like a damped pendulum, which the 4-fall reeving keeps to
  a few mm.
* Husky: it follows a polyline path. It turns in place at corners at its turn
  rate and drives straight segments with a trapezoidal profile.
* Pose estimate: what the platform's own localization would report. That is
  the true pose plus an error made of a per-segment bias, a random walk (drift)
  and white noise. See odometry_errors(). The pipeline gets only the estimate
  and then refines it by map matching (autonomy/localization.py).
"""
from __future__ import annotations

import numpy as np

from ..geometry import make_T, rot_x, rot_y, rot_z, small_T

DT = 0.1  # s, trajectory sample step (one XT32 revolution at 10 Hz)


def trapezoid(length, vmax, amax):
    """Return (duration, s(t) function) for a rest-to-rest move of `length`."""
    if length <= 1e-9:
        return 0.0, lambda t: np.zeros_like(np.asarray(t, float))
    ta = vmax / amax
    if amax * ta * ta >= length:          # triangular profile
        ta = np.sqrt(length / amax)
        vmax = amax * ta
        T = 2 * ta
    else:
        T = 2 * ta + (length - amax * ta * ta) / vmax

    def s(t):
        t = np.clip(np.asarray(t, float), 0, T)
        out = np.where(t < ta, 0.5 * amax * t * t, 0.0)
        mid = (t >= ta) & (t <= T - ta)
        out = np.where(mid, 0.5 * amax * ta * ta + vmax * (t - ta), out)
        dec = t > T - ta
        out = np.where(dec, length - 0.5 * amax * (T - t) ** 2, out)
        return out
    return T, s


class CraneTimeline:
    """Builds the crane state (bridge x, trolley y, head z) over time from a list of moves.

    Each move is a dict: {to: [x, y, z], scan: bool, label: str}. The bridge and
    trolley move together, synchronised to the slower axis. The hoist moves
    alone (it always raises before travelling and lowers after, for safety)."""

    def __init__(self, cfg, start_xyz, t0=0.0):
        self.c = cfg
        self.t = [t0]
        self.xyz = [np.array(start_xyz, float)]
        self.scan = [False]
        self.seg = [0]
        self.labels = []
        self._seg = 0

    def move(self, to, scan=False, label=""):
        c = self.c
        p0 = self.xyz[-1]
        p1 = np.array(to, float)
        self._seg += 1
        self.labels.append(label)
        dz = abs(p1[2] - p0[2])
        if dz > 1e-6:  # hoist alone
            Tz, sz = trapezoid(dz, c["hoist_speed"], 0.1)
            ts = np.arange(DT, Tz + DT, DT)
            for tt in ts:
                q = p0.copy(); q[2] = p0[2] + np.sign(p1[2] - p0[2]) * sz(tt)
                self._push(self.t[-1] + DT, q, scan)
            p0 = self.xyz[-1].copy(); p0[2] = p1[2]
        dx, dy = abs(p1[0] - p0[0]), abs(p1[1] - p0[1])
        Tx, _ = trapezoid(dx, c["bridge_speed"], c["bridge_accel"])
        Ty, _ = trapezoid(dy, c["trolley_speed"], c["trolley_accel"])
        T = max(Tx, Ty)
        if T > 0:
            # synchronise: scale the speed of the faster axis down to the common duration
            def prof(length, vmax, amax):
                if length < 1e-9:
                    return lambda t: 0.0 * t
                lo, hi = 1e-4, vmax
                for _ in range(40):
                    mid = 0.5 * (lo + hi)
                    if trapezoid(length, mid, amax)[0] > T:
                        lo = mid
                    else:
                        hi = mid
                return trapezoid(length, hi, amax)[1]
            sx = prof(dx, c["bridge_speed"], c["bridge_accel"])
            sy = prof(dy, c["trolley_speed"], c["trolley_accel"])
            for tt in np.arange(DT, T + DT, DT):
                q = p0.copy()
                q[0] = p0[0] + np.sign(p1[0] - p0[0]) * sx(tt)
                q[1] = p0[1] + np.sign(p1[1] - p0[1]) * sy(tt)
                self._push(self.t[-1] + DT, q, scan)
        self.xyz[-1] = p1.copy()

    def wait(self, seconds):
        for _ in range(int(round(seconds / DT))):
            self._push(self.t[-1] + DT, self.xyz[-1].copy(), False)

    def _push(self, t, q, scan):
        self.t.append(t); self.xyz.append(q); self.scan.append(scan); self.seg.append(self._seg)

    def arrays(self):
        return (np.array(self.t), np.array(self.xyz), np.array(self.scan), np.array(self.seg))


def crane_sensor_poses(xyz, t, cfg, which, rng):
    """True 4x4 poses of the rigid trolley lidar or the hoisted-head lidar."""
    out = []
    if which == "rigid":
        R = rot_y(np.pi / 2)                     # spin axis -> world x
        z = cfg["rigid_lidar"]["z"]
        for q in xyz:
            out.append(make_T(R, [q[0], q[1], z]))
    else:
        h = cfg["hoisted_head"]
        R0 = rot_x(-np.pi / 2)                   # spin axis -> world y
        A, P = h["sway_amplitude_m"], h["sway_period_s"]
        ph = rng.uniform(0, 2 * np.pi, 2)
        for q, tt in zip(xyz, t):
            sx = A * np.sin(2 * np.pi * tt / P + ph[0])
            sy = A * np.sin(2 * np.pi * tt / (1.07 * P) + ph[1])
            twist = np.radians(0.05) * np.sin(2 * np.pi * tt / (1.6 * P))
            out.append(make_T(rot_z(twist) @ R0, [q[0] + sx, q[1] + sy, q[2]]))
    return out


class GroundTimeline:
    """Husky path follower: turn in place, then drive straight, for each polyline leg."""

    def __init__(self, cfg, x0, y0, yaw0, t0=0.0):
        self.c = cfg
        self.t = [t0]; self.st = [np.array([x0, y0, yaw0])]; self.scan = [False]; self.seg = [0]
        self._seg = 0

    def drive(self, pts, scan, speed=None):
        c = self.c
        v = speed or (c["scan_speed"] if scan else c["transit_speed"])
        self._seg += 1
        for p in pts:
            x0, y0, a0 = self.st[-1]
            dx, dy = p[0] - x0, p[1] - y0
            L = np.hypot(dx, dy)
            if L < 1e-6:
                continue
            a1 = np.arctan2(dy, dx)
            da = (a1 - a0 + np.pi) % (2 * np.pi) - np.pi
            nt = int(np.ceil(abs(np.degrees(da)) / c["turn_rate_deg_s"] / DT))
            for k in range(1, nt + 1):
                self._push(np.array([x0, y0, a0 + da * k / nt]), False)
            T, s = trapezoid(L, v, 0.5)
            for tt in np.arange(DT, T + DT, DT):
                f = s(tt) / L
                self._push(np.array([x0 + f * dx, y0 + f * dy, a1]), scan)
            self.st[-1] = np.array([p[0], p[1], a1])

    def wait(self, seconds):
        for _ in range(int(round(seconds / DT))):
            self._push(self.st[-1].copy(), False)

    def _push(self, s, scan):
        self.t.append(self.t[-1] + DT); self.st.append(s); self.scan.append(scan); self.seg.append(self._seg)

    def arrays(self):
        return np.array(self.t), np.array(self.st), np.array(self.scan), np.array(self.seg)


def husky_sensor_poses(st, cfg):
    h = cfg["sensor_height_m"]
    return [make_T(rot_z(s[2]) @ rot_y(np.pi / 2), [s[0], s[1], h]) for s in st]


def odometry_errors(t, seg, p, rng):
    """Error transforms E(t) so that T_est = T_true @ E (error in the platform frame).

    bias  : constant within a motion segment (a crane pass, a Husky lane); it is
            re-drawn per segment because localization re-converges between segments
    walk  : random-walk drift that accumulates within a segment
    white : per-sample jitter (encoder quantisation, IMU noise)
    """
    n = len(t)
    E = []
    rp = np.radians
    cur = None
    for i in range(n):
        if cur is None or seg[i] != cur:
            cur = seg[i]
            b_xyz = rng.normal(0, p["bias_xyz_m"], 3)
            b_rpy = rng.normal(0, rp(p["bias_rpy_deg"]), 3)
            w_xyz = np.zeros(3); w_rpy = np.zeros(3)
            tl = t[i]
        dt = max(t[i] - tl, 0.0); tl = t[i]
        w_xyz += rng.normal(0, p["walk_xyz_m_per_sqrt_s"] * np.sqrt(dt), 3)
        w_rpy += rng.normal(0, rp(p["walk_rpy_deg_per_sqrt_s"]) * np.sqrt(dt), 3)
        e_xyz = b_xyz + w_xyz + rng.normal(0, p["white_xyz_m"], 3)
        e_rpy = b_rpy + w_rpy + rng.normal(0, rp(p["white_rpy_deg"]), 3)
        E.append(small_T(e_xyz, e_rpy))
    return E
