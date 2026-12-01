"""Small rigid-body geometry helpers shared by the simulator and the pipeline.

A pose is stored as a 4x4 homogeneous matrix T that maps sensor-frame points to
world-frame points:  p_world = R @ p_sensor + t.
"""
from __future__ import annotations

import numpy as np


def rot_x(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def rpy_to_R(roll, pitch, yaw):
    """Z-Y-X convention (yaw, then pitch, then roll), radians."""
    return rot_z(yaw) @ rot_y(pitch) @ rot_x(roll)


def make_T(R=None, t=None):
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = R
    if t is not None:
        T[:3, 3] = t
    return T


def small_T(dxyz, drpy):
    """Pose perturbation from a small translation [m] and small rotation [rad]."""
    return make_T(rpy_to_R(*drpy), dxyz)


def exp_so3(w):
    """Rodrigues: rotation vector -> rotation matrix."""
    th = np.linalg.norm(w)
    if th < 1e-12:
        return np.eye(3)
    k = w / th
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K


def apply_T(T, p):
    return p @ T[:3, :3].T + T[:3, 3]


def apply_R(T, d):
    return d @ T[:3, :3].T


def inv_T(T):
    Ti = np.eye(4)
    Ti[:3, :3] = T[:3, :3].T
    Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


def pose_error(T_est, T_true):
    """Return (translation error [m], rotation error [deg]) between two poses."""
    dT = inv_T(T_true) @ T_est
    ang = np.degrees(np.arccos(np.clip((np.trace(dT[:3, :3]) - 1) / 2, -1, 1)))
    return float(np.linalg.norm(dT[:3, 3])), float(ang)
