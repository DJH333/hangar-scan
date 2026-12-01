"""Build unseen test objects (watertight unions of primitives) at odd poses.

Run: python tests/make_test_objects.py  -> tests/objects/*.stl
These are only inputs to the simulator. The pipeline never reads them.
"""
import os
import numpy as np
import trimesh
from trimesh.creation import box, cylinder, capsule, icosphere

OUT = os.path.join(os.path.dirname(__file__), "objects")


def place(m, xyz, yaw_deg=0.0, roll_deg=0.0, pitch_deg=0.0):
    R = trimesh.transformations.euler_matrix(np.radians(roll_deg), np.radians(pitch_deg), np.radians(yaw_deg), "sxyz")
    m = m.copy(); m.apply_transform(R)
    m.apply_translation([xyz[0], xyz[1], 0.0])
    m.apply_translation([0, 0, -m.bounds[0][2]])          # rest on the floor
    return m


def union(parts):
    return trimesh.boolean.union(parts, engine="manifold")


def T(m, t):
    m = m.copy(); m.apply_translation(t); return m


def small_part():                       # ~0.6 m machined bracket with a boss
    base = box([0.6, 0.35, 0.05])
    web = T(box([0.05, 0.35, 0.3]), [0.0, 0, 0.17])
    boss = T(cylinder(0.08, 0.2, sections=48), [0.2, 0, 0.12])
    return union([base, web, boss])


def car():                              # ~4.6 m car-like body on 4 wheels
    body = T(box([4.6, 1.8, 0.7]), [0, 0, 0.65])
    cabin = T(box([2.4, 1.6, 0.6]), [-0.3, 0, 1.3])
    wheels = []
    for x in (-1.45, 1.45):
        for y in (-0.8, 0.8):
            w = cylinder(0.33, 0.25, sections=48)
            w.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0]))
            wheels.append(T(w, [x, y, 0.33]))
    return union([body, cabin] + wheels)


def small_jet():                        # ~20 m business-jet-like object
    fus = capsule(height=16.0, radius=1.1, count=[24, 24])
    fus.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [0, 1, 0]))
    fus = T(fus, [0, 0, 2.6])
    wing = T(box([3.0, 16.0, 0.3]), [0.5, 0, 2.0])
    htail = T(box([1.6, 6.0, 0.2]), [-8.6, 0, 4.6])
    fin = T(box([2.0, 0.25, 3.2]), [-8.4, 0, 4.4])
    eng = []
    for y in (-1.9, 1.9):
        e = cylinder(0.45, 2.4, sections=32)
        e.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [0, 1, 0]))
        eng.append(T(e, [-5.0, y, 3.4]))
    gear = [T(cylinder(0.12, 1.6, sections=16), [5.5, 0, 0.8]),
            T(cylinder(0.12, 1.6, sections=16), [0.5, -1.6, 0.8]),
            T(cylinder(0.12, 1.6, sections=16), [0.5, 1.6, 0.8])]
    wheels = [T(icosphere(2, 0.3), [5.5, 0, 0.3]), T(icosphere(2, 0.3), [0.5, -1.6, 0.3]),
              T(icosphere(2, 0.3), [0.5, 1.6, 0.3])]
    return union([fus, wing, htail, fin] + eng + gear + wheels)


def tank():                             # 8 m tall vertical tank on a skirt
    shell = T(cylinder(2.0, 7.0, sections=64), [0, 0, 4.5])
    dome = T(icosphere(3, 2.0), [0, 0, 8.0])
    skirt = T(cylinder(1.6, 1.0, sections=64), [0, 0, 0.5])
    nozzle = cylinder(0.25, 1.2, sections=24)
    nozzle.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [0, 1, 0]))
    return union([shell, dome, skirt, T(nozzle, [2.3, 0, 6.0])])


def pipe_spool():                       # pipe spool lying on supports, tilted
    p1 = cylinder(0.3, 6.0, sections=48)
    p1.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [0, 1, 0]))
    p2 = T(cylinder(0.3, 2.5, sections=48), [3.0, 0, 1.25])
    flange = cylinder(0.5, 0.08, sections=48)
    flange.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [0, 1, 0]))
    sup = [T(box([0.3, 0.8, 0.6]), [x, 0, -0.5]) for x in (-2.0, 1.0)]
    return union([p1, p2, T(flange, [-3.0, 0, 0])] + sup)


OBJECTS = {
    "small_part": (small_part, dict(xyz=(15.3, -10.7), yaw_deg=33)),
    "car": (car, dict(xyz=(-18.0, 12.5), yaw_deg=117)),
    "small_jet": (small_jet, dict(xyz=(8.0, 5.0), yaw_deg=41)),
    "tank_near_wall": (tank, dict(xyz=(31.0, 26.0), yaw_deg=10)),
    "pipe_spool_tilted": (pipe_spool, dict(xyz=(-6.0, -20.0), yaw_deg=-62, roll_deg=8)),
}

if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    for name, (fn, pose) in OBJECTS.items():
        m = place(fn(), **pose)
        m.export(os.path.join(OUT, f"{name}.stl"))
        print(f"{name}: watertight={m.is_watertight} area={m.area:.1f} m2 bounds={np.round(m.bounds, 2).tolist()}")
