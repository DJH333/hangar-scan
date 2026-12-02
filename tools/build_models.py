"""Build the 3D product models used by the viewer (Rule 16).

* Clearpath Husky A300: official meshes from Clearpath's open-source
  clearpath_common repo (BSD-3, see viewer/models/LICENSE-clearpath-BSD3.txt),
  placed per their URDF (a300.urdf.xacro): wheel_base 0.512 m, wheel_track
  0.562 m, outdoor wheel radius 0.1651 m. Chassis frame 0.13 m above the floor
  (ground clearance per the Clearpath spec). Wheels are separate nodes so the
  viewer can spin them (joint motion).
* Hesai XT32M2X and Leica BLK360 G2: lathe models built to the datasheet
  outline dimensions (XT32M2X: H 75 mm, top/bottom diameter 89/93 mm;
  BLK360 G2: H 155 mm, diameter 80 mm). Vendor CAD can replace these.

Usage: python tools/build_models.py /path/to/clearpath_common
"""
import sys, os
import numpy as np
import trimesh

OUT = os.path.join(os.path.dirname(__file__), "..", "viewer", "models")


def load(p):
    s = trimesh.load(p, force="scene")
    return s.to_geometry() if hasattr(s, "to_geometry") else s


def decimate(m, target):
    if len(m.faces) > target:
        try:
            m = m.simplify_quadric_decimation(face_count=target)
        except Exception:
            pass
    return m


def colored(m, rgba):
    m = m.copy()
    m.visual = trimesh.visual.ColorVisuals(m, face_colors=np.tile(rgba, (len(m.faces), 1)))
    return m


def husky(cp_root):
    base = os.path.join(cp_root, "clearpath_platform_description", "meshes", "a300")
    sc = trimesh.Scene()
    Tch = trimesh.transformations.translation_matrix([0, 0, 0.13])
    parts = [("chassis.dae", [40, 40, 40, 255]), ("livery.dae", [250, 190, 0, 255]),
             ("status_lights.dae", [30, 200, 255, 255]), ("attachments/top_plate.dae", [70, 70, 70, 255])]
    for f, c in parts:
        sc.add_geometry(colored(decimate(load(os.path.join(base, f)), 6000), c), node_name="chassis_" + f.split("/")[-1][:-4], transform=Tch)
    bumper = colored(decimate(load(os.path.join(base, "attachments/bumper.dae")), 1500), [40, 40, 40, 255])
    sc.add_geometry(bumper, node_name="bumper_front", transform=Tch)
    sc.add_geometry(bumper, node_name="bumper_rear", transform=Tch @ trimesh.transformations.rotation_matrix(np.pi, [0, 0, 1]))
    wl = colored(decimate(load(os.path.join(base, "drivetrain/wheels/outdoor_left.stl")), 2500), [25, 25, 25, 255])
    for name, x, y, flip in (("wheel_front_left", 0.256, 0.281, False), ("wheel_front_right", 0.256, -0.281, True),
                             ("wheel_rear_left", -0.256, 0.281, False), ("wheel_rear_right", -0.256, -0.281, True)):
        T = trimesh.transformations.translation_matrix([x, y, 0.1651])
        if flip:
            T = T @ trimesh.transformations.rotation_matrix(np.pi, [0, 0, 1])
        sc.add_geometry(wl, node_name=name, transform=T)
    # sensor mast + XT32M2X mounted on its side (spin axis along +x = travel)
    mast = colored(trimesh.creation.box([0.06, 0.06, 0.80 - 0.372 - 0.05]), [120, 120, 120, 255])
    sc.add_geometry(mast, node_name="mast", transform=trimesh.transformations.translation_matrix([0.0, 0, 0.372 + (0.80 - 0.372 - 0.05) / 2]))   # lidar centre at 0.80 m, as in the sim
    return sc


def lathe(profile, sections=48):
    pts = np.array(profile, float)
    return trimesh.creation.revolve(pts, sections=sections)


def xt32m2x():
    # radius/height profile (m), base at z = 0: bottom dia 93 mm, top dia 89 mm, height 75 mm
    prof = [[0.0, 0.0], [0.0465, 0.0], [0.0465, 0.012], [0.0455, 0.020], [0.0445, 0.060], [0.0445, 0.075], [0.0, 0.075]]
    body = colored(lathe(prof), [235, 235, 240, 255])
    window = colored(lathe([[0.0448, 0.024], [0.0452, 0.024], [0.0452, 0.056], [0.0448, 0.056]]), [20, 20, 30, 255])
    sc = trimesh.Scene()
    sc.add_geometry(body, node_name="xt32m2x_body")
    sc.add_geometry(window, node_name="xt32m2x_window")
    return sc


def blk360():
    # H 155 mm, dia 80 mm, domed top housing the mirror head
    prof = [[0.0, 0.0], [0.038, 0.0], [0.040, 0.010], [0.040, 0.115], [0.036, 0.135], [0.026, 0.150], [0.0, 0.155]]
    body = colored(lathe(prof), [245, 245, 245, 255])
    band = colored(lathe([[0.0402, 0.095], [0.0405, 0.095], [0.0405, 0.112], [0.0402, 0.112]]), [200, 30, 40, 255])
    sc = trimesh.Scene()
    sc.add_geometry(body, node_name="blk360_body")
    sc.add_geometry(band, node_name="blk360_band")
    return sc


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    husky(sys.argv[1]).export(os.path.join(OUT, "husky_a300.glb"))
    xt32m2x().export(os.path.join(OUT, "hesai_xt32m2x.glb"))
    blk360().export(os.path.join(OUT, "leica_blk360_g2.glb"))
    for f in sorted(os.listdir(OUT)):
        print(f, os.path.getsize(os.path.join(OUT, f)))
