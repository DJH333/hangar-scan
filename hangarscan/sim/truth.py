"""TRUTH SIDE of the simulator: the only module that opens the object STL.

Rule 07 says each point must come from a simulated sensor measurement, and the
object STL may only be used to simulate sensors and to score. In this codebase:

  * TruthScene.cast()      : ray casting for simulated sensors (allowed).
  * TruthScene.clearance() : collision/clearance audit of robot bodies (allowed;
                             this is the "truth-side audit" of Rule 17).
  * hangarscan/eval/score.py opens the object STL again, only for scoring.

Nothing in hangarscan/autonomy/ imports this module. The pipeline receives only
sensor-frame measurements (range readings turned into xyz in the sensor frame)
and must estimate every pose itself. tests/test_isolation.py checks this.
"""
from __future__ import annotations

import numpy as np
import trimesh
from scipy.spatial import cKDTree

try:
    from trimesh.ray.ray_pyembree import RayMeshIntersector
except Exception:  # pragma: no cover - fallback without Embree (slow)
    from trimesh.ray.ray_triangle import RayMeshIntersector


class TruthScene:
    def __init__(self, hangar_path: str, object_path: str, as_built_sigma: float = 0.01, seed: int = 0):
        self.hangar = trimesh.load(hangar_path, force="mesh")
        # AS-BUILT DEVIATION: a real hangar differs from its design STL by about a
        # centimetre (wall flatness, deck sag, slab level). We bend the TRUE hangar
        # with a smooth random field so the pipeline's map (the unmodified STL)
        # is realistically imperfect, and map-based localization is not
        # artificially perfect.
        if as_built_sigma > 0:
            rng = np.random.default_rng(seed + 991)
            v = self.hangar.vertices.copy()
            field = np.zeros(len(v))
            for _ in range(6):
                k = rng.normal(0, 1, 3); k *= (2 * np.pi / rng.uniform(15, 60)) / np.linalg.norm(k)
                field += np.sin(v @ k + rng.uniform(0, 2 * np.pi))
            field *= as_built_sigma / max(field.std(), 1e-9)
            v += self.hangar.vertex_normals * field[:, None]
            self.hangar = trimesh.Trimesh(v, self.hangar.faces, process=False)
        self._object = trimesh.load(object_path, force="mesh")      # truth only
        # Identity of the simulated world, used only to match a run checkpoint
        # to the same object (hash of the mesh; never passed to the pipeline).
        import hashlib
        self.scene_id = hashlib.sha1(np.ascontiguousarray(self._object.vertices).tobytes()
                                     + np.ascontiguousarray(self._object.faces).tobytes()).hexdigest()
        self._n_hangar_faces = len(self.hangar.faces)
        self._scene = trimesh.util.concatenate([self.hangar, self._object])
        self._normals = self._scene.face_normals
        self._rays = RayMeshIntersector(self._scene)
        # Dense samples of the object surface for the clearance audit.
        n = int(min(2_000_000, max(50_000, self._object.area / 0.0015)))
        pts, _ = trimesh.sample.sample_surface(self._object, n, seed=1)
        self._obj_tree = cKDTree(pts)
        self._obj_prox = trimesh.proximity.ProximityQuery(self._object)
        self._hangar_prox = trimesh.proximity.ProximityQuery(self.hangar)
        hp, _ = trimesh.sample.sample_surface(self.hangar, int(self.hangar.area / 0.01), seed=2)
        self._hangar_tree = cKDTree(hp)

    # ------------------------------------------------------------------ sensing
    def cast(self, origins: np.ndarray, dirs: np.ndarray, chunk: int = 1_000_000):
        """First-hit ray cast. Returns (range [m] or inf, |cos incidence|)."""
        n = len(dirs)
        rng = np.full(n, np.inf)
        cosi = np.zeros(n)
        for s in range(0, n, chunk):
            o, d = origins[s:s + chunk], dirs[s:s + chunk]
            loc, iray, itri = self._rays.intersects_location(o, d, multiple_hits=False)
            if len(iray) == 0:
                continue
            r = np.linalg.norm(loc - o[iray], axis=1)
            rng[s + iray] = r
            cosi[s + iray] = np.abs(np.einsum("ij,ij->i", d[iray], self._normals[itri]))
        return rng, cosi

    # ---------------------------------------------------------------- collisions
    def clearance(self, points: np.ndarray):
        """Distance from robot-body sample points to the object and to the hangar.

        Returns (min distance to object, min distance to hangar) per query batch.
        """
        if len(points) == 0:
            return np.inf, np.inf
        d_obj, _ = self._obj_tree.query(points, distance_upper_bound=1.0)
        near = d_obj < 0.30
        if near.any():  # exact distance for the close ones
            _, dex, _ = self._obj_prox.on_surface(points[near])
            d_obj[near] = dex
            inside = self._object.contains(points[near])
            d_obj[np.flatnonzero(near)[inside]] = -1.0
        d_h, _ = self._hangar_tree.query(points, distance_upper_bound=2.0)
        nh = d_h < 0.30
        if nh.any():
            _, dex, _ = self._hangar_prox.on_surface(points[nh])
            d_h[nh] = dex
        return float(np.min(d_obj)), float(np.min(d_h))
