"""End-to-end autonomous run: object STL in, stitched PLY out.

    python -m hangarscan.run --object path/to/object.stl --out out/scan.ply

Mission timeline (simulated time):
  t = 0 s     All 10 BLK360s start a full-dome scan (30 s mode).
  t = 30 s    Search: background subtraction against the hangar map, then
              clustering into the object (see autonomy/world_model.py). The
              scanners deliver their full-resolution data cropped to the
              detected region.
  t = 35 s    Planning from the sensed world model; the crane and both Huskies
              start. Every lidar block is localized against the hangar map,
              cleaned of hangar returns and fused into the voxel accumulator.
  end         The last measurement of any platform = time to full scan.

Object-STL boundary: this file passes the object path ONLY to TruthScene
(simulated sensing and the collision audit). Every pose the pipeline uses is
estimated; the true poses go only to the ray caster and the audit.
"""
from __future__ import annotations

import argparse
import json
import os
import time

import numpy as np
import yaml

from . import checkpoint
from .calibration import design_pose, extrinsics_from_survey, simulate_installation, simulate_survey
from .geometry import apply_T, inv_T, pose_error
from .io_ply import write_ply
from .autonomy.hangar_map import HangarMap
from .autonomy.world_model import WorldModel
from .autonomy.localization import localize_block
from .autonomy.merge import SENSOR_CODES, VoxelAccumulator, final_filter, remove_hangar
from .autonomy import planner
from .sim.truth import TruthScene
from .sim.sensors import BLK360, XT32
from .sim import motion

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _load(p):
    with open(os.path.join(ROOT, p)) as f:
        return yaml.safe_load(f)


def ray_hits_box(o, d, lo, hi):
    """Slab test: True where the ray from o along d intersects the box."""
    with np.errstate(divide="ignore", invalid="ignore"):
        inv = 1.0 / d
        t1 = (lo - o) * inv; t2 = (hi - o) * inv
    tmin = np.nanmax(np.minimum(t1, t2), axis=1)
    tmax = np.nanmin(np.maximum(t1, t2), axis=1)
    return (tmax >= np.maximum(tmin, 0.0))


class Run:
    def __init__(self, object_stl, out_ply, quick=False, resume=True, seed=None):
        self.t_wall = time.time()
        self.S = _load("config/sensors.yaml")["sensors"]
        self.C = _load("config/system.yaml")
        self.P = self.C["pipeline"]
        if seed is not None:                 # variance studies only: a different random draw of the same world
            self.C["seed"] = int(seed)
        self.rng = np.random.default_rng(self.C["seed"])
        # Separate stream for the viewer's point sample, so the presentation
        # export can never change what the simulation draws.
        self.rng_view = np.random.default_rng([self.C["seed"], 7919])
        self.quick = quick
        self.out_ply = out_ply
        self.events = []
        self.log_lines = []
        hangar = os.path.join(ROOT, self.C["hangar"]["stl"])
        self.truth = TruthScene(hangar, object_stl, as_built_sigma=0.01, seed=self.C["seed"])   # truth side
        self.hmap = HangarMap(hangar)                                                         # pipeline map
        self.wm = WorldModel()
        self.acc = VoxelAccumulator(self.P["merge_voxel_m"])
        self.blk = BLK360(self.S["leica_blk360_g2"])
        # checkpoint for resuming an interrupted run (see checkpoint.py)
        os.makedirs(os.path.dirname(os.path.abspath(out_ply)), exist_ok=True)   # output folder may not exist yet
        self.ck_path = checkpoint.path_for(out_ply)
        self.ck_fp = checkpoint.fingerprint(self.truth.scene_id, ROOT, quick, self.C["seed"])
        self.ck = checkpoint.load(self.ck_path, self.ck_fp) if resume else None
        self._ck_last = time.time()
        self.stats = {"blocks": 0, "loc_ok": 0, "pose_err_before": [], "pose_err_after": [],
                      "points_raw": 0, "points_object": 0}
        self.collisions = []
        self.min_clear = {}
        self.events = []            # (sim time, message) for the viewer timeline
        self.replay_pts = []        # time-stamped sample of object points for the viewer

    # ------------------------------------------------------------ checkpoints
    _CK_SKIP = {"truth", "hmap", "blk", "S", "C", "P", "t_wall", "ck", "ck_path", "ck_fp", "_ck_last"}

    def save_ckpt(self, phase, local=None):
        st = {k: v for k, v in self.__dict__.items() if k not in self._CK_SKIP}
        payload = {"fingerprint": self.ck_fp, "phase": phase, "self": st, "local": local,
                   "wall_elapsed": time.time() - self.t_wall}
        t0 = time.time()
        checkpoint.save(self.ck_path, payload)
        self._ck_last = time.time()
        self.log(f"checkpoint saved ({phase}, {os.path.getsize(self.ck_path) / 1e6:.0f} MB, {time.time() - t0:.1f} s)")

    def restore_ckpt(self):
        ck = self.ck
        self.__dict__.update(ck["self"])
        self.t_wall = time.time() - ck["wall_elapsed"]     # wall time counts compute only, not downtime
        self.stats["resumed"] = self.stats.get("resumed", 0) + 1
        self.log(f"resumed from checkpoint ({ck['phase']}, {ck['wall_elapsed']:.0f} s of compute already done)")

    def log(self, msg, t=None):
        line = f"[{'' if t is None else f't={t:7.1f}s '}{time.time() - self.t_wall:6.1f}s wall] {msg}"
        print(line, flush=True)
        self.log_lines.append(line)
        if t is not None:
            self.events.append((float(t), msg))

    # ------------------------------------------------------------ phase 1
    def fixed_scans(self):
        F = self.C["fixed_scanners"]
        self.fixed = []
        for m in F["mounts"]:
            Td = design_pose(m)
            Tt = simulate_installation(Td, F, self.rng)       # truth (simulator only)
            Ts = simulate_survey(Tt, F, self.rng)             # survey measurement
            Te, _ = extrinsics_from_survey(Ts, F)             # what the pipeline uses
            self.fixed.append({"id": m["id"], "T_true": Tt, "T_est": Te})
            e = pose_error(Te, Tt)
            self.log(f"{m['id']}: calibration error {1000*e[0]:.1f} mm / {e[1]*1000:.1f} mdeg")
        thr = self.P["object_min_dist_to_hangar_m"]
        for si, f in enumerate(self.fixed):
            dirs = self.blk.dome_dirs(subsample=self.P["search_subsample"])
            ps, valid, sig = self.blk.scan(self.truth, f["T_true"], dirs, self.rng)
            pw = apply_T(f["T_est"], ps)
            keep = remove_hangar(self.hmap, pw, sig, base=thr)
            self.wm.carve(f["T_est"][:3, 3], pw, self.rng)
            self.wm.carve(f["T_est"][:3, 3], pw, self.rng, max_rays=2_000_000, z_band=(0.0, 2.5))
            self.wm.add_object_points(pw[keep], source_bit=si)
        mask = self.wm.object_mask(self.P["cluster_min_points"])
        bb = self.wm.bbox(mask)
        self.log(f"search scans done; object voxels: {int(mask.sum())}", t=30.0)
        return bb

    def fixed_roi(self, bb):
        lo, hi = bb[0] - 1.5, bb[1] + 1.5
        corners = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
        for si, f in enumerate(self.fixed):
            Ti = inv_T(f["T_est"])
            cs = apply_T(Ti, np.vstack([corners, 0.5 * (lo + hi)]))
            o = f["T_est"][:3, 3]
            inside = np.all((o[:2] >= lo[:2]) & (o[:2] <= hi[:2]))
            if inside:
                azw, elw = None, None
            else:
                az = np.degrees(np.arctan2(cs[:, 1], cs[:, 0]))
                el = np.degrees(np.arctan2(cs[:, 2], np.hypot(cs[:, 0], cs[:, 1])))
                ac = az[-1]
                da = (az - ac + 180) % 360 - 180
                azw = (ac + da.min() - 2.0, ac + da.max() + 2.0)
                elw = (el.min() - 2.0, el.max() + 2.0)
            sub = 2 if self.quick else 1
            dirs = self.blk.dome_dirs(subsample=sub, az_win=azw, el_win=elw)
            ps, valid, sig = self.blk.scan(self.truth, f["T_true"], dirs, self.rng)
            pw = apply_T(f["T_est"], ps)
            keep = remove_hangar(self.hmap, pw, sig)
            self.acc.add(pw[keep], sig[keep], o, SENSOR_CODES["blk360"])
            self._sample_replay(pw[keep], 30.0, SENSOR_CODES["blk360"], 6000)
            self.wm.add_object_points(pw[keep], source_bit=si)
            self.wm.carve(o, pw, self.rng, max_rays=300000)
            self.wm.carve(o, pw, self.rng, max_rays=2_000_000, z_band=(0.0, 2.5))   # floor band for the Huskies
            self.stats["points_raw"] += len(pw); self.stats["points_object"] += int(keep.sum())
            self.log(f"{f['id']}: ROI scan {len(dirs)} rays, {int(keep.sum())} object points")

    # ------------------------------------------------------------ lidar blocks
    def process_lidar(self, name, code, xt, T_true, T_est, t, scan, on_block, bbox, dec, az_sub, prior):
        """Simulate one moving lidar along a trajectory, in localization blocks."""
        lo, hi = bbox
        nb = int(round(self.P["block_seconds"] / motion.DT))
        dirs_full, ch_full = xt.rev_dirs(az_sub=az_sub)
        sparse = np.zeros(len(dirs_full), bool); sparse[::8] = True
        # Revolutions to simulate: every `dec`-th one, and only while the sensor
        # sweeps (moves across its own scan plane). While it is parked or moves
        # inside its own plane it re-measures the same slice; skipping those
        # revolutions only loses data (conservative, compute-only shortcut).
        useful = np.ones(len(t), bool) if scan is None else np.asarray(scan, bool)
        idx = np.flatnonzero(useful)[::dec]
        last_t = None
        for b0 in range(0, len(idx), max(1, nb // dec)):
            ks = idx[b0:b0 + max(1, nb // dec)]
            pts_w, sig_w, org_w = [], [], []
            for k in ks:
                Tt, Te = T_true[k], T_est[k]
                dw = dirs_full @ Te[:3, :3].T
                roi = ray_hits_box(np.broadcast_to(Te[:3, 3], dw.shape), dw, lo, hi)
                use = roi | sparse
                (ps, valid, sig), = xt.scan_revs(self.truth, [Tt], dirs_full[use], ch_full[use], self.rng)
                pw = apply_T(Te, ps)
                pts_w.append(pw); sig_w.append(sig); org_w.append(np.broadcast_to(Te[:3, 3], pw.shape))
            if not pts_w:
                continue
            P = np.concatenate(pts_w); Sg = np.concatenate(sig_w); O = np.concatenate(org_w)
            Tc, info = localize_block(self.hmap, P, prior, self.rng)
            self.stats["blocks"] += 1
            # diagnostic only (never fed back): pose error before/after map matching
            kmid = ks[len(ks) // 2]
            e0 = pose_error(T_est[kmid], T_true[kmid])[0]
            e1 = pose_error(Tc @ T_est[kmid], T_true[kmid])[0]
            self.stats["pose_err_before"].append(e0); self.stats["pose_err_after"].append(e1)
            self.stats.setdefault("per_sensor", {}).setdefault(name, []).append((e0, e1, info.get("status")))
            if info.get("status") == "ok":
                self.stats["loc_ok"] += 1
                P = apply_T(Tc, P); O = apply_T(Tc, O)
            keep = remove_hangar(self.hmap, P, Sg)
            # Object returns must lie in the detected object's region (bbox + margin).
            keep &= np.all((P >= lo) & (P <= hi), axis=1)
            if on_block is not None:
                on_block(P, O, keep)
            self.acc.add(P[keep], Sg[keep], O[keep], code)
            self._sample_replay(P[keep], float(t[ks[-1]]), code, 400)
            # World model (planning map): mobile-sensor returns in the lowest map cell
            # (below 25 cm) are not added. A small tilt error in a mobile pose lifts a
            # floor return 10 m away by >10 cm, and such returns showed up as phantom
            # low "obstacles" that boxed a Husky in (seed study, decisions log C-28).
            # Real low objects are mapped by the fixed scanners (multi-view), and
            # anything a Husky could hit also extends above 25 cm. The fused point
            # cloud is not affected by this filter.
            self.wm.add_object_points(P[keep & (P[:, 2] > self.P.get("mobile_min_obstacle_z_m", 0.25))])
            self.stats["points_raw"] += len(P); self.stats["points_object"] += int(keep.sum())
            if keep.any():
                last_t = t[ks[-1]]
        return last_t

    # ------------------------------------------------------------ ground exploration
    def husky_explore(self, bb, roi, T0, resume=None):
        """Event-driven exploration by the two Huskies on a shared world model.

        Loop: the robot whose clock is earliest takes the nearest open scan
        segment it can reach (own half first), drives it, and its lidar data
        updates the shared map (free space near the floor + object returns).
        Unknown space under the object opens up as the robots see it, and new
        segments appear. A robot stops when nothing reachable is left."""
        g = self.C["ground_robots"]
        floor = self.C["hangar"]["clear_floor"]
        flo = (floor["x"][0] + 1.5, floor["y"][0] + 1.5); fhi = (floor["x"][1] - 1.5, floor["y"][1] - 1.5)
        cx = 0.5 * (bb[0][0] + bb[1][0])
        raw = planner.raw_lanes(bb[0], bb[1], g)
        # Hangar structure the Huskies could hit (from the hangar map only):
        # every map sample between 3 cm and robot height + margin, inside the walls.
        hm = self.hmap.pts
        low = hm[(hm[:, 2] > 0.03) & (hm[:, 2] < g["overall_height_m"] + g["clearance_margin_m"])]
        si, sok = self.wm.idx(low)
        static = np.zeros(self.wm.shape[:2], bool)
        si = si[sok]
        static[si[:, 0], si[:, 1]] = True
        lo_, hi_ = self.hmap.inner_lo, self.hmap.inner_hi
        xc = self.wm.lo[0] + (np.arange(self.wm.shape[0]) + 0.5) * self.wm.vox
        yc = self.wm.lo[1] + (np.arange(self.wm.shape[1]) + 0.5) * self.wm.vox
        inside = ((xc[:, None] > lo_[0] + 0.3) & (xc[:, None] < hi_[0] - 0.3) &
                  (yc[None, :] > lo_[1] + 0.3) & (yc[None, :] < hi_[1] - 0.3))
        static &= inside
        dec_h = self.P.get("xt32_rev_decimation_husky", 4) * (2 if self.quick else 1)
        pe = g["pose_error"]
        prior = {"t": 3 * pe["bias_xyz_m"] + 0.02, "r_deg": 3 * pe["bias_rpy_deg"] + 0.1}
        R = []
        for u in g["units"]:
            west = u["dock"][0] <= cx
            R.append({"id": u["id"], "tl": motion.GroundTimeline(g, u["dock"][0], u["dock"][1], np.radians(u["dock_yaw"]), t0=T0),
                      "xt": XT32(self.S["hesai_xt32m2x"], self.rng), "west": west, "done": False,
                      "last": None, "nseg": 0})
        done_cells = np.zeros(self.wm.shape[:2], bool)
        vox = self.wm.vox

        def carve_cb(P, O, keep):
            self.wm.carve(O, P, self.rng, max_rays=150000, z_band=(0.0, 2.5))
            # (object points are added to the world model in process_lidar)

        def mark_done(a, b):
            n = int(np.hypot(b[0] - a[0], b[1] - a[1]) / (vox * 0.5)) + 2
            r = int(np.ceil(1.5 / vox))
            for f in np.linspace(0, 1, n):
                i = int((a[0] + f * (b[0] - a[0]) - self.wm.lo[0]) / vox); j = int((a[1] + f * (b[1] - a[1]) - self.wm.lo[1]) / vox)
                done_cells[max(0, i - r):i + r + 1, max(0, j - r):j + r + 1] = True

        it = 0
        if resume is not None:              # continue exploration from a checkpoint
            R, done_cells, it = resume["R"], resume["done_cells"], resume["it"]
        while any(not r_["done"] for r_ in R) and it < 400:
            if time.time() - self._ck_last > float(os.environ.get("HANGARSCAN_CKPT_EVERY", self.P.get("checkpoint_every_s", 120))):
                self.save_ckpt("husky_partial", {"R": R, "done_cells": done_cells, "it": it})
            it += 1
            r = min((x for x in R if not x["done"]), key=lambda x: x["tl"].t[-1])
            other = [x for x in R if x is not r]
            mask = self.wm.object_mask(self.P["cluster_min_points"])
            grid = planner.traversability(self.wm, mask, g, bb[0] - 3.0, bb[1] + 3.0, flo, fhi, static_obstacles=static)
            B = grid.blocked
            st = r["tl"].st[-1]
            # the robot's own footprint is known free
            i0, j0 = grid.ij(st[:2]); k = int(np.ceil(0.9 / vox))
            B[max(0, i0 - k):i0 + k + 1, max(0, j0 - k):j0 + k + 1] = False
            B_map = B.copy()        # blocked by the map alone (before the other robot's path is added)
            # keep clear of the other robot's committed path from now on
            tnow = r["tl"].t[-1]
            for o in other:
                to, so = np.array(o["tl"].t), np.array(o["tl"].st)
                # only the stretch of the other robot's path that overlaps our
                # next ~90 s matters; blocking all of it can fence a robot in
                fut = so[(to >= tnow - 5.0) & (to <= tnow + 90.0)][::5]
                if len(fut) == 0:
                    fut = so[-1:]
                kk = int(np.ceil(1.8 / vox))
                for q in fut:
                    a, b_ = grid.ij(q[:2])
                    B[max(0, a - kk):a + kk + 1, max(0, b_ - kk):b_ + kk + 1] = True
            segs = planner.open_segments(grid, raw, done_cells)
            mine = [sg for sg in segs if ((0.5 * (sg[0][0] + sg[1][0]) < cx) == r["west"])]
            theirs = [sg for sg in segs if sg not in mine]
            pos = (st[0], st[1])
            dist = lambda sg: min(np.hypot(sg[0][0] - pos[0], sg[0][1] - pos[1]), np.hypot(sg[1][0] - pos[0], sg[1][1] - pos[1]))
            # own half first (nearest first), then help with the other half
            order = [(0, a, b) for a, b in sorted(mine, key=dist)[:12]] + [(0, a, b) for a, b in sorted(theirs, key=dist)[:12]]
            chosen = None
            for _, a, b in order:
                if np.hypot(b[0] - pos[0], b[1] - pos[1]) < np.hypot(a[0] - pos[0], a[1] - pos[1]):
                    a, b = b, a
                path = planner.astar(grid, pos, a)
                if path is not None:
                    chosen = (a, b, path)
                    break
            if chosen is None and any(not o["done"] for o in other) and r.get("waits", 0) < 12:
                # Blocked (often by the other robot's committed path): wait and replan.
                r["tl"].wait(20.0)
                r["waits"] = r.get("waits", 0) + 1
                continue
            if chosen is None:
                i0, j0 = grid.ij(pos)
                ring = B[max(0, i0 - 6):i0 + 7, max(0, j0 - 6):j0 + 7]
                ring_m = B_map[max(0, i0 - 6):i0 + 7, max(0, j0 - 6):j0 + 7]
                self.log(f"{r['id']}: stop diagnostics: {len(segs)} open segments, "
                         f"{len(mine)} in own half, blocked fraction within 1.5 m = {ring.mean():.2f} "
                         f"(map alone {ring_m.mean():.2f}; other robot done: {all(o['done'] for o in other)}; "
                         f"waits used {r.get('waits', 0)}) at {np.round(pos, 1)}", t=tnow)
                r["done"] = True
                self.log(f"{r['id']}: no reachable open segment; exploration finished ({r['nseg']} segments)", t=tnow)
                continue
            a, b, path = chosen
            r["waits"] = 0
            self.log(f"{r['id']}: segment {r['nseg'] + 1} {np.round(a, 1)} -> {np.round(b, 1)}", t=tnow)
            k0 = len(r["tl"].t) - 1
            r["tl"].drive(path[1:], scan=True)
            r["tl"].drive([b], scan=True)
            mark_done(a, b)
            r["nseg"] += 1
            t, stt, _, seg = r["tl"].arrays()
            t, stt, seg = t[k0:], stt[k0:], seg[k0:]
            Tt = motion.husky_sensor_poses(stt, g)
            E = motion.odometry_errors(t, seg, pe, self.rng)
            Te = [x @ y for x, y in zip(Tt, E)]
            lt = self.process_lidar(r["id"], SENSOR_CODES["husky"], r["xt"], Tt, Te, t, None, carve_cb, roi, dec_h,
                                    self.P.get("xt32_az_sub_husky", 2), prior)
            if lt is not None:
                r["last"] = lt
        out = {}
        self.husky_traj = []
        for r in R:
            t, st, _, _ = r["tl"].arrays()
            self.husky_traj.append((r["id"], t, st))
            out[r["id"]] = r["last"]
            self.log(f"{r['id']}: {r['nseg']} segments, path {self._path_len(st):.0f} m, last object data t={r['last']}")
            self.audit(r["id"], t, lambda k, st=st: self._husky_points(st[k], g))
        self._husky_pair_check()
        return out

    # ------------------------------------------------------------ audit
    def audit(self, name, t, pts_fn, every=1.0):
        step = max(1, int(round(every / motion.DT)))
        mn_o, mn_h = np.inf, np.inf
        where_h = None
        for k in range(0, len(t), step):
            pts = pts_fn(k)
            do, dh = self.truth.clearance(pts)
            if dh < mn_h:
                where_h = (float(t[k]), np.round(pts.mean(axis=0), 2).tolist())
            mn_o, mn_h = min(mn_o, do), min(mn_h, dh)
            if do < 0.02:
                self.collisions.append({"t": float(t[k]), "robot": name, "with": "object", "clearance_m": do,
                                        "at": np.round(pts.mean(axis=0), 2).tolist()})
            if dh < 0.0:
                self.collisions.append({"t": float(t[k]), "robot": name, "with": "hangar", "clearance_m": dh,
                                        "at": np.round(pts.mean(axis=0), 2).tolist()})
        self.min_clear[name] = {"object_m": round(float(mn_o), 3) if np.isfinite(mn_o) else ">1.0",
                                "hangar_m": round(float(mn_h), 3), "hangar_closest_at": where_h}

    # ------------------------------------------------------------ main
    def run_crane(self, T0, roi):
        end_times = self.ph["end_times"]
        mask = self.wm.object_mask(self.P["cluster_min_points"])
        cc = self.C["crane"]
        moves = planner.plan_crane(self.wm, mask, cc, lambda m: self.log(m, t=T0))
        tl = motion.CraneTimeline(cc, [cc["parked"]["bridge_x"], cc["parked"]["trolley_y"], cc["hoisted_head"]["z_max"]], t0=T0)
        for mv in moves:
            tl.move(mv["to"], mv["scan"], mv["label"])
        t, xyz, scanf, seg = tl.arrays()
        self.crane_traj = (t, xyz)
        xt_rigid = XT32(self.S["hesai_xt32m2x"], self.rng)
        xt_head = XT32(self.S["hesai_xt32m2x"], self.rng)
        dec_c = self.P["xt32_rev_decimation"] * (3 if self.quick else 1)
        vel = np.gradient(xyz, t, axis=0)
        sweeping = {"rigid": np.abs(vel[:, 0]) > 0.05,      # spin axis x: sweeps when moving along x
                    "head": np.abs(vel[:, 1]) > 0.05}       # spin axis y: sweeps when moving along y
        for which, xt, code, pe in (("rigid", xt_rigid, SENSOR_CODES["crane_rigid"], cc["rigid_lidar"]["pose_error"]),
                                    ("head", xt_head, SENSOR_CODES["crane_head"], cc["hoisted_head"]["pose_error"])):
            Tt = motion.crane_sensor_poses(xyz, t, cc, which, self.rng)
            E = motion.odometry_errors(t, seg, pe, self.rng)
            Te = [a @ b for a, b in zip(Tt, E)]
            prior = {"t": 3 * pe["bias_xyz_m"] + 0.01, "r_deg": 3 * pe["bias_rpy_deg"] + 0.05}
            lt = self.process_lidar(f"crane_{which}", code, xt, Tt, Te, t, sweeping[which], None, roi, dec_c,
                                   self.P.get("xt32_az_sub_crane", 2), prior)
            end_times[f"crane_{which}"] = lt
            self.log(f"crane {which} lidar done; last object data at t={lt}", t=lt)
        self.audit("crane_head", t, lambda k: self._head_points(xyz[k], cc))


    def execute(self):
        T0 = 35.0
        ck = self.ck
        if ck is not None:
            self.restore_ckpt()
        if not checkpoint.reached(ck, "fixed"):
            bb = self.fixed_scans()
            if bb is None:
                raise RuntimeError("no object found by the fixed scanners (crane search fallback: TODO)")
            self.log(f"object bbox lo={np.round(bb[0], 2)} hi={np.round(bb[1], 2)}", t=30.0)
            self.fixed_roi(bb)
            mask = self.wm.object_mask(self.P["cluster_min_points"])
            bb = self.wm.bbox(mask)
            self.log(f"refined bbox lo={np.round(bb[0], 2)} hi={np.round(bb[1], 2)}", t=T0)
            self.ph = {"bb": bb, "roi": (bb[0] - 2.0, bb[1] + 2.0), "end_times": {"blk360": 30.0}}
            self.save_ckpt("fixed")
        bb, roi, end_times = self.ph["bb"], self.ph["roi"], self.ph["end_times"]

        # ---- crane
        if not checkpoint.reached(ck, "crane"):
            self.run_crane(T0, roi)
            self.save_ckpt("crane")

        # ---- Huskies: explore and scan (see husky_explore)
        if not checkpoint.reached(ck, "husky"):
            resume = ck["local"] if (ck is not None and ck["phase"] == "husky_partial") else None
            end_times.update(self.husky_explore(bb, roi, T0, resume=resume))
            self.save_ckpt("husky")

        # ---- merge
        p, cnt, sensor, sig = self.acc.result()
        self.log(f"fused voxels: {len(p)}")
        p, sensor = final_filter(p, cnt, sensor, sig, self.log)
        if len(p) > self.P["final_max_points"]:
            k = self.rng.choice(len(p), self.P["final_max_points"], replace=False)
            p, sensor = p[k], sensor[k]
        os.makedirs(os.path.dirname(os.path.abspath(self.out_ply)), exist_ok=True)
        write_ply(self.out_ply, p, sensor)
        self.final_xyz = p
        t_full = max(v for v in end_times.values() if v is not None)
        summary = {
            "time_to_full_scan_s": round(float(t_full), 1),
            "time_to_full_scan_min": round(float(t_full) / 60, 2),
            "end_times_s": {k: (None if v is None else round(float(v), 1)) for k, v in end_times.items()},
            "points_output": int(len(p)),
            "blocks": self.stats["blocks"], "blocks_localized": self.stats["loc_ok"],
            "mobile_pose_err_mm_before_map_match_median": round(1000 * float(np.median(self.stats["pose_err_before"])), 2),
            "mobile_pose_err_mm_after_map_match_median": round(1000 * float(np.median(self.stats["pose_err_after"])), 2),
            "pose_err_mm_by_sensor_median_before_after": {
                k: [round(1000 * float(np.median([a for a, _, _ in v])), 1), round(1000 * float(np.median([b for _, b, _ in v])), 1),
                    round(1000 * float(np.percentile([b for _, b, _ in v], 95)), 1)]
                for k, v in self.stats.get("per_sensor", {}).items()},
            "collisions": self.collisions, "min_clearance": self.min_clear,
            "battery": self._battery(end_times),
            "wall_time_s": round(time.time() - self.t_wall, 1),
            "resumed_from_checkpoint": int(self.stats.get("resumed", 0)),
            "seed": int(self.C["seed"]),
        }
        self.log(json.dumps(summary, indent=1))
        with open(os.path.splitext(self.out_ply)[0] + "_runlog.json", "w") as f:
            json.dump({"summary": summary, "log": self.log_lines}, f, indent=1)
        self.export_replay(summary)
        checkpoint.remove(self.ck_path)     # finished: the checkpoint is no longer needed
        return summary

    # ------------------------------------------------------------ replay (viewer)
    def _sample_replay(self, P, t, code, n):
        if len(P) == 0:
            return
        k = self.rng_view.choice(len(P), min(n, len(P)), replace=False)
        self.replay_pts.append((P[k].astype(np.float32), np.full(len(k), t, np.float32), np.full(len(k), code, np.uint8)))

    def export_replay(self, summary):
        """Everything the viewer needs to play the run back (truth-side poses are fine
        here: this is presentation, not the pipeline)."""
        base = os.path.splitext(self.out_ply)[0]
        step = int(round(1.0 / motion.DT))
        tracks = {}
        if hasattr(self, "crane_traj"):
            t, xyz = self.crane_traj
            tracks["crane"] = {"t": np.round(t[::step], 2).tolist(), "xyz": np.round(xyz[::step], 3).tolist(),
                               "rigid_z": self.C["crane"]["rigid_lidar"]["z"]}
        for rid, t, st in getattr(self, "husky_traj", []):
            d = np.concatenate([[0], np.cumsum(np.hypot(np.diff(st[:, 0]), np.diff(st[:, 1])))])
            tracks[rid] = {"t": np.round(t[::step], 2).tolist(), "xy_yaw": np.round(st[::step], 3).tolist(),
                           "dist": np.round(d[::step], 3).tolist()}
        fixed = [{"id": f["id"], "T": np.round(f["T_true"], 5).tolist(),
                  "inverted": bool(f["T_true"][2, 2] < 0)} for f in self.fixed]
        F = self.C["fixed_scanners"]
        rep = {
            "summary": summary,
            "tracks": tracks,
            "fixed_scanners": fixed,
            "survey_targets": F.get("survey_targets", []),
            "events": [{"t": round(a, 1), "msg": b} for a, b in self.events],
            "collisions": self.collisions,
            "sensors": {
                "blk360": {"range_m": self.S["leica_blk360_g2"]["simulated"]["range_m"]["max"], "el_min_deg": -45, "el_max_deg": 90},
                "xt32m2x": {"range_m": self.S["hesai_xt32m2x"]["simulated"]["range_m"]["max"],
                            "fan_deg": [-20.8, 19.5]},
            },
            "husky": {k: self.C["ground_robots"][k] for k in ("footprint_m", "body_height_m", "sensor_height_m")},
            "sensor_codes": SENSOR_CODES,
        }
        with open(base + "_replay.json", "w") as f:
            json.dump(rep, f)
        if self.replay_pts:
            P = np.concatenate([a for a, _, _ in self.replay_pts])
            T = np.concatenate([b for _, b, _ in self.replay_pts])
            C = np.concatenate([c for _, _, c in self.replay_pts])
            # show only samples that survived into the final cloud (within 5 cm of it)
            if getattr(self, "final_xyz", None) is not None and len(self.final_xyz):
                from scipy.spatial import cKDTree
                d, _ = cKDTree(self.final_xyz).query(P, distance_upper_bound=0.05)
                ok = np.isfinite(d)
                P, T, C = P[ok], T[ok], C[ok]
            o = np.argsort(T, kind="stable")
            buf = np.empty(len(P), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("t", "<f4"), ("s", "u1"), ("pad", "u1", 3)])
            buf["x"], buf["y"], buf["z"] = P[o, 0], P[o, 1], P[o, 2]
            buf["t"], buf["s"] = T[o], C[o]
            buf.tofile(base + "_replay_points.bin")

    # ------------------------------------------------------------ helpers
    def _path_len(self, st):
        return float(np.sum(np.hypot(np.diff(st[:, 0]), np.diff(st[:, 1]))))

    def _husky_points(self, s, g):
        L, W = g["footprint_m"]["length"], g["footprint_m"]["width"]
        H = g["body_height_m"]
        u = np.linspace(-0.5, 0.5, 5)
        loc = np.array([[a * L, b * W, z] for a in u for b in u for z in (0.15, H)] +
                       [[0.0, 0.0, g["sensor_height_m"] + 0.05], [0.0, 0.0, g["sensor_height_m"] - 0.05]])
        c, s_ = np.cos(s[2]), np.sin(s[2])
        R = np.array([[c, -s_, 0], [s_, c, 0], [0, 0, 1]])
        return loc @ R.T + np.array([s[0], s[1], 0.0])

    def _head_points(self, q, cc):
        h = 0.35
        u = np.linspace(-h, h, 4)
        box = np.array([[a, b, c] for a in u for b in u for c in u]) + q
        # Cable points stop at 19.0 m: the hangar STL contains the crane bridge,
        # trolley and hook parked at x = -12 m, and our crane is not in the ray-cast
        # scene, so the moving cable would otherwise "collide" with the parked copy.
        cable = np.array([[q[0], q[1], z] for z in np.arange(q[2] + h, 19.0, 0.5)])
        pts = np.vstack([box, cable]) if len(cable) else box
        # The STL's parked hook block (trolley y = 6 at bridge x = -12, hook down to
        # 19.5 m) IS our crane's hook, so head/cable points within 1.5 m of it are
        # not hangar collisions.
        parked = np.array([-12.0, 6.0, 19.5])
        return pts[np.linalg.norm(pts - parked, axis=1) > 1.5]

    def _husky_pair_check(self):
        if len(self.husky_traj) < 2:
            return
        (_, t1, s1), (_, t2, s2) = self.husky_traj[:2]
        t = np.arange(max(t1[0], t2[0]), min(t1[-1], t2[-1]), 0.5)
        if len(t) == 0:
            return
        a = np.stack([np.interp(t, t1, s1[:, 0]), np.interp(t, t1, s1[:, 1])], 1)
        b = np.stack([np.interp(t, t2, s2[:, 0]), np.interp(t, t2, s2[:, 1])], 1)
        d = np.linalg.norm(a - b, axis=1)
        self.min_clear["husky_pair_centre_m"] = round(float(d.min()), 2)
        for k in np.flatnonzero(d < 1.25):
            self.collisions.append({"t": float(t[k]), "robot": "HUSKY-1/HUSKY-2", "with": "robot", "centre_dist_m": float(d[k])})

    def _battery(self, end_times):
        g = self.C["ground_robots"]["battery"]
        out = {}
        for rid, t, st in getattr(self, "husky_traj", []):
            dur_h = (t[-1] - t[0]) / 3600
            out[rid] = {"runtime_used_pct": round(100 * dur_h / g["runtime_h"], 1), "recharge_needed": bool(dur_h > g["runtime_h"])}
        n = self.S["leica_blk360_g2"]["simulated"]["battery"]["scans_per_charge_assumed"]
        out["blk360_each"] = {"scans": 1, "battery_used_pct": round(100 / n, 1)}
        return out


def main():
    ap = argparse.ArgumentParser(description="Autonomous hangar scan: object STL -> stitched PLY")
    ap.add_argument("--object", required=True, help="object STL (used ONLY by the simulator's ray caster/audit)")
    ap.add_argument("--out", default="out/scan.ply")
    ap.add_argument("--fine", action="store_true",
                    help="finer simulation (more rays/revolutions). Tested: same coverage, worse RMS, ~1.7x memory; not the default")
    ap.add_argument("--quick", action="store_true", help="(deprecated no-op; the default is the tested setting)")
    ap.add_argument("--seed", type=int, default=None,
                    help="random seed of the simulated noise (default: config). For variance studies, not tuning")
    ap.add_argument("--no-resume", action="store_true",
                    help="ignore any checkpoint from an interrupted run of the same object and start fresh")
    a = ap.parse_args()
    # The default ("standard") setting is the one all results were tested with.
    Run(a.object, a.out, quick=not a.fine, resume=not a.no_resume, seed=a.seed).execute()


if __name__ == "__main__":
    main()
