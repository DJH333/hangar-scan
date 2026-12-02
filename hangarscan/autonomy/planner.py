"""Scan planning from the sensed world model (no object geometry is read).

Crane (both lidars ride the same trolley):
  * Rigid trolley lidar: lanes along x (push-broom across y-z sections) over the
    detected footprint, with the hoisted head raised.
  * Hoisted head lidar: lanes along y (push-broom across x-z sections, which
    see the x-facing faces). The head is lowered per lane as far as the sensed
    top surface allows, keeping clear of every occupied or unknown voxel.

Huskies: a ring around the footprint at a fixed standoff, plus lanes along x
and y UNDER the object wherever the sensed clearance allows. Unknown space in
the object region counts as blocked. Lanes are cut into traversable pieces,
the two robots split the work into west and east halves, and connecting paths
use A* on the traversability grid.

All spacings and margins come from config and are the same for every object.
"""
from __future__ import annotations

import heapq

import numpy as np
from scipy import ndimage


# ------------------------------------------------------------------ helpers
def obstacle_top(wm, mask, region_lo, region_hi):
    """Per-column top of everything the crane must stay above (occupied, plus
    unknown space inside the object region up to 1 m above the sensed top)."""
    occ = mask
    nz = wm.shape[2]
    zc = wm.lo[2] + (np.arange(nz) + 0.5) * wm.vox
    top = np.full(wm.shape[:2], -np.inf)
    anyo = occ.any(axis=2)
    top[anyo] = zc[nz - 1 - np.argmax(occ[:, :, ::-1], axis=2)][anyo]
    bb = wm.bbox(mask)
    if bb is not None:
        zlim = bb[1][2] + 0.5
        unk = wm.unknown(mask)
        unk[:, :, zc > zlim] = False
        ii = np.arange(wm.shape[0]); jj = np.arange(wm.shape[1])
        xc = wm.lo[0] + (ii + 0.5) * wm.vox; yc = wm.lo[1] + (jj + 0.5) * wm.vox
        inr = ((xc[:, None] >= region_lo[0]) & (xc[:, None] <= region_hi[0]) &
               (yc[None, :] >= region_lo[1]) & (yc[None, :] <= region_hi[1]))
        unk &= inr[:, :, None]
        anyu = unk.any(axis=2)
        ut = np.where(anyu, zc[nz - 1 - np.argmax(unk[:, :, ::-1], axis=2)], -np.inf)
        top = np.maximum(top, ut)
    return top


def corridor_max(wm, top, p0, p1, half_width):
    """Max of `top` over a straight corridor between two xy points."""
    n = int(np.ceil(np.hypot(*(np.array(p1) - p0)) / (wm.vox * 0.5))) + 2
    xs = np.linspace(p0[0], p1[0], n); ys = np.linspace(p0[1], p1[1], n)
    r = int(np.ceil(half_width / wm.vox))
    i = np.floor((xs - wm.lo[0]) / wm.vox).astype(int)
    j = np.floor((ys - wm.lo[1]) / wm.vox).astype(int)
    m = -np.inf
    for a in range(-r, r + 1):
        for b in range(-r, r + 1):
            ii = np.clip(i + a, 0, wm.shape[0] - 1); jj = np.clip(j + b, 0, wm.shape[1] - 1)
            m = max(m, float(np.max(top[ii, jj])))
    return m


# ------------------------------------------------------------------- crane
def plan_crane(wm, mask, ccfg, log):
    bb = wm.bbox(mask)
    lo, hi = bb
    W, L = hi[1] - lo[1], hi[0] - lo[0]
    xr, yr = ccfg["bridge_x_range"], ccfg["trolley_y_range"]
    clamp = lambda v, r: float(np.clip(v, r[0], r[1]))
    region_lo, region_hi = lo - 3.0, hi + 3.0
    top = obstacle_top(wm, mask, region_lo, region_hi)
    head = ccfg["hoisted_head"]
    margin = ccfg["keep_clear_margin_m"]
    head_half = 0.30                           # head body half-height (lidar at centre)
    zmax, zmin = head["z_max"], head["z_min"]

    moves = []
    cur = [ccfg["parked"]["bridge_x"], ccfg["parked"]["trolley_y"], zmax]

    def need_z(p0, p1):
        t = corridor_max(wm, top, p0, p1, head_half + margin)
        return t + margin + head_half

    def feasible_route(p0, p1, z_fixed=None):
        """Direct, L-shaped, or detour via a trolley limit; first one under z_max."""
        cands = [[p1], [[p0[0], p1[1]], p1], [[p1[0], p0[1]], p1]]
        for ys in (yr[0], yr[1]):
            cands.append([[p0[0], ys], [p1[0], ys], p1])
        for c in cands:
            pts = [p0] + c
            req = max(need_z(a, b) for a, b in zip(pts[:-1], pts[1:]))
            if req <= zmax + 1e-6 and (z_fixed is None or req <= z_fixed + 1e-6):
                return c, req
        return None, None

    def go(to_xy, z_scan=None, scan=True, label=""):
        nonlocal cur
        p0, p1 = list(cur[:2]), list(to_xy)
        if z_scan is not None:                 # a scan lane: straight line only
            req = need_z(p0, p1)
            if req > zmax + 1e-6:
                log(f"crane: {label} needs head z {req:.2f} > z_max {zmax}; lane skipped")
                return False
            z = float(np.clip(max(z_scan, req), zmin, zmax))
            route = [p1]
        else:
            route, req = feasible_route(p0, p1)
            if route is None:
                log(f"crane: no safe route to {np.round(p1, 1)} ({label}); skipped")
                return False
            z = float(np.clip(max(cur[2], req), zmin, zmax))
        if abs(z - cur[2]) > 1e-3:
            moves.append({"to": [cur[0], cur[1], z], "scan": True, "label": label + " hoist"})
            cur = [cur[0], cur[1], z]
        for q in route:
            moves.append({"to": [q[0], q[1], z], "scan": scan, "label": label})
            cur = [q[0], q[1], z]
        return True

    # (1) rigid-lidar lanes along x, head raised
    if W < 8.0:
        ys = [lo[1] + W / 2 - 6.0, lo[1] + W / 2 + 6.0]
    else:
        n_y = int(np.clip(np.ceil((W + 6.0) / 25.0) + 1, 2, 5))
        ys = list(np.linspace(lo[1] - 3.0, hi[1] + 3.0, n_y))
    xa, xb = clamp(lo[0] - 8.0, xr), clamp(hi[0] + 8.0, xr)
    fwd = abs(cur[0] - xa) <= abs(cur[0] - xb)
    for k, y in enumerate(ys):
        y = clamp(y, yr)
        s, e = (xa, xb) if fwd else (xb, xa)
        go([s, y], z_scan=zmax, label=f"rigid lane {k+1} approach")
        go([e, y], z_scan=zmax, label=f"rigid lane {k+1}")
        fwd = not fwd

    # (2) hoisted-head lanes along y, head as low as the sensed tops allow
    if L < 8.0:
        xs = [lo[0] + L / 2 - 5.0, lo[0] + L / 2 + 5.0]
    else:
        n_x = int(np.clip(np.ceil((L + 8.0) / 25.0) + 1, 2, 4))
        xs = list(np.linspace(lo[0] - 4.0, hi[0] + 4.0, n_x))
    ya, yb = clamp(lo[1] - 6.0, yr), clamp(hi[1] + 6.0, yr)
    fwd = abs(cur[1] - ya) <= abs(cur[1] - yb)
    # Rule (same for every object): a head lane is flown only if the head can
    # get at least `head_gain_m` closer to the sensed top than the rigid
    # trolley lidar. Otherwise it duplicates the rigid data at a worse pose
    # accuracy. Low objects get head lanes; a 17 m tail does not.
    z_rigid = ccfg["rigid_lidar"]["z"]
    gain = ccfg.get("head_gain_m", 5.0)
    n_head = 0
    for k, x in enumerate(xs):
        x = clamp(x, xr)
        s, e = (ya, yb) if fwd else (yb, ya)
        lane_req = float(np.clip(need_z([x, s], [x, e]), zmin, zmax))
        if lane_req > z_rigid - gain:
            log(f"crane: head lane {k+1} skipped (head z {lane_req:.1f} m is not {gain} m below the rigid lidar)")
            continue
        go([x, s], label=f"head lane {k+1} approach")
        go([x, e], z_scan=lane_req, label=f"head lane {k+1}")
        n_head += 1
        fwd = not fwd
    log(f"crane plan: {len(ys)} rigid lanes, {n_head} head lanes, {len(moves)} moves")
    return moves


# ------------------------------------------------------------------- ground
class Grid2D:
    def __init__(self, wm, blocked):
        self.wm = wm
        self.blocked = blocked

    def ij(self, p):
        return (int(np.floor((p[0] - self.wm.lo[0]) / self.wm.vox)),
                int(np.floor((p[1] - self.wm.lo[1]) / self.wm.vox)))

    def xy(self, ij):
        return (self.wm.lo[0] + (ij[0] + 0.5) * self.wm.vox, self.wm.lo[1] + (ij[1] + 0.5) * self.wm.vox)

    def free(self, p):
        i, j = self.ij(p)
        if not (0 <= i < self.blocked.shape[0] and 0 <= j < self.blocked.shape[1]):
            return False
        return not self.blocked[i, j]


def traversability(wm, mask, gcfg, region_lo, region_hi, floor_lo, floor_hi, static_obstacles=None):
    vox = wm.vox
    hmax = gcfg["overall_height_m"] + gcfg["clearance_margin_m"]
    kz = int(np.ceil(hmax / vox))
    occ_low = mask[:, :, :kz].any(axis=2)
    unk = wm.unknown(mask)[:, :, 1:kz].any(axis=2)
    nx, ny = wm.shape[:2]
    xc = wm.lo[0] + (np.arange(nx) + 0.5) * vox
    yc = wm.lo[1] + (np.arange(ny) + 0.5) * vox
    inr = ((xc[:, None] >= region_lo[0]) & (xc[:, None] <= region_hi[0]) &
           (yc[None, :] >= region_lo[1]) & (yc[None, :] <= region_hi[1]))
    blocked = occ_low | (unk & inr)
    if static_obstacles is not None:     # hangar structure from the map (e.g. the stair in the NE corner)
        blocked |= static_obstacles
    r = gcfg["footprint_m"]
    rad = 0.5 * np.hypot(r["length"], r["width"]) + gcfg["clearance_margin_m"]
    k = int(np.ceil(rad / vox))
    yy, xx = np.mgrid[-k:k + 1, -k:k + 1]
    disk = (xx ** 2 + yy ** 2) * vox * vox <= rad * rad
    blocked = ndimage.binary_dilation(blocked, structure=disk)
    wall = ((xc[:, None] < floor_lo[0]) | (xc[:, None] > floor_hi[0]) |
            (yc[None, :] < floor_lo[1]) | (yc[None, :] > floor_hi[1]))
    return Grid2D(wm, blocked | wall)


def astar(grid, start, goal, max_expand=400000):
    s, g = grid.ij(start), grid.ij(goal)
    B = grid.blocked
    if B[s] or B[g]:
        return None
    nbr = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
           (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)]
    h = lambda a: np.hypot(a[0] - g[0], a[1] - g[1])
    openq = [(h(s), 0.0, s)]
    came = {s: None}
    cost = {s: 0.0}
    n = 0
    while openq:
        _, c, u = heapq.heappop(openq)
        if u == g:
            break
        if c > cost.get(u, np.inf):
            continue
        n += 1
        if n > max_expand:
            return None
        for di, dj, w in nbr:
            v = (u[0] + di, u[1] + dj)
            if not (0 <= v[0] < B.shape[0] and 0 <= v[1] < B.shape[1]) or B[v]:
                continue
            nc = c + w
            if nc < cost.get(v, np.inf):
                cost[v] = nc; came[v] = u
                heapq.heappush(openq, (nc + h(v), nc, v))
    if g not in came:
        return None
    path = [g]
    while came[path[-1]] is not None:
        path.append(came[path[-1]])
    path = [grid.xy(c) for c in reversed(path)]
    return simplify(grid, path)


def line_free(grid, a, b):
    n = int(np.ceil(np.hypot(b[0] - a[0], b[1] - a[1]) / (grid.wm.vox * 0.5))) + 1
    for f in np.linspace(0, 1, n):
        if not grid.free((a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]))):
            return False
    return True


def simplify(grid, path):
    out = [path[0]]
    i = 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1 and not line_free(grid, path[i], path[j]):
            j -= 1
        out.append(path[j]); i = j
    return out


def free_runs(grid, a, b, min_len=2.0):
    """Split segment a-b into its traversable pieces."""
    L = np.hypot(b[0] - a[0], b[1] - a[1])
    n = max(2, int(L / (grid.wm.vox * 0.5)))
    fs = np.linspace(0, 1, n)
    ok = np.array([grid.free((a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]))) for f in fs])
    runs, s = [], None
    for k, v in enumerate(ok):
        if v and s is None:
            s = k
        if (not v or k == n - 1) and s is not None:
            e = k if v else k - 1
            if (fs[e] - fs[s]) * L >= min_len:
                runs.append(((a[0] + fs[s] * (b[0] - a[0]), a[1] + fs[s] * (b[1] - a[1])),
                             (a[0] + fs[e] * (b[0] - a[0]), a[1] + fs[e] * (b[1] - a[1]))))
            s = None
    return runs


def raw_lanes(lo, hi, gcfg):
    """Unclipped lane lines: standoff ring + under-object lanes along x and y."""
    st = gcfg.get("ring_standoff_m", 2.5)
    x0, y0, x1, y1 = lo[0] - st, lo[1] - st, hi[0] + st, hi[1] + st
    raw = [((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))]
    sy = gcfg.get("lane_spacing_y_m", 8.0)
    sx = gcfg.get("lane_spacing_x_m", 12.0)
    W, L = hi[1] - lo[1], hi[0] - lo[0]
    if W > 2 * st:
        for y in np.linspace(lo[1], hi[1], int(np.ceil(W / sy)) + 1)[1:-1]:
            raw.append(((x0, y), (x1, y)))
    if L > 2 * st:
        for x in np.linspace(lo[0], hi[0], int(np.ceil(L / sx)) + 1)[1:-1]:
            raw.append(((x, y0), (x, y1)))
    return raw


class _MaskedGrid(Grid2D):
    """A grid where already-scanned cells also count as unavailable for new segments."""
    def __init__(self, grid, done):
        super().__init__(grid.wm, grid.blocked | done)


def open_segments(grid, raw, done, min_len=2.0):
    g2 = _MaskedGrid(grid, done)
    segs = []
    for a, b in raw:
        segs += free_runs(g2, a, b, min_len)
    return segs


def ground_segments(grid, lo, hi, gcfg):
    """Candidate scan segments: standoff ring + under-object lanes along x and y."""
    st = gcfg.get("ring_standoff_m", 2.5)
    x0, y0, x1, y1 = lo[0] - st, lo[1] - st, hi[0] + st, hi[1] + st
    raw = [((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))]
    sy = gcfg.get("lane_spacing_y_m", 8.0)
    sx = gcfg.get("lane_spacing_x_m", 12.0)
    W, L = hi[1] - lo[1], hi[0] - lo[0]
    if W > 2 * st:
        for y in np.linspace(lo[1], hi[1], int(np.ceil(W / sy)) + 1)[1:-1]:
            raw.append(((x0, y), (x1, y)))
    if L > 2 * st:
        for x in np.linspace(lo[0], hi[0], int(np.ceil(L / sx)) + 1)[1:-1]:
            raw.append(((x, y0), (x, y1)))
    segs = []
    for a, b in raw:
        segs += free_runs(grid, a, b)
    return segs


def assign_and_route(grid, segs, robots, cx, log):
    """West/east split at the object's centre x, then greedy nearest-segment
    ordering per robot, with A* transits between segments."""
    halves = {0: [], 1: []}
    for a, b in segs:
        if (a[0] - cx) * (b[0] - cx) < 0 and abs(a[1] - b[1]) < 1e-6:   # x-lane crossing the split
            m = (cx, a[1])
            halves[0].append((a, m) if a[0] < cx else (m, b))
            halves[1].append((m, b) if a[0] < cx else (a, m))
        else:
            mid = 0.5 * (a[0] + b[0])
            halves[0 if mid < cx else 1].append((a, b))
    west = 0 if robots[0]["dock"][0] <= robots[1]["dock"][0] else 1
    plans = []
    for r_i, rb in enumerate(robots):
        mine = list(halves[0] if r_i == west else halves[1])
        pos = tuple(rb["dock"])
        legs = []
        while mine:
            best, bd, flip = None, np.inf, False
            for k, (a, b) in enumerate(mine):
                for f, p in ((False, a), (True, b)):
                    d = np.hypot(p[0] - pos[0], p[1] - pos[1])
                    if d < bd:
                        best, bd, flip = k, d, f
            a, b = mine.pop(best)
            if flip:
                a, b = b, a
            path = astar(grid, pos, a)
            if path is None:
                log(f"{rb['id']}: no path to segment start {np.round(a, 1)}; skipped")
                continue
            legs.append({"path": path[1:], "scan": False})
            legs.append({"path": [b], "scan": True})
            pos = b
        home = astar(grid, pos, tuple(rb["dock"]))
        plans.append({"legs": legs, "home": home})
        log(f"{rb['id']}: {sum(1 for l in legs if l['scan'])} scan segments")
    return plans
