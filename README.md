# hangar-scan — GMR Hangar Scan Challenge

An autonomous system that finds an unknown object in the GMR challenge hangar,
scans it and writes **one stitched point cloud (.ply) in the world frame**.

System design: Dylan Henry. Code written with AI assistance (Claude), directed and reviewed by Dylan.

## Hardware (simulated with real product specs; see `config/sensors.yaml`)

| Subsystem | Product | Qty | Role |
|---|---|---|---|
| Fixed scanners | Leica BLK360 G2 | 10 | Catwalk brackets at 6 m / 12 m. Full-dome search plus precise side views |
| Crane, rigid | Hesai XT32-series lidar | 1 | Bolted under the trolley, spin axis along x: push-broom over the top |
| Crane, hoisted head | Hesai XT32-series lidar | 1 | Lowered toward low objects, spin axis along y |
| Ground | Clearpath Husky A300 + Hesai XT32-series lidar | 2 | Explore and scan undersides, gear, wheel wells, inlets |

## Run locally

Requirements: Python 3.10+.

```bash
pip install -r requirements.txt
python -m hangarscan.run --object path/to/object.stl --out out/scan.ply
# optional: score against the ground truth (uses the object STL for scoring only)
python -m hangarscan.eval.score --object path/to/object.stl --cloud out/scan.ply
```

`--quick` runs a coarser simulation for development. Submitted results use the default (full) settings.

Outputs:
- `out/scan.ply`: binary PLY with `x y z` (float) and `sensor` (uchar: 1 BLK360, 2 crane rigid, 3 crane head, 4 Husky)
- `out/scan_runlog.json`: timeline, time to full scan, localization statistics, collisions, minimum clearances, battery use

## Rule compliance, in one place

- **Object STL (Rule 07):** read only by `hangarscan/sim/truth.py` (ray casting and the collision audit) and `hangarscan/eval/score.py` (scoring). `tests/test_isolation.py` checks that nothing in `hangarscan/autonomy/` can reach it.
- **Poses (Rule 08):** the pipeline stitches with estimated poses only. Fixed scanners use surveyed poses with a modelled calibration error (`hangarscan/calibration.py`). Mobile sensors use odometry with drift, corrected by map-based localization against the hangar STL (`hangarscan/autonomy/localization.py`).
- **Autonomy (Rule 10):** one fixed config and one fixed seed for every object. No per-object settings.
- **Collisions (Rule 17):** every trajectory is audited against the true object and hangar, and the robots against each other. Results are in the run log.

## Repository map

```
config/sensors.yaml        sensor specs (datasheet vs simulated, with links)
config/system.yaml         layout, kinematics, pose-error models, pipeline parameters
hangarscan/run.py          mission orchestration (timeline, phases, logging)
hangarscan/calibration.py  fixed-scanner calibration: method, error budget, sampling
hangarscan/sim/            TRUTH SIDE: ray caster, sensor noise models, true motion
hangarscan/autonomy/       PIPELINE: hangar map, world model, planning, localization, ICP, merging
hangarscan/eval/score.py   our scorer (coverage @100 mm and @3 mm, RMS)
tests/                     isolation test, unseen test objects
```

## Rule-compliance self-check (run before submitting)

From the repo folder:

```bash
python tests/test_isolation.py                     # must print: isolation tests passed
grep -n -E "T_true|\bTt\b" hangarscan/run.py       # every use of a TRUE pose
grep -rn "object_stl" hangarscan/                  # every use of the object STL path
```

What a pass looks like:
1. The test passes. It fails if anything in `hangarscan/autonomy/` imports the simulator or scorer, or if a file other than `sim/truth.py`, `eval/score.py` (object) or `autonomy/hangar_map.py` (hangar) loads a mesh.
2. True poses appear only where the simulator ray-casts from the real sensor position, where estimates are made as "true pose + modelled error" (how a simulated survey or odometry sensor reports), in logged diagnostics (error statistics), or where the truth itself is created. Points are only ever placed with `T_est` / `Te`, never with `T_true` / `Tt`.
3. The object STL path reaches only `TruthScene(...)` (simulated sensing + collision audit) and `eval/score.py` (scoring).

## Viewing a run (playback viewer)

Every run also writes `<out>_replay.json` and `<out>_replay_points.bin`. To watch one:

```bash
python -m http.server 8000          # from the repo folder
# then open, e.g.:
# http://localhost:8000/viewer/index.html?run=../out/scan&obj=../path/to/object.stl
```

The viewer shows the hangar (cutaway), robots and sensors (Clearpath Husky A300 meshes from Clearpath's BSD-licensed repo; Hesai XT32M2X and Leica BLK360 G2 built to datasheet dimensions), wheel and crane motion, sensor fields of view, paths, survey targets (fiducials), collisions, and the point cloud growing over time. To score a run for the viewer's KPI panel, save the scorer output as `<out>_score.json`.
