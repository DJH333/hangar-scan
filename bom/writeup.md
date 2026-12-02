# System write-up

## 1. Architecture

The system uses what the hangar already has, the catwalks and the overhead crane, and adds three kinds of sensing:

- **Fixed scanners: 10 × Leica BLK360 G2** on brackets at the catwalks. Six stand upright on the 12 m deck; four hang inverted below the 6 m deck, which lets them see straight down and under low objects. Each takes one full-dome scan (30 s mode). Together they search the whole floor at once, give precise side views and form the reference frame for stitching.
- **Crane: 2 × Hesai XT32M2X.** One is bolted rigidly under the trolley (~19.6 m), with no sway and the simplest pose chain. The other rides a hoisted sensor head on four-fall anti-sway reeving, so it can be lowered toward low objects.
- **Ground: 2 × Clearpath Husky A300**, each with a side-mounted XT32M2X on a 0.8 m mast, for the undersides: belly, wing lowers, landing gear, wheel wells and engine inlets.

The key idea is the **side-mounted spinning lidar used as a push-broom**. The XT32M2X's spin axis is aligned with the direction of travel. Each revolution then measures one full 360° cross-section of the hangar, and the 32 channels (−20.8° to +19.5°) fan out along the travel direction. One crane pass along the hangar therefore sweeps the whole top and both upper sides of the object. On a Husky, the same sweep covers everything above and beside the robot.

Perception sensors: 10 + 4 = 14. With the crane's pose sensors (2 laser distance sensors, 1 hoist encoder, 1 head IMU) the total is 18 ≤ 20.

## 2. Scan strategy (fully autonomous, one configuration for every object)

1. **t = 0–30 s, search.** All ten BLK360s scan. Each return is compared with the hangar STL (the only geometry the system may read). A point farther from every hangar surface than the sensor noise allows counts as an object return. Returns are grouped in 25 cm voxels into connected clusters, and noise is rejected. A large cluster is accepted as it is; a small one only if at least two different scanners saw it, because spurious returns come from one scanner at a time. This is what lets a 0.7 m part be found anywhere on the 80 × 72 m floor.
2. **t ≈ 35 s, planning from a sensed world model.** The model is a voxel grid with unknown, free and occupied cells, built only from measurements: rays carve free space, object returns mark cells occupied. Unknown space counts as blocked wherever it matters for safety.
3. **Crane.** The trolley lidar flies 2–5 lanes along the length of the hangar over the detected footprint. The hoisted head flies lanes across the hangar at the lowest height that keeps 1.0 m clear of everything sensed or unknown, but only where it can get at least 5 m closer than the trolley lidar. Low objects get these close passes; a 17 m tail does not, because there they would only duplicate the trolley lidar's data. Moves that would cross the object are routed around it.
4. **Huskies explore.** At the start, the space under a large object is unknown, since the fixed scanners can't see under a fuselage. Each Husky repeatedly takes the nearest open scan segment it can reach: a ring around the object at 2.5 m standoff, plus lanes under it 8 m and 12 m apart. It drives the segment, then adds its own lidar data to the shared map, which opens up the space it has now seen, and replans with A*. Each robot keeps clear of the other robot's next 90 s of committed path. A robot stops when no reachable open segment is left. The hangar's own structure is read from the STL and avoided; this caught a stair in the north-east corner that the environment description doesn't mention.

## 3. Pose estimation (no ground-truth poses are used)

**Fixed scanners: surveyed poses with a modelled calibration error** (as confirmed with GMR, 1 Dec 2026). Each scanner has three poses. The design pose is the drawing. The true pose (simulator only) is the design pose plus a 10 mm / 0.3° installation error. The estimated pose is what a commissioning survey reports. I assume a total station and at least 4 permanent survey targets on the walls (shown in the viewer as fiducials); each BLK360 resects its pose from the targets and measures its own tilt. The survey error (1σ) is 2 mm in position, 0.005° in roll and pitch and 0.010° in heading. Heading is the weakest axis, since about 3 mm of target error over a ~20 m baseline is roughly 0.01°. The error is sampled once per run, because a calibration is a constant offset, not per-point noise. At 35 m it moves a scan by about 2 mm + 3–6 mm. The scanners are not re-registered to each other on the object, so an unknown shape can't drag the reference frame. The method, the sigmas and their justification are documented in `hangarscan/calibration.py`.

**Mobile sensors: odometry, corrected by map-based localization.** Each platform reports a pose estimate: crane laser distance sensors and encoders, head IMU, Husky wheel odometry and IMU. It is modelled as the true pose plus a per-segment bias, a random-walk drift and jitter. Every 6 s of lidar data forms a block. The block's returns from the floor, walls, catwalks and roof are matched to the hangar STL with point-to-plane ICP, weighted by the odometry uncertainty so that directions the hangar can't constrain stay at the odometry value. The correction is applied to the whole block. To keep this honest, the simulator's true hangar is the STL bent by a smooth ~1 cm random field (as-built deviation), so the map the robots match against is realistically imperfect. Measured at the object, map matching cuts the Husky pose error from ~109 mm to ~30 mm and the hoisted head's from ~58 mm to ~27 mm. It is neutral for the rigid trolley lidar, whose encoder pose is already good.

## 4. Registration and merging

- **Hangar removal:** a return is removed if it lies closer to the hangar map than three times its noise plus a 35 mm as-built allowance. Thin parts such as guardrails get an exact closest-point check against the mesh.
- **Fusion:** a 2.5 cm voxel grid, keyed also by the dominant viewing direction, so the two sides of a thin part (a trailing edge, a stabiliser) are never averaged into the middle. Each voxel keeps an inverse-variance weighted mean of every measurement that falls in it. Averaging many independent hits is the main lever on RMS.
- **Cleaning:** weakly supported isolated voxels, points far from their local best-fit plane, and clusters of fewer than 200 points are removed. The output is one binary PLY in the hangar frame (x, y, z + sensor tag, the same layout as GMR's sample).

## 5. Realism, safety and collisions

- **Sensor noise is derated from the datasheets.** XT32M2X: 10 mm range noise (the manual's "standard" figure, not the 5 mm "typical"), a 5 mm per-channel bias for its ±1 cm accuracy, 0.03° angular noise and an 80 m range (its 10%-reflectivity figure). BLK360 G2: a 40 m range (the 45 m datasheet figure is at 78% albedo) and ~1.4× the datasheet 3D error. Both have grazing-angle dropout and spurious returns.
- **Batteries:** Husky Standard 40 Ah pack (4 h runtime, 3–4 h charge): a 787 run uses ~9%. BLK360 G2s run on their own GEB825 batteries (they can't run on external power alone), with one scan per run.
- **Motion:** crane speeds are assumed (GMR doesn't specify the crane) and set below Demag ZKKE catalogue maxima: bridge 0.5 m/s, trolley 0.33 m/s, hoist 0.10 m/s.
- **Collisions:** every trajectory is audited against the true object and hangar, and the two Huskies against each other. Collisions are logged in the run log and shown in the viewer. The result for every test run so far is 0.

## 6. Results (simulated, my scorer)

My scorer follows GMR's stated metric: coverage is the share of the surface with a point within 100 mm, and RMS is taken over points within 100 mm. On GMR's sample cloud it reproduces their numbers (10.86% vs 10.9% coverage @100 mm; 0.136% vs 0.13% @3 mm).

RESULTS_TABLE

The five noise draws use the same world and the same configuration, with different random sensor noise, calibration and odometry errors. They show how much of the result is luck: coverage is essentially fixed, and RMS moves by about 1–2 mm.

Nearly all of the coverage the system misses is surface that faces down or rests on the floor (a car's floor pan, a tank's base, the underside of a part). No floor or overhead sensor can reach it.

**How it was tested.** Every result above comes from an actual run, scored by my scorer; the scores and run logs are in the repository's `results/` folder, and the tables are generated from those files. Besides the 787, the system was tested on five objects of my own, placed off-centre, rotated, tilted or next to a wall, with no settings changed between objects. Running the 787 on five noise draws exposed one real failure: on one draw a Husky was boxed in by phantom low obstacles (its own floor returns, lifted by a small pose tilt) and stopped early, so the scan took 25.6 min. The cause was traced from the run's saved state and fixed (Limitations, third point); that draw now takes 17.8 min, and the configured result did not change. The live link was tested end to end on its hosted hardware: the 787 runs in about 14 min of compute and gives the same result as a local run. I also cloned the repository onto my own Windows PC (Python 3.12) and followed the README exactly. That test found one real bug (the output folder wasn't created on a fresh clone), which was fixed; after the fix, the small part ran in 110 s and scored exactly as on the live link (82.11%, 20.72 mm), and the rule-isolation test passed.

**Against the benchmark.** The only judged submission so far (S-01) reported 91.7% coverage at 27.9 mm RMS in 55.3 min, for $697,252.

| | S-01 | This system (configured run) |
|---|---|---|
| Coverage @100 mm (787-10) | 91.7% | 99.63% (99.61–99.63% over 5 draws) |
| RMS error | 27.9 mm | 18.4 mm (16.1–18.4 mm) |
| Coverage-to-RMS ratio | 3.29 %/mm | 5.41 %/mm |
| Time to full scan | 55.3 min | 18.8 min (17.0–18.8 min) |
| Hardware cost (point estimate) | $697,252 | $425,892 (39% lower) |

Most of the saving comes from reusing what the hangar already has: the overhead crane carries two lidars, and the catwalks carry the fixed scanners. Most of the speed comes from running everything in parallel: the fixed scanners search the whole floor in one 30 s scan, then the crane and both Huskies work at the same time. My numbers come from my own simulator and scorer, not GMR's judging runs; the scorer reproduces GMR's numbers on their sample cloud.

## 7. Limitations

- The crane bridge is part of the static hangar STL, so the ray caster doesn't move its girders with the system's crane.
- The system's own robots are not in the ray-cast scene, so they don't occlude each other's scans. A real system masks them using their own localization.
- Points from mobile lidars that land in the lowest 25 cm of the planning map are not used for path planning: a small pose tilt lifts distant floor returns by more than 10 cm, and these phantom obstacles once boxed a Husky in. Real low objects are mapped by the fixed scanners.
- XT32M2X revolutions are simulated at every 4th revolution, and the BLK360 scans only toward the detected object. Both are compute shortcuts that give fewer points than real hardware would (conservative).

## 8. How it was built

**Who did what.** I designed the system and made the hardware decisions: fixed scanners on the catwalks (10 rather than 6 or none), Clearpath Husky A300s rather than Spot, both a rigid and a hoisted lidar on the crane, and the Hesai XT32M2X for its 40° vertical field of view. I researched and checked product specifications, prices, battery life and charge times (finding, for example, that the BLK360 G2 cannot run on external power alone, and that Clearpath's product page misstates the Husky's runtimes), set up the hosting, and tested the live link myself.

The code was written by an AI assistant (Anthropic's Claude) under my direction, as Rule 14 permits. The write-up and this BOM were drafted with the same assistant from my design decisions and research; I reviewed them, verified the prices and specifications against their sources, and revised them. Every design decision, the reasons for it, the problems found in testing and how they were fixed are recorded in a decisions log kept throughout.

**Links.** Live link (upload an STL, download the stitched .ply): https://djh333-hangar-scan.hf.space/ · Code, sensor configuration and local-run instructions: https://github.com/DJH333/hangar-scan
