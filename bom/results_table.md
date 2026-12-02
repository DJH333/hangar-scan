**Boeing 787-10 (GMR's reference object), five random draws of sensor noise and pose error.** Seed 7 is the configured seed every judged run uses; the others show the spread.

| Noise draw (seed) | Coverage @100 mm | Coverage @3 mm | RMS error | Time to full scan | Collisions | Points |
|---|---|---|---|---|---|---|
| **7 (configured)** | 99.63% | 0.60% | 18.4 mm | 18.8 min | 0 | 4.0 M |
| 0 | 99.63% | 0.59% | 17.3 mm | 17.8 min | 0 | 4.0 M |
| 1 | 99.61% | 0.60% | 17.6 mm | 17.0 min | 0 | 4.0 M |
| 2 | 99.63% | 0.61% | 17.3 mm | 17.8 min | 0 | 4.0 M |
| 3 | 99.63% | 0.63% | 16.1 mm | 17.8 min | 0 | 4.0 M |
| **Range over 5 draws** | 99.61–99.63% | | 16.1–18.4 mm (mean 17.3) | 17.0–18.8 min | 0 | |

**Our own test objects (configured seed), placed off-centre, rotated, tilted or next to a wall:**

| Object | Coverage @100 mm | RMS error | Time to full scan | Collisions | Points |
|---|---|---|---|---|---|
| Small part (0.7 m) | 82.11% | 20.7 mm | 8.0 min | 0 | 1,820 |
| Car | 79.12% | 14.5 mm | 8.2 min | 0 | 96,360 |
| Small jet (rotated 41°) | 99.93% | 18.2 mm | 10.4 min | 0 | 1,078,265 |
| Tank next to a wall | 93.41% | 14.8 mm | 7.1 min | 0 | 585,578 |
| Pipe spool (tilted 8°) | 99.52% | 15.7 mm | 9.8 min | 0 | 110,706 |
