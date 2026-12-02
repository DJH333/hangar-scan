"""Build the write-up's results tables from actual run outputs (no hand-typed numbers).

Usage: python tools/results_table.py --seeds out/seeds2 --suite out/suite_final2 > bom/results_table.md
Reads <name>_score.json (the project's scorer) and <name>_runlog.json (the pipeline's run log).
"""
import argparse, glob, json, os, statistics as st

NAMES = {"small_part": "Small part (0.7 m)", "car": "Car", "small_jet": "Small jet (rotated 41°)",
         "tank_near_wall": "Tank next to a wall", "pipe_spool_tilted": "Pipe spool (tilted 8°)"}


def load(base):
    s = json.load(open(base + "_score.json"))
    r = json.load(open(base + "_runlog.json"))["summary"]
    return s, r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", default="out/seeds2")
    ap.add_argument("--suite", default="out/suite_final2")
    ap.add_argument("--official-seed", type=int, default=7)
    a = ap.parse_args()
    out = []
    rows = []
    for f in sorted(glob.glob(os.path.join(a.seeds, "s*_score.json"))):
        base = f[:-len("_score.json")]
        if not os.path.exists(base + "_runlog.json"):
            continue
        s, r = load(base)
        rows.append((int(os.path.basename(base)[1:]), s, r))
    rows.sort(key=lambda x: (x[0] != a.official_seed, x[0]))
    out.append("**Boeing 787-10 (GMR's reference object), five random draws of sensor noise and pose error.** "
               f"Seed {a.official_seed} is the configured seed every judged run uses; the others show the spread.\n")
    out.append("| Noise draw (seed) | Coverage @100 mm | Coverage @3 mm | RMS error | Time to full scan | Collisions | Points |")
    out.append("|---|---|---|---|---|---|---|")
    for sd, s, r in rows:
        tag = f"**{sd} (configured)**" if sd == a.official_seed else str(sd)
        out.append(f"| {tag} | {s['coverage_100mm_pct']:.2f}% | {s['coverage_3mm_pct']:.2f}% | {s['rms_mm']:.1f} mm | "
                   f"{r['time_to_full_scan_min']:.1f} min | {len(r['collisions'])} | {r['points_output']/1e6:.1f} M |")
    if len(rows) > 1:
        cov = [s["coverage_100mm_pct"] for _, s, _ in rows]
        rms = [s["rms_mm"] for _, s, _ in rows]
        tt = [r["time_to_full_scan_min"] for _, _, r in rows]
        out.append(f"| **Range over {len(rows)} draws** | {min(cov):.2f}–{max(cov):.2f}% | | "
                   f"{min(rms):.1f}–{max(rms):.1f} mm (mean {st.mean(rms):.1f}) | {min(tt):.1f}–{max(tt):.1f} min | "
                   f"{sum(len(r['collisions']) for _, _, r in rows)} | |")
    out.append("")
    out.append("**My own test objects (configured seed), placed off-centre, rotated, tilted or next to a wall:**\n")
    out.append("| Object | Coverage @100 mm | RMS error | Time to full scan | Collisions | Points |")
    out.append("|---|---|---|---|---|---|")
    for n, label in NAMES.items():
        base = os.path.join(a.suite, n)
        if not os.path.exists(base + "_score.json"):
            continue
        s, r = load(base)
        out.append(f"| {label} | {s['coverage_100mm_pct']:.2f}% | {s['rms_mm']:.1f} mm | {r['time_to_full_scan_min']:.1f} min | "
                   f"{len(r['collisions'])} | {r['points_output']:,} |")
    print("\n".join(out))


if __name__ == "__main__":
    main()
