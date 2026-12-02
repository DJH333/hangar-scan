#!/bin/bash
# Run the pipeline on every test object and score it. Usage: tests/run_suite.sh [names...]
cd "$(dirname "$0")/.."
Q=""; if [ "$1" == "--quick" ]; then shift; fi; if [ "$1" == "--fine" ]; then Q="--fine"; shift; fi
NAMES=${@:-"small_part car small_jet tank_near_wall pipe_spool_tilted b787_10"}
mkdir -p out/suite
for n in $NAMES; do
  # skip objects already scored (so a restarted suite picks up where it stopped);
  # an interrupted object resumes from its own checkpoint
  if grep -qs coverage_100mm_pct out/suite/${n}_score.json; then echo "$n already scored, skipping"; continue; fi
  python3 -m hangarscan.run --object tests/objects/$n.stl --out out/suite/$n.ply $Q >> out/suite/$n.log 2>&1
  python3 -m hangarscan.eval.score --object tests/objects/$n.stl --cloud out/suite/$n.ply > out/suite/${n}_score.json 2>&1
  echo "$n done"
done
