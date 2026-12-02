#!/bin/bash
# Run the pipeline on every test object and score it. Usage: tests/run_suite.sh [names...]
cd "$(dirname "$0")/.."
Q=""; if [ "$1" == "--quick" ]; then shift; fi; if [ "$1" == "--fine" ]; then Q="--fine"; shift; fi
NAMES=${@:-"small_part car small_jet tank_near_wall pipe_spool_tilted b787_10"}
OUT=${SUITE_OUT:-out/suite}
mkdir -p $OUT
for n in $NAMES; do
  # skip objects already scored (so a restarted suite picks up where it stopped);
  # an interrupted object resumes from its own checkpoint
  if grep -qs coverage_100mm_pct $OUT/${n}_score.json; then echo "$n already scored, skipping"; continue; fi
  python3 -m hangarscan.run --object tests/objects/$n.stl --out $OUT/$n.ply $Q >> $OUT/$n.log 2>&1
  python3 -m hangarscan.eval.score --object tests/objects/$n.stl --cloud $OUT/$n.ply > $OUT/${n}_score.json 2>&1
  echo "$n done"
done
