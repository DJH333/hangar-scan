#!/bin/bash
# 787 variance study: same world, different random noise draws (not tuning).
# Usage: tests/run_seeds_787.sh 7 0 1 2 3   (SEEDS_OUT=out/seeds by default)
# Resumes interrupted runs from their checkpoints and skips seeds already scored.
cd "$(dirname "$0")/.."
OUT=${SEEDS_OUT:-out/seeds}; mkdir -p $OUT
for s in "$@"; do
  f=$OUT/s$s
  grep -qs coverage_100mm_pct ${f}_score.json && continue
  python3 -m hangarscan.run --object tests/objects/b787_10.stl --out $f.ply --seed $s >> $f.log 2>&1 && \
  python3 -m hangarscan.eval.score --object tests/objects/b787_10.stl --cloud $f.ply > ${f}_score.json 2>>$f.log
done
