#!/bin/bash
# 787 variance study: one seed per call; resumes from checkpoint if interrupted; skips if scored
cd /home/claude/hangar-scan; mkdir -p out/seeds
for s in "$@"; do
  f=out/seeds/s$s
  grep -qs coverage_100mm_pct ${f}_score.json && continue
  python3 -m hangarscan.run --object tests/objects/b787_10.stl --out $f.ply --seed $s >> $f.log 2>&1 && \
  python3 -m hangarscan.eval.score --object tests/objects/b787_10.stl --cloud $f.ply > ${f}_score.json 2>>$f.log
done
