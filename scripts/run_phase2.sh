#!/usr/bin/env bash
# Runs the frozen Phase 2 comparison on held-out seeds, which were not used in development.
# Development used seeds 0-3. Seeds 100-109 evaluated commit 900a349 and are no longer unseen.
# The collision-fix evaluation uses seeds 200 and up.
set -euo pipefail
cd "$(dirname "$0")/.."
unset PYTHONPATH VIRTUAL_ENV
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1

WORKERS="${WORKERS:-14}"
SEED_START="${SEED_START:-200}"
PROFILES=(nominal constrained contested sparse)
OUT="${OUT:-results/phase2_safety}"
mkdir -p "$OUT"

{
  echo "commit: $(git rev-parse HEAD)"
  echo "dirty: $(git status --porcelain -- src scripts pyproject.toml uv.lock | wc -l)"
  echo "started: $(date -u +%Y-%m-%dT%H:%M:%SZ)"
  echo "teams 12 30 51: seeds $SEED_START-$((SEED_START + 9))"
  echo "team 99: seeds $SEED_START-$((SEED_START + 4))"
} > "$OUT/MANIFEST.txt"

.venv/bin/orbis-dca compare --teams 12 30 51 --profiles "${PROFILES[@]}" \
  --seeds 10 --seed-start "$SEED_START" --workers "$WORKERS" --out "$OUT/heldout_small.json"

.venv/bin/orbis-dca compare --teams 99 --profiles "${PROFILES[@]}" \
  --seeds 5 --seed-start "$SEED_START" --workers "$WORKERS" --out "$OUT/heldout_large.json"

echo "finished: $(date -u +%Y-%m-%dT%H:%M:%SZ)" >> "$OUT/MANIFEST.txt"
