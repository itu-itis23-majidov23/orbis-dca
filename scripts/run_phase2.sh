#!/usr/bin/env bash
# Runs the frozen Phase 2 comparison on held-out seeds, which were not used in development.
# Development used seeds 0-3. Evaluation uses seeds 100 and up.
set -euo pipefail
cd "$(dirname "$0")/.."
unset PYTHONPATH VIRTUAL_ENV
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1

WORKERS="${WORKERS:-14}"
PROFILES=(nominal constrained contested sparse)
OUT=results/phase2
mkdir -p "$OUT"

{
  echo "commit: $(git rev-parse HEAD)"
  echo "dirty: $(git status --porcelain -- src scripts pyproject.toml uv.lock | wc -l)"
  echo "started: $(date -u +%Y-%m-%dT%H:%M:%SZ)"
  echo "teams 12 30 51: seeds 100-109"
  echo "team 99: seeds 100-104"
} > "$OUT/MANIFEST.txt"

.venv/bin/orbis-dca compare --teams 12 30 51 --profiles "${PROFILES[@]}" \
  --seeds 10 --seed-start 100 --workers "$WORKERS" --out "$OUT/heldout_small.json"

.venv/bin/orbis-dca compare --teams 99 --profiles "${PROFILES[@]}" \
  --seeds 5 --seed-start 100 --workers "$WORKERS" --out "$OUT/heldout_large.json"

echo "finished: $(date -u +%Y-%m-%dT%H:%M:%SZ)" >> "$OUT/MANIFEST.txt"
