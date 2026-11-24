#!/usr/bin/env bash
# Frozen Phase 3 held-out evaluation. See docs/phase3_protocol.md.
# Development used seeds 0-3. Held-out seeds start at 300.
set -euo pipefail
cd "$(dirname "$0")/.."
unset VIRTUAL_ENV
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
# Always run this checkout's code, even from a separate worktree that shares a venv.
export PYTHONPATH="$PWD/src"
PYTHON="${PYTHON:-.venv/bin/python}"

# This machine throttles under load; 4-5 workers gave the best throughput.
WORKERS="${WORKERS:-5}"
SEED_START="${SEED_START:-300}"
OUT="${OUT:-results/phase3}"
PROFILES=(clear dead_zone multi_zone harsh)
mkdir -p "$OUT"

{
  echo "commit: $(git rev-parse HEAD)"
  echo "dirty: $(git status --porcelain -- src scripts pyproject.toml uv.lock | wc -l)"
  echo "started: $(date -u +%Y-%m-%dT%H:%M:%SZ)"
  echo "teams 10 20: seeds $SEED_START-$((SEED_START + 9))"
  echo "team 50: seeds $SEED_START-$((SEED_START + 4))"
} > "$OUT/MANIFEST.txt"

"$PYTHON" -m orbis_dca.cli search --teams 10 20 --profiles "${PROFILES[@]}" \
  --seeds 10 --seed-start "$SEED_START" --workers "$WORKERS" --out "$OUT/heldout_small.json"

"$PYTHON" -m orbis_dca.cli search --teams 50 --profiles "${PROFILES[@]}" \
  --seeds 5 --seed-start "$SEED_START" --workers "$WORKERS" --out "$OUT/heldout_large.json"

echo "finished: $(date -u +%Y-%m-%dT%H:%M:%SZ)" >> "$OUT/MANIFEST.txt"
