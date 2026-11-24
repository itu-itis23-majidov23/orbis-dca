#!/usr/bin/env bash
# Frozen Phase 6 held-out evaluation. See docs/phase6_protocol.md.
set -euo pipefail
cd "$(dirname "$0")/.."
unset VIRTUAL_ENV
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONPATH="$PWD/src"
PYTHON="${PYTHON:-.venv/bin/python}"

WORKERS="${WORKERS:-8}"
SEED_START="${SEED_START:-600}"
SEEDS="${SEEDS:-10}"
OUT="${OUT:-results/phase6}"
mkdir -p "$OUT"

{
  echo "commit: $(git rev-parse HEAD)"
  echo "dirty: $(git status --porcelain -- src scripts pyproject.toml uv.lock | wc -l)"
  echo "started: $(date -u +%Y-%m-%dT%H:%M:%SZ)"
  echo "seeds: $SEED_START-$((SEED_START + SEEDS - 1))"
} > "$OUT/MANIFEST.txt"

"$PYTHON" -m orbis_dca.cli station --teams 4 8 --profiles nominal constrained contested \
  --policies orbis orbis_relay gossip_1s gossip_3s central \
  --seeds "$SEEDS" --seed-start "$SEED_START" --workers "$WORKERS" --out "$OUT/heldout.json"

echo "finished: $(date -u +%Y-%m-%dT%H:%M:%SZ)" >> "$OUT/MANIFEST.txt"
"$PYTHON" scripts/analyze_phase6.py "$OUT/heldout.json" --out "$OUT/comparison.md"
