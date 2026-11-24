#!/usr/bin/env bash
# Frozen Phase 4 held-out evaluation. See docs/phase4_protocol.md.
set -euo pipefail
cd "$(dirname "$0")/.."
unset VIRTUAL_ENV
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONPATH="$PWD/src"
PYTHON="${PYTHON:-.venv/bin/python}"

WORKERS="${WORKERS:-5}"
SEED_START="${SEED_START:-400}"
OUT="${OUT:-results/phase4}"
mkdir -p "$OUT"

{
  echo "commit: $(git rev-parse HEAD)"
  echo "dirty: $(git status --porcelain -- src scripts pyproject.toml uv.lock | wc -l)"
  echo "started: $(date -u +%Y-%m-%dT%H:%M:%SZ)"
  echo "seeds: $SEED_START-$((SEED_START + 4))"
} > "$OUT/MANIFEST.txt"

COMMON=(--teams 12 30 --profiles constrained contested --seeds 5 --seed-start "$SEED_START" --workers "$WORKERS")

"$PYTHON" -m orbis_dca.cli compare "${COMMON[@]}" --noise none \
  --policies dca event_gossip_1s auction --out "$OUT/noise_free.json"

"$PYTHON" -m orbis_dca.cli compare "${COMMON[@]}" --noise low medium high \
  --policies dca dca_robust event_gossip_1s event_gossip_1s_robust auction auction_robust \
  --out "$OUT/noisy.json"

echo "finished: $(date -u +%Y-%m-%dT%H:%M:%SZ)" >> "$OUT/MANIFEST.txt"
