#!/usr/bin/env bash
# ElC-OIS headless demo: fetch SemanticKITTI seq-08 scans, build the oracle close-set input,
# run ois_framework.py (ellipsoidal clustering + diffuse-search refinement), evaluate.
set -euo pipefail

ROOT=${ELC_ROOT:-/opt/elc-ois}
DATA_DIR=${DATA_DIR:-/data}
SEQ=08
FRAMES=${FRAMES:-0,400,800,1200,1600,2000,2400,2800,3200,3600}
OUT_DIR=${OUT_DIR:-$(mktemp -d)}
export PYTHONPATH="$ROOT${PYTHONPATH:+:$PYTHONPATH}"

echo "[demo] fetching SemanticKITTI seq $SEQ frames $FRAMES into $DATA_DIR"
python3 "$ROOT/docker/demo/fetch_semantickitti.py" "$DATA_DIR" --seq "$SEQ" --frames "$FRAMES"

STEMS=()
IFS=',' read -ra FR <<< "$FRAMES"
for f in "${FR[@]}"; do STEMS+=("$(printf '%06d' "$((10#$f))")"); done

# Per-run dataset with only the selected scans (ois_framework.py processes every file in velodyne/).
RUN_SEQ="$OUT_DIR/kitti/sequences/$SEQ"
mkdir -p "$RUN_SEQ/velodyne" "$RUN_SEQ/labels"
for s in "${STEMS[@]}"; do
  ln -sf "$DATA_DIR/sequences/$SEQ/velodyne/$s.bin" "$RUN_SEQ/velodyne/$s.bin"
  ln -sf "$DATA_DIR/sequences/$SEQ/labels/$s.label" "$RUN_SEQ/labels/$s.label"
done

CLOSESET="$OUT_DIR/closeset_PS_labels/DS-net/$SEQ/predictions"
python3 "$ROOT/docker/demo/make_oracle_labels.py" "$RUN_SEQ/labels" "$CLOSESET" "${STEMS[@]}"

echo "[demo] running ois_framework.py (DS-net label space, --use_refinement) in $OUT_DIR"
(cd "$OUT_DIR" && python3 "$ROOT/ois_framework.py" --dataset_dir "$OUT_DIR/kitti/sequences" \
    --target_set val --panoptic_segmentation_result DS-net --use_refinement 2>&1 \
    | grep -v -E '^\s*[0-9]+%\|' || true)

if python3 "$ROOT/docker/demo/evaluate.py" "$RUN_SEQ" "$CLOSESET" \
    "$OUT_DIR/output/sequences/$SEQ/predictions" "${STEMS[@]}"; then
  echo "[demo] RESULT: PASS"
else
  echo "[demo] RESULT: FAIL"
  exit 1
fi
