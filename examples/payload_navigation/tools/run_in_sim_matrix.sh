#!/usr/bin/env bash
# Run the full in-sim experiment matrix (3 scenarios x 3 planners x 4 payloads)
# plus the payload-compensation ablation, one Isaac Sim process per episode.
#
# Usage on the Ubuntu 22.04 + Isaac Sim 5.1 host (with Pegasus v5.1.0 installed):
#     bash tools/run_in_sim_matrix.sh
#     ISAAC_RUN="$HOME/isaacsim/python.sh" bash tools/run_in_sim_matrix.sh
#     SCENARIOS="sparse_pillars" PLANNERS="astar" bash tools/run_in_sim_matrix.sh   # quick subset
#
# Each episode launches Isaac Sim (startup ~30-60 s), flies for ~10-20 s of sim
# time and writes one JSON file to results/episodes/.
set -u

cd "$(dirname "$0")/.."
PROJECT_DIR="$(pwd)"
OUT_DIR="${OUT_DIR:-$PROJECT_DIR/results/episodes}"
SCENARIOS="${SCENARIOS:-sparse_pillars cluttered_pillars wall_corridor}"
PLANNERS="${PLANNERS:-straight apf astar}"
PAYLOADS="${PAYLOADS:-0.0 0.5 1.0 1.5}"
TIMEOUT="${TIMEOUT:-60}"

if [ -n "${ISAAC_RUN:-}" ]; then
    read -r -a ISAAC_CMD <<< "$ISAAC_RUN"
elif command -v isaac_run >/dev/null 2>&1; then
    ISAAC_CMD=(isaac_run)
else
    ISAAC_CMD=("${ISAACSIM_PATH:-$HOME/isaacsim}/python.sh")
fi

echo "[matrix] launcher: ${ISAAC_CMD[*]}"
mkdir -p "$OUT_DIR"

for s in $SCENARIOS; do
  for p in $PLANNERS; do
    for m in $PAYLOADS; do
      echo "[matrix] scenario=$s planner=$p payload=$m"
      "${ISAAC_CMD[@]}" run_experiment.py --scenario "$s" --planner "$p" --payload "$m" \
          --timeout "$TIMEOUT" --out-dir "$OUT_DIR" || echo "[matrix] episode failed, continuing"
    done
  done
done

# ablation: controller ignores the payload mass (A*, sparse pillars)
for m in 0.5 1.0 1.5; do
  echo "[matrix] ablation no-compensation payload=$m"
  "${ISAAC_CMD[@]}" run_experiment.py --scenario sparse_pillars --planner astar --payload "$m" \
      --no-compensate --timeout "$TIMEOUT" --out-dir "$OUT_DIR" || echo "[matrix] ablation failed, continuing"
done

echo "[matrix] done. Summarize with: python tools/summarize_in_sim_results.py --in-dir $OUT_DIR"
