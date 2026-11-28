#!/usr/bin/env bash
# Rerun every reported simulation experiment and its tables. Wall times are logged to out/run_log.txt.
set -euo pipefail
W=${WORKERS:-13}
log=out/run_log.txt
mkdir -p out
{
  echo "arm-calib $(git rev-parse --short HEAD) $(git status --porcelain | wc -l | tr -d ' ') uncommitted files"
  echo "roarm-mcp $(uv run python -c 'from importlib.metadata import version; print(version("roarm-mcp"))')"
  echo "mujoco $(uv run python -c 'import mujoco; print(mujoco.__version__)'), opencv $(uv run python -c 'import cv2; print(cv2.__version__)')"
  echo "python $(uv run python -c 'import sys; print(sys.version.split()[0])'), $(uname -sm), $W workers"
} > "$log"
step() {
  local name=$1; shift
  local t0=$(date +%s)
  "$@" > "out/${name}_log.txt" 2>&1
  echo "$name: $(( $(date +%s) - t0 )) s  ($*)" | tee -a "$log"
}
step identifiability uv run python scripts/kinematic_identifiability.py --seeds 0 1 2 3 4
step evaluate uv run python -m arm_calib.evaluate --seeds 20 --workers "$W"
step report uv run python -m arm_calib.report
step grasp_reloc uv run python -m arm_calib.evaluate_grasp --experiment reloc --seeds 20 --workers "$W"
step grasp_kin uv run python -m arm_calib.evaluate_grasp --experiment kin --seeds 20 --workers "$W"
step report_grasp uv run python -m arm_calib.report_grasp
# Closed loop: held-out seeds 20-39 (seeds 0-19 were used for a first run that informed the controller).
step closed_loop uv run python -m arm_calib.closed_loop --first-seed 20 --seeds 20 --workers "$W"
step closed_loop_report uv run python -m arm_calib.closed_loop --report
step closed_loop_control uv run python -m arm_calib.closed_loop --first-seed 20 --seeds 20 --sigmas 0.3 \
  --scenarios both_std --workers "$W" --out out/closed_loop_control_raw.json
step closed_loop_control_report uv run python -m arm_calib.closed_loop --report --out out/closed_loop_control_raw.json
step figures uv run --group figures python scripts/make_figures.py
