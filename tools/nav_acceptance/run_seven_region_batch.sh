#!/usr/bin/env bash
# Use the same stack as the 0.40 m blue-point route runs.
set -euo pipefail
set +u
source /opt/ros/humble/setup.bash
source /home/gwood/bit_ws_mnt/install/local_setup.bash
source /home/gwood/bit_ws_mnt/neu_zloc_ws/work/install/local_setup.bash
source /home/gwood/codex_artifacts/module_repair/multiscene_1245/adapter_project_overlay/install/local_setup.bash
source /home/gwood/codex_artifacts/module_repair/multiscene_1245/controller_project_overlay/install/local_setup.bash
source /home/gwood/codex_artifacts/module_repair/recovery_smooth_20261211/install/minco_planner/share/minco_planner/local_setup.bash
set -u
export AMENT_PREFIX_PATH="/home/gwood/codex_artifacts/module_repair/recovery_smooth_20261211/backend_overlay:${AMENT_PREFIX_PATH:-}"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export PATH="/usr/bin:$PATH"
clean_ld=''
IFS=: read -ra entries <<< "${LD_LIBRARY_PATH:-}"
for entry in "${entries[@]}"; do
  case "$entry" in ''|/opt/MVS*|/home/gwood/ros2_ws*|*miniconda*) continue ;; esac
  clean_ld="${clean_ld:+$clean_ld:}$entry"
done
export LD_LIBRARY_PATH="$clean_ld"
exec /usr/bin/python3 /home/gwood/bit_ws_mnt/tools/nav_acceptance/waypoint_benchmark.py batch \
  --runner /home/gwood/codex_artifacts/module_repair/random_route_candidates/run_blue_recovery_smooth_direct_start_domain228_20261211.py \
  --prior /home/gwood/codex_artifacts/module_repair/random_route_candidates/lidar_down03_20261211/prior_bundle "$@"
