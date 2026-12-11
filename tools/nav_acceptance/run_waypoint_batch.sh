#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
source /home/gwood/bit_ws_mnt/install/setup.bash
source /home/gwood/bit_ws_mnt/neu_zloc_ws/work/install/local_setup.bash
source /home/gwood/codex_artifacts/module_repair/multiscene_1245/adapter_project_overlay/install/local_setup.bash
# Keep the established simulation stack; do not load experimental planner overlays implicitly.
clean_ld=''
IFS=: read -ra entries <<< "${LD_LIBRARY_PATH:-}"
for entry in "${entries[@]}"; do
  case "$entry" in ''|/opt/MVS*|/home/gwood/ros2_ws*|*miniconda*) continue ;; esac
  clean_ld="${clean_ld:+$clean_ld:}$entry"
done
export LD_LIBRARY_PATH="$clean_ld"
exec /usr/bin/python3 /home/gwood/bit_ws_mnt/tools/nav_acceptance/waypoint_benchmark.py batch "$@"
