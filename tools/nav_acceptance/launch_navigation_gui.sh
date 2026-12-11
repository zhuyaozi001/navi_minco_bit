#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
source /home/gwood/bit_ws_mnt/install/local_setup.bash
source /home/gwood/bit_ws_mnt/neu_zloc_ws/work/install/local_setup.bash
source /home/gwood/codex_artifacts/module_repair/multiscene_1245/adapter_project_overlay/install/local_setup.bash
source /home/gwood/codex_artifacts/module_repair/multiscene_1245/controller_project_overlay/install/local_setup.bash
source /home/gwood/codex_artifacts/module_repair/recovery_smooth_20261211/install/minco_planner/share/minco_planner/local_setup.bash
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
unset PYTHONHOME
exec /usr/bin/python3 '/media/gwood/Data/北极熊开源/pb2025_sentry_nav-main/navi_minco_bit/tools/nav_acceptance/navigation_gui.py'
