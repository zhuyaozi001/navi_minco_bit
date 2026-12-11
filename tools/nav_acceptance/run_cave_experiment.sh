#!/usr/bin/env bash
set -eo pipefail

ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
WS=${WS:-/home/gwood/bit_ws_mnt}
SPEC="$ROOT/tools/nav_acceptance/cave_experiment.yaml"
SCENARIO=all
OUT_ROOT="/tmp/cave_experiment_$(date +%Y%m%d_%H%M%S)"
DOMAIN=${SIM_DOMAIN:-71}

while (($#)); do
  case "$1" in
    --spec) SPEC=$2; shift 2 ;;
    --scenario) SCENARIO=$2; shift 2 ;;
    --out-root) OUT_ROOT=$2; shift 2 ;;
    --domain) DOMAIN=$2; shift 2 ;;
    *) echo "unknown argument: $1" >&2; exit 2 ;;
  esac
done

ros_env() {
  export ROS_DOMAIN_ID="$DOMAIN"
  unset FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
  export PATH=$(/usr/bin/python3 -c 'import os; print(":".join(p for p in os.environ.get("PATH", "").split(":") if p and "miniconda" not in p and "node_modules" not in p))')
  export PATH="/usr/bin:$PATH"
  source /opt/ros/humble/setup.bash
  source "$WS/install/setup.bash"
  export LD_LIBRARY_PATH=$(/usr/bin/python3 -c 'import os; print(":".join(p for p in os.environ.get("LD_LIBRARY_PATH", "").split(":") if p and not p.startswith("/opt/MVS") and not p.startswith("/home/gwood/ros2_ws")))')
  export SENTRY_SIMULATION_SHARE="$WS/src/simulation/sentry_simulation"
  export IGN_GAZEBO_RESOURCE_PATH="$SENTRY_SIMULATION_SHARE/resource/models:${IGN_GAZEBO_RESOURCE_PATH:-}"
  export GZ_SIM_RESOURCE_PATH="$SENTRY_SIMULATION_SHARE/resource/models:${GZ_SIM_RESOURCE_PATH:-}"
  export SDF_PATH="$SENTRY_SIMULATION_SHARE/resource/models:${SDF_PATH:-}"
  export IGN_FILE_PATH="$SENTRY_SIMULATION_SHARE/resource/models:${IGN_FILE_PATH:-}"
}

LAUNCH_PID=""
cleanup() {
  if [[ -n "$LAUNCH_PID" ]]; then
    kill "$LAUNCH_PID" 2>/dev/null || true
  fi
  bash "$ROOT/tools/nav_acceptance/sim_harness.sh" clean >/dev/null 2>&1 || true
  if [[ -n "$LAUNCH_PID" ]]; then
    wait "$LAUNCH_PID" 2>/dev/null || true
  fi
}
trap cleanup EXIT

mapfile -t SCENARIOS < <(/usr/bin/python3 - "$SPEC" "$SCENARIO" <<'PY'
import sys, yaml
spec = yaml.safe_load(open(sys.argv[1], encoding='utf-8'))
requested = sys.argv[2]
names = [s['name'] for s in spec['scenarios']]
if requested != 'all':
    if requested not in names:
        raise SystemExit(f'unknown scenario {requested}; choose {names} or all')
    names = [requested]
print('\n'.join(names))
PY
)

mkdir -p "$OUT_ROOT"
printf '%s\n' "$OUT_ROOT"
SCENARIO_INDEX=0
for NAME in "${SCENARIOS[@]}"; do
  OUT="$OUT_ROOT/$NAME"
  LOG="$OUT/sim.log"
  mkdir -p "$OUT"
  read -r SX SY SZ SYAW WORLD USE_ICP GICP_CONTINUOUS VERTICAL_DYNAMIC_LIMIT < <(/usr/bin/python3 - "$SPEC" "$NAME" <<'PY'
import sys, yaml
spec = yaml.safe_load(open(sys.argv[1], encoding='utf-8'))
s = next(s for s in spec['scenarios'] if s['name'] == sys.argv[2])
use_icp = bool(s.get('use_icp', spec.get('use_icp', False)))
gicp_continuous = bool(s.get('gicp_continuous', spec.get('gicp_continuous', False)))
vertical_limit = float(s.get('vertical_dynamic_acceleration_limit', spec.get('vertical_dynamic_acceleration_limit', 0.0)))
print(*s['spawn'], s['world'], int(use_icp), int(gicp_continuous), vertical_limit)
PY
)
  success=0
  for ATTEMPT in 1 2 3; do
    LOG="$OUT/sim_attempt${ATTEMPT}.log"
    cleanup
    ros_env
    export ROS_DOMAIN_ID=$((DOMAIN + SCENARIO_INDEX))
    echo "SCENARIO_START $NAME attempt=$ATTEMPT domain=$ROS_DOMAIN_ID spawn=($SX,$SY,$SZ,$SYAW) out=$OUT"
    ros2 launch sentry_simulation simulation.launch.py \
      chassis_type:=omni world:="$WORLD" headless:=true rviz:=false use_icp:="$USE_ICP" \
      gicp_continuous:="$GICP_CONTINUOUS" \
      gicp_results_path:="$OUT/gicp_results_attempt${ATTEMPT}.csv" \
      vertical_dynamic_acceleration_limit:="$VERTICAL_DYNAMIC_LIMIT" \
      spawn_x:="$SX" spawn_y:="$SY" spawn_z:="$SZ" spawn_yaw:="$SYAW" \
      >"$LOG" 2>&1 &
    LAUNCH_PID=$!

    ready=0
    for _ in {1..35}; do
      if [[ -f "$LOG" ]]; then
        log_text=$(<"$LOG")
        if [[ "$log_text" == *"lifecycle_manager_navigation"*"Managed nodes are active"* ]]; then
          ready=1
          break
        fi
        if [[ "$log_text" == *"process has died"* ]]; then
          break
        fi
      fi
      sleep 1
    done
    if [[ "$ready" != 1 ]]; then
      echo "SCENARIO_RETRY $NAME attempt=$ATTEMPT log=$LOG" >&2
      continue
    fi

    set +e
    /usr/bin/python3 "$ROOT/tools/nav_acceptance/cave_experiment.py" \
      --spec "$SPEC" --scenario "$NAME" --out "$OUT" --log "$LOG"
    rc=$?
    set -e
    if [[ "$rc" -ne 0 ]]; then
      echo "SCENARIO_COLLECT_RETRY $NAME attempt=$ATTEMPT rc=$rc" >&2
      continue
    fi
    success=1
    break
  done
  if [[ "$success" != 1 ]]; then
    echo "SCENARIO_ENV_FAIL $NAME after 3 attempts" >&2
    exit 1
  fi
  echo "SCENARIO_COMPLETE $NAME report=$OUT/report.md"
  cleanup
  LAUNCH_PID=""
  SCENARIO_INDEX=$((SCENARIO_INDEX + 1))
done

printf 'EXPERIMENT_SUITE_COMPLETE out=%s\n' "$OUT_ROOT"
