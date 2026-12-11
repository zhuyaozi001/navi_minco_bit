#!/usr/bin/env bash
# 北理导航仿真的"干净运行"harness。
#
# 背景：多轮实验被两类环境残留污染，导致结论无效：
#   1) ros2 launch 收到 SIGTERM 后其子进程（parameter_bridge / map_server / 各 server）残留，
#      造成 /clock 多发布者 → 仿真时间跳变 → TF 清空 → nav2 报 "Robot is out of bounds"。
#   2) 大量 SIGKILL 后 /dev/shm 里堆积 fastrtps_* 段，造成服务发现错乱、map_server 卡在
#      Configuring → /map 无发布者 → 全局 costmap 退化为 5×5 m。
#
# 用法：
#   sim_harness.sh clean            清理所有残留进程与 /dev/shm
#   sim_harness.sh launch [world]   后台启动仿真（默认 rmuc_2027），日志 /tmp/sim_harness.log
#   sim_harness.sh ready [timeout]  等待并校验 /clock=1、/map=1 且宽 583、planner active
#   sim_harness.sh stop             停止仿真（含残留）
#   sim_harness.sh check            打印当前环境健康摘要
#
# 退出码：ready 成功 0，超时 1。

set -o pipefail

WS=/home/gwood/bit_ws_mnt
SHARE="$WS/src/simulation/sentry_simulation"
LOG=${SIM_LOG:-/tmp/sim_harness.log}
PIDFILE=/tmp/sim_harness.pid

DEFAULT_DOMAIN=71
ros_env() {
  export ROS_DOMAIN_ID="${SIM_DOMAIN:-$DEFAULT_DOMAIN}"
  # 保留默认 DDS 传输；UDP-only 配置会使 planner_server 卡在 Configuring。
  unset FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE

  # 清理 PATH/LD 污染后再 source，保证 rclpy 用系统 python、libpcl 用系统 libusb
  local clean_path clean_ld
  clean_path=$(printf '%s' "${PATH:-}" | tr ':' '\n' | grep -v miniconda | grep -v node_modules | awk 'NF' | paste -sd:)
  export PATH="/usr/bin:${clean_path}"
  source /opt/ros/humble/setup.bash >/dev/null 2>&1
  source "${WS}/install/setup.bash" >/dev/null 2>&1
  clean_ld=$(printf '%s' "${LD_LIBRARY_PATH:-}" | tr ':' '\n' | grep -v '^/opt/MVS' | grep -v '^/home/gwood/ros2_ws' | awk 'NF' | paste -sd:)
  export LD_LIBRARY_PATH="${clean_ld}"
}

kill_leftovers() {
  local pats=("ign gazebo" "ruby.*gazebo" "gz-sim" \
              "/home/gwood/bit_ws_mnt/install/" \
              "parameter_bridge" "ros_gz" \
              "/opt/ros/humble/lib/.*_server" \
              "/opt/ros/humble/lib/nav2_lifecycle_manager/lifecycle_manager" \
              "/opt/ros/humble/lib/tf2_ros/static_transform_publisher" \
              "/opt/ros/humble/lib/nav2_bt_navigator/bt_navigator" \
              "/opt/ros/humble/lib/nav2_waypoint_follower/waypoint_follower" \
              "/opt/ros/humble/lib/nav2_velocity_smoother/velocity_smoother" \
              "component_container" "rclcpp_components" \
              "rviz2" "ros2 launch sentry_simulation")
  local p pat
  for pat in "${pats[@]}"; do
    for p in $(pgrep -f "$pat" 2>/dev/null); do
      [[ "$p" == "$$" ]] && continue
      kill -9 "$p" 2>/dev/null
    done
  done
}

cmd_clean() {
  kill_leftovers
  sleep 2
  kill_leftovers          # 二次清扫，覆盖清理过程中新起的子进程
  rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null
  local left
  left=$(pgrep -af "ign gazebo|parameter_bridge|/home/gwood/bit_ws_mnt/install/" 2>/dev/null | grep -v pgrep | wc -l)
  echo "clean: remaining=$left shm=$(ls /dev/shm 2>/dev/null | grep -c fastrtps)"
}

cmd_launch() {
  local world=${1:-rmuc_2027}
  ros_env
  export ROS_DOMAIN_ID="${SIM_DOMAIN:-$DEFAULT_DOMAIN}"
  export SENTRY_SIMULATION_SHARE="${SHARE}"
  export IGN_GAZEBO_RESOURCE_PATH="${SHARE}/resource/models:${IGN_GAZEBO_RESOURCE_PATH:-}"
  export GZ_SIM_RESOURCE_PATH="${SHARE}/resource/models:${GZ_SIM_RESOURCE_PATH:-}"
  export SDF_PATH="${SHARE}/resource/models:${SDF_PATH:-}"
  export IGN_FILE_PATH="${SHARE}/resource/models:${IGN_FILE_PATH:-}"
  : > "$LOG"
  setsid nohup ros2 launch sentry_simulation simulation.launch.py \
    chassis_type:=omni world:="$world" headless:=true rviz:=false use_icp:=false \
    >> "$LOG" 2>&1 &
  echo $! > "$PIDFILE"
  echo "launch: world=$world pid=$(cat "$PIDFILE") log=$LOG"
}

pub_count() { # $1=topic
  ros_env
  timeout 15 ros2 topic info "$1" --no-daemon 2>/dev/null | awk -F': ' '/Publisher count/{print $2; exit}'
}

cmd_ready() {
  local timeout=${1:-90} t0
  t0=$(date +%s)
  while :; do
    local c m mw nav dead
    c=$(pub_count /clock)
    m=$(pub_count /map)
    mw=$(ros_env; timeout 12 ros2 topic echo --once --no-daemon /map --field info.width 2>/dev/null | tr -d ' ')
    nav=$(grep -c "lifecycle_manager_navigation\]: .*Managed nodes are active" "$LOG" 2>/dev/null || true)
    dead=$(grep -c "process has died" "$LOG" 2>/dev/null || true)
    if [[ "$c" == "1" && "$m" == "1" && "$mw" == "583" && "${nav:-0}" -ge 1 && "${dead:-0}" -eq 0 ]]; then
      echo "ready: clock_pub=1 map_pub=1 map_w=583 nav2=active dead=0 ($(( $(date +%s) - t0 ))s)"
      return 0
    fi
    if (( $(date +%s) - t0 > timeout )); then
      echo "ready: TIMEOUT clock_pub=${c:-?} map_pub=${m:-?} map_w=${mw:-?} nav2=${nav:-?} dead=${dead:-?}"
      return 1
    fi
    sleep 3
  done
}

cmd_stop() {
  kill_leftovers
  sleep 2
  rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null
  echo "stop: remaining=$(pgrep -af "ign gazebo|parameter_bridge|/home/gwood/bit_ws_mnt/install/" 2>/dev/null | grep -v pgrep | wc -l)"
}

cmd_check() {
  echo "clock_pub=$(pub_count /clock) map_pub=$(pub_count /map)"
  echo "planner=$(ros_env; timeout 10 ros2 lifecycle get /planner_server 2>/dev/null | head -1)"
  echo "bt_navigator=$(ros_env; timeout 10 ros2 lifecycle get /bt_navigator 2>/dev/null | head -1)"
  echo "time_jumps=$(grep -c 'jump back in time' "$LOG" 2>/dev/null || true)"
  echo "dead_procs=$(grep -c 'process has died' "$LOG" 2>/dev/null || true)"
  echo "shm=$(ls /dev/shm 2>/dev/null | grep -c fastrtps)"
}

case "${1:-}" in
  clean)   cmd_clean ;;
  launch)  cmd_launch "${2:-rmuc_2027}" ;;
  ready)   cmd_ready "${2:-90}" ;;
  stop)    cmd_stop ;;
  check)   cmd_check ;;
  *) echo "usage: $0 {clean|launch [world]|ready [timeout]|stop|check}"; exit 2 ;;
esac
