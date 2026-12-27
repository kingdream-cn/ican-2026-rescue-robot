#!/usr/bin/env bash
# ============================================================================
#  iCAN 2026 Team Singularity — 实车统一启动脚本（支持多场地 profile）
#
#  用法:
#    bash bringup_match.sh --dry-fire [--profile field1] [--max-points 1..4] [--map /path/map.yaml]
#    bash bringup_match.sh --dry-fire --profile field2 --camera-encoding bgr8
#    bash bringup_match.sh --stop
#    bash bringup_match.sh --collect --profile field2
#
#  注意: 一期 50 分 MVP 保持 dry_run:=true（--live 待接通并验收动态靶后启用）。
#  必须确保 ros2 topic info /cmd_vel -v 只有 velocity_guard 1 个发布者!
# ============================================================================

MODE="dry-fire"
PROFILE="field1"
MAP_ARG=""
CAM_ENC="bgr8"
MAX_POINTS=4
LOG_DIR="${HOME}/icar_logs"
mkdir -p "${LOG_DIR}"

while [ $# -gt 0 ]; do
  case "$1" in
    --dry-fire) MODE="dry-fire"; shift ;;
    --collect) MODE="collect"; shift ;;
    --live) MODE="live"; shift ;;
    --stop) MODE="stop"; shift ;;
    --profile) PROFILE="${2:?--profile requires a name}"; shift 2 ;;
    --max-points) MAX_POINTS="${2:?--max-points requires 1..4}"; shift 2 ;;
    --map) MAP_ARG="${2:?--map requires a yaml path}"; shift 2 ;;
    --camera-encoding) CAM_ENC="${2:?--camera-encoding requires bgr8 or mono8}"; shift 2 ;;
    -h|--help) sed -n '2,12p' "$0"; exit 0 ;;
    *) echo "Unknown arg: $1"; exit 2 ;;
  esac
done

stop_all() {
  rm -f "${LOG_DIR}/match.active"
  local pat="ican_|nav2|land_clearance|camera_lowlat|camera_mjpg_pub|velocity_guard|rplidar_node|ekf_filter_node"
  if pgrep -f "${pat}" >/dev/null 2>&1; then
    echo "==> Stopping team + official ROS processes"
    if [ -f "${HOME}/icar_logs/stop_all.sh" ]; then
      bash "${HOME}/icar_logs/stop_all.sh" --full || true
    fi
    pkill -TERM -f "land_clearance_real|nav2_guarded.launch.py|match.launch.py|camera_mjpg_pub" 2>/dev/null || true
    sleep 2
    pkill -9 -f "land_clearance_real|nav2_guarded.launch.py|match.launch.py|camera_mjpg_pub" 2>/dev/null || true
  else
    echo "==> Nothing running, skipping teardown"
  fi
  rm -rf /dev/shm/fastrtps_* /dev/shm/fastdds_* /dev/shm/sem.fastrtps* 2>/dev/null || true
  ros2 daemon stop >/dev/null 2>&1 || true
  echo "==> Clean complete"
}

if [ "${MODE}" = "stop" ]; then
  stop_all
  exit 0
fi

# NOTE: do not enable `set -u` before sourcing ROS setup scripts.
source /opt/ros/humble/setup.bash
[ -f "${HOME}/ros2_ws/install/setup.bash" ] && source "${HOME}/ros2_ws/install/setup.bash"
[ -f "${HOME}/real_robot_ws/install/setup.bash" ] && source "${HOME}/real_robot_ws/install/setup.bash"

# Locate profile config directory.
SHARE_DIR="$(ros2 pkg prefix land_clearance_real 2>/dev/null)/share/land_clearance_real"
if [ -d "${HOME}/real_robot_ws/src/land_clearance_real/config/profiles/${PROFILE}" ]; then
  CONFIG_DIR="${HOME}/real_robot_ws/src/land_clearance_real/config/profiles/${PROFILE}"
elif [ -d "${SHARE_DIR}/config/profiles/${PROFILE}" ]; then
  CONFIG_DIR="${SHARE_DIR}/config/profiles/${PROFILE}"
elif [ "${MODE}" = collect ]; then
  CONFIG_DIR="${HOME}/real_robot_ws/src/land_clearance_real/config/profiles/${PROFILE}"
else
  echo "[FAIL] Profile '${PROFILE}' not found under config/profiles/"
  exit 1
fi

MODEL_PATH="${HOME}/real_robot_ws/src/land_clearance_real/models/ground_cls.onnx"
[ -f "${MODEL_PATH}" ] || MODEL_PATH="${SHARE_DIR}/models/ground_cls.onnx"
CALIB_FILE="${SHARE_DIR}/config/camera_info_640x480.yaml"

# Auto-select map paired with profile if present.
NAV_MAP_ARGS=""
if [ -n "${MAP_ARG}" ]; then
  NAV_MAP_ARGS="map:=${MAP_ARG}"
elif [ -f "${CONFIG_DIR}/map.yaml" ]; then
  NAV_MAP_ARGS="map:=${CONFIG_DIR}/map.yaml"
fi

echo "================================================================"
echo "  bringup_match.sh  mode=${MODE}  profile=${PROFILE}  max_points=${MAX_POINTS}  cam=${CAM_ENC}"
echo "  config_dir : ${CONFIG_DIR}"
echo "  model_path : ${MODEL_PATH}"
echo "  map_arg    : ${NAV_MAP_ARGS:-<official default>}"
echo "================================================================"

# 0. Hardware + thermal + throttle guard
for dev in /dev/stm32 /dev/shoot /dev/camera /dev/ttyS0; do
  if [ ! -e "${dev}" ]; then
    echo "[FAIL] Missing hardware device: ${dev}"
    exit 1
  fi
done
if command -v vcgencmd >/dev/null 2>&1; then
  TEMP_VAL="$(vcgencmd measure_temp 2>/dev/null | tr -dc '0-9.')"
  THR_VAL="$(vcgencmd get_throttled 2>/dev/null | cut -d= -f2)"
  echo "  SoC temp=${TEMP_VAL:-?}C  throttled=${THR_VAL:-?}"
  if ! awk -v t="${TEMP_VAL}" 'BEGIN{exit !(t>0 && t<70)}'; then
    echo "[FAIL] SoC temperature must be below 70C. Cool down first!"
    exit 1
  fi
  if [ "${THR_VAL}" != "0x0" ]; then
    echo "[FAIL] throttled=${THR_VAL} (undervoltage or thermal throttle detected)"
    exit 1
  fi
else
  echo "[FAIL] vcgencmd unavailable"
  exit 1
fi

if [ "${MODE}" = "live" ]; then
  echo "[FAIL] Stage-one MVP has no live target backend yet; use --dry-fire."
  exit 1
fi

START_TS=$(date +%s)
stop_all

echo "$$" > "${LOG_DIR}/match.active" || exit 1
nohup setsid bash -c '
  while read -r active < "$1" && [ "$active" = "$2" ]; do
    if ! read -r temp < /sys/class/thermal/thermal_zone0/temp || [ "$temp" -ge 75000 ]; then
      echo "Stopping at ${temp:-unknown} mC"
      exec bash "$3" --stop
    fi
    if [ "$temp" -ge 72000 ]; then echo "High temperature: $temp mC"; fi
    sleep 2
  done
' watch_temperature "${LOG_DIR}/match.active" "$$" "$0" > "${LOG_DIR}/match_thermal.log" 2>&1 &

wait_pubs() {
  local timeout_sec="$1"; shift
  python3 - "$timeout_sec" "$@" <<'PY'
import sys, time
import rclpy
from rclpy.node import Node

timeout_sec = float(sys.argv[1])
topics = sys.argv[2:]
rclpy.init()
node = Node('bringup_wait_pubs')
t0 = time.monotonic()
try:
    while time.monotonic() - t0 < timeout_sec:
        rclpy.spin_once(node, timeout_sec=0.1)
        missing = [t for t in topics if len(node.get_publishers_info_by_topic(t)) < 1]
        if not missing:
            print(f'  [OK] topics ready in {time.monotonic() - t0:.1f}s: {", ".join(topics)}')
            sys.exit(0)
        time.sleep(0.4)
    missing = [t for t in topics if len(node.get_publishers_info_by_topic(t)) < 1]
    print(f'  [FAIL] missing topics after {timeout_sec:.0f}s: {", ".join(missing)}')
    sys.exit(1)
finally:
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
PY
}

# 1. Start official chassis / lidar / speech base (use_imu locked false; camera handled by MJPG node!)
echo "==> [1/4] Starting official platform (use_imu=false, gain_angular=2.70, odom_scale=2.55, enable_camera=false)"
nohup setsid ros2 launch ican_bringup platform.launch.py \
  enable_slam:=false use_imu:=false \
  gain_angular:=2.70 odom_scale:=2.55 \
  enable_camera:=false \
  > "${LOG_DIR}/match_platform.log" 2>&1 &

wait_pubs 35 /odom /scan_filtered || { echo "[FAIL] platform topics missing (check ${LOG_DIR}/match_platform.log)"; stop_all; exit 1; }
[[ "$(cat "${LOG_DIR}/match.active")" == "$$" ]] || exit 1

# 2-4. Start guarded Nav2, dry-run shooter, and team nodes IN PARALLEL while camera finishes opening
LOCALIZE_ONLY=false
if [ "${MODE}" = collect ]; then LOCALIZE_ONLY=true; fi
echo "==> Starting guarded Nav2 (localization_only=${LOCALIZE_ONLY})"
nohup setsid ros2 launch land_clearance_real nav2_guarded.launch.py \
  localization_only:="${LOCALIZE_ONLY}" \
  ${NAV_MAP_ARGS} \
  > "${LOG_DIR}/match_nav2.log" 2>&1 &

if [ "${MODE}" = collect ]; then
  nohup setsid python3 -u "${HOME}/real_robot_ws/src/land_clearance_real/land_clearance_real/camera_mjpg_pub.py" \
    --ros-args -p "calib_file:=${CALIB_FILE}" > "${LOG_DIR}/match_camera.log" 2>&1 &
else
  echo "==> [3/4] Starting shooter (dry_run:=true)"
  nohup setsid ros2 launch ican_shoot_serial shoot.launch.py dry_run:=true \
    > "${LOG_DIR}/match_shoot.log" 2>&1 &

  echo "==> [4/4] Starting team match nodes"
  nohup setsid ros2 launch land_clearance_real match.launch.py \
    dry_run:=true \
    max_points:="${MAX_POINTS}" \
    config_dir:="${CONFIG_DIR}" \
    model_path:="${MODEL_PATH}" \
    calib_file:="${CALIB_FILE}" \
    > "${LOG_DIR}/match_team.log" 2>&1 &
fi

if ! python3 -u "$(dirname "$0")/check_ready.py" "${MODE}" "${CONFIG_DIR}"
then
  echo "[FAIL] Readiness check failed! Stopping immediately."
  stop_all
  exit 1
fi
ELAPSED=$(( $(date +%s) - START_TS ))
[[ "$(cat "${LOG_DIR}/match.active")" == "$$" ]] || exit 1
if [ "${MODE}" = collect ]; then
  echo "Static collection ready in ${ELAPSED}s. Profile: ${PROFILE}"
  exit 0
fi

echo "================================================================"
echo "  READY in wait_start (0 speed, ${ELAPSED}s). /cmd_vel Publisher count = 1 OK"
echo "  1. Check AMCL pose: ros2 topic echo /amcl_pose --once"
echo "  2. Open E-stop terminal (type, DO NOT press Enter):"
echo "       bash ~/ros2_ws/src/ican_bringup/scripts/kill_hard.sh"
echo "  3. Start 50-point run:"
echo "       ros2 service call /mission/start std_srvs/srv/Trigger {}"
echo "  Logs: ${LOG_DIR}/match_*.log"
echo "================================================================"
