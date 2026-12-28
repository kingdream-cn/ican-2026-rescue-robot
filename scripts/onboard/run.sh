#!/usr/bin/env bash
set -e
APP_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$APP_DIR"
if [[ $1 == stop ]]; then
    exec bash runtime/bringup_match.sh --stop
fi
if [[ $1 == log ]]; then
    exec tail -n 30 -F "$HOME/icar_logs/match_team.log"
fi
case ${1:-4} in
    1|4) points=${1:-4} ;;
    *) echo "用法：bash ~/${APP_DIR##*/}/run.sh [1|4|log|stop]"; exit 2 ;;
esac
active="$HOME/icar_logs/match.active"
mkdir -p "$HOME/icar_logs"
exec 8>"$HOME/icar_logs/field2_run.lock"
if ! flock -n 8 || [[ -e $active ]] || pgrep -x 'competition_nod|velocity_guard' >/dev/null; then
    echo "已有任务进程。查看进度用 bash ~/${APP_DIR##*/}/run.sh log，收车用 bash ~/${APP_DIR##*/}/run.sh stop"
    exit 1
fi
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONPATH="$PWD/deps${PYTHONPATH:+:$PYTHONPATH}"
export ROS_LOCALHOST_ONLY=1
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
sha256sum --quiet -c SHA256SUMS
camera=$(readlink -e /dev/camera) || { echo '找不到车载相机'; exit 1; }
usb=$(readlink -e "/sys/class/video4linux/${camera##*/}/device/..")
if [[ -f $usb/idVendor && $(<"$usb/idVendor") == 32e4 && $(<"$usb/idProduct") == 9230 ]]; then
    if [[ $(<"$usb/power/control") != on ]]; then
        echo '正在唤醒摄像头并关闭 USB 自动休眠'
        echo on | sudo -n tee "$usb/power/control" >/dev/null
    fi
    if [[ $(<"$usb/power/control") != on || $(<"$usb/power/runtime_status") != active ]]; then
        echo '摄像头仍在休眠，请检查相机状态'
        exit 1
    fi
    echo '摄像头 USB 已唤醒'
fi
if [[ ! -f ws/install/setup.bash || ! -f ws/.built ]]; then
    (cd ws && colcon build --symlink-install --packages-select land_clearance_real && touch .built)
fi
source ws/install/setup.bash
test "$(ros2 pkg prefix land_clearance_real)" = "$PWD/ws/install/land_clearance_real"
mkdir -p ~/icar_logs
python3 -B - <<'PY'
import numpy as np
from pathlib import Path
from land_clearance_real.configuration import load_config
from land_clearance_real.ground_classifier import FieldGroundClassifier

package = Path("ws/src/land_clearance_real")
mission, control = load_config(package / "config/profiles/field2")
if not mission["calibrated"] or control["ring_shots"] < 1 or control["dynamic_shots"] < 1:
    raise SystemExit("检查 field2 标定和发射次数配置（需 calibrated=true 且 ring_shots/dynamic_shots >= 1）")
classifier = FieldGroundClassifier(str(package / "models/ground_cls.onnx"))
classifier.predict(np.zeros((480, 640, 3), dtype=np.uint8), "bgr8")
print("官方十张模板、识别模型推理自检通过")
PY
log=$(mktemp ~/icar_logs/field2-start.XXXXXX)
export FIELD2_MATCH_ID="${log##*/}"
trap 'bash runtime/bringup_match.sh --stop' EXIT
trap 'exit 130' INT TERM HUP
set -o pipefail
echo "【实车开火模式 dry_run=False】将运行 $points 个点并返航，每点进框停稳后直接开火 1 发（无视觉瞄准）。"
if ! bash runtime/bringup_match.sh --live --profile field2 --max-points "$points" 8>&- | tee "$log" ||
   ! grep -q '^inside_home=True' "$log" || ! grep -q 'READY in wait_start' "$log"; then
    echo '自检未通过。先看上方报错，确认已停稳再重新摆车。'
    exit 1
fi
exec 8>&-
for node in ican_base_driver_node velocity_guard competition_node; do
    pid=$(pgrep -f "/${node}([[:space:]]|$)" || true)
    if [[ ! $pid =~ ^[0-9]+$ ]]; then
        echo "$node 数量异常，取消发车。"
        exit 1
    fi
    node_pids+=("$pid")
done
if ! python3 -Bu runtime/start_once.py "${node_pids[@]}" 2>&1 | tee -a "$log" ||
   ! read -r current < "$active" || [[ $current != "$FIELD2_MATCH_ID" ]]; then
    echo '正在收车，请等待清理完成。'
    exit 1
fi
trap - EXIT INT TERM HUP
echo "已接单。紧急情况用第二窗口急停，Ctrl+C 只退出查看。收车用 bash ~/${APP_DIR##*/}/run.sh stop"
python3 monitor.py "$HOME/icar_logs/match_team.log" "$points" "$FIELD2_MATCH_ID" "${node_pids[@]}"
