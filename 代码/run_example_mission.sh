#!/usr/bin/env bash
# =============================================================================
# iCAN 陆地障碍物清除（陆地清障）· 仿真平台启动脚本
#
# 平台会在编译完成、仿真环境与裁判已启动好之后执行本脚本。
# 脚本只做四件事：
#   1) 加载 ROS 2 与工作空间环境；
#   2) 只启动本队自己的三个节点（速度守卫、视觉、任务状态机）；
#   3) 监控节点，任一节点异常退出就报错并以非零码退出，避免空等 300 秒；
#   4) 任务结束后回收全部子进程并退出，满足"节点正常退出"的判定。
#
# 按《ROS 仿真测评注意事项》：不启动仿真器与裁判、不启动可视化工具，
# 不读取随机化文件，不使用仿真真值话题。
# =============================================================================

# 注意：不要开启 set -u（nounset）。ROS 2 的 setup.bash 会引用未定义变量
# （例如 AMENT_TRACE_SETUP_FILES），在 nounset 下会直接报错退出。
set +u

# ---- 0. 定位工作空间根目录（平台通常在工作空间根目录执行脚本） ----
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" >/dev/null 2>&1 && pwd)"
WORKSPACE=""
for candidate in "$PWD" "$SCRIPT_DIR"; do
  if [ -f "$candidate/install/setup.bash" ] || [ -d "$candidate/src" ]; then
    WORKSPACE="$candidate"
    break
  fi
done
[ -n "$WORKSPACE" ] || WORKSPACE="$SCRIPT_DIR"
cd "$WORKSPACE" || { echo "[starter] cannot cd to $WORKSPACE" >&2; exit 1; }
HERE="$WORKSPACE"

# ---- 1. 加载环境 ----
if [ -f /opt/ros/humble/setup.bash ]; then
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
fi

# 工作空间已由平台编译；正常应存在 install/setup.bash。
if [ -f "$HERE/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "$HERE/install/setup.bash"
else
  echo "[starter] install/setup.bash not found; building the workspace once ..." >&2
  colcon build --symlink-install --packages-select land_clearance_mission \
    || { echo "[starter] build failed" >&2; exit 1; }
  # shellcheck disable=SC1091
  source "$HERE/install/setup.bash"
fi

# 环境自检：包必须可被找到，且三个可执行文件存在。
PKG_PREFIX="$(ros2 pkg prefix land_clearance_mission 2>/dev/null || true)"
if [ -z "$PKG_PREFIX" ]; then
  echo "[starter] package land_clearance_mission not found in ROS environment" >&2
  exit 1
fi
NODE_LIB="$PKG_PREFIX/lib/land_clearance_mission"
for exe in competition_node competition_vision velocity_guard; do
  if [ ! -x "$NODE_LIB/$exe" ]; then
    echo "[starter] missing executable: $NODE_LIB/$exe" >&2
    exit 1
  fi
done

echo "[starter] ROS_DISTRO=${ROS_DISTRO:-?} workspace=$HERE prefix=$PKG_PREFIX"
echo "[starter] starting mission nodes ..."

# ---- 2. 启动本队节点（直接执行安装后的可执行文件，便于精确回收进程） ----
# 速度守卫：全工程唯一发布 /cmd_vel 的节点，按合速度 0.49 m/s 限速。
"$NODE_LIB/velocity_guard" --ros-args \
  -p maximum_speed:=0.49 -p use_sim_time:=false -p check_other_publishers:=false &
GUARD_PID=$!

# 视觉节点：订阅 /camera/image，输出 /mission/vision（识别结果与靶位定位）。
"$NODE_LIB/competition_vision" --ros-args \
  -p use_sim_time:=true &
VISION_PID=$!

# 任务状态机：1->2->3->4->home，负责识别话术、点位声明、射击与完赛声明。
# feedback_mode=platform：平台不提供命中反馈，射击受理后按流程推进（开环）。
# exit_after_finish/exit_on_failure：结束或不可恢复失败后主动退出。
"$NODE_LIB/competition_node" --ros-args \
  -p use_sim_time:=true \
  -p navigation_mode:=waypoints \
  -p feedback_mode:=platform \
  -p start_delay_sec:=3.0 \
  -p post_shot_settle_sec:=1.0 \
  -p shots_per_point:=2 \
  -p degrade_on_failure:=true \
  -p aim_timeout_sim:=8.0 \
  -p stop_speed_tol:=0.05 -p stop_rotation_tol:=0.15 \
  -p fine_position_tol:=0.03 -p fine_yaw_tol:=0.04 \
  -p home_position_tol:=0.12 -p home_yaw_tol:=0.08 \
  -p scan_grace_sec:=2.0 \
  -p exit_after_finish:=true \
  -p exit_on_failure:=true \
  -p exit_hold_sec:=1.0 &
MISSION_PID=$!

# ---- 3. 退出清理：任何路径都停掉全部子节点（幂等） ----
CLEANED=0
cleanup() {
  [ "$CLEANED" -eq 1 ] && return 0
  CLEANED=1
  for pid in "${MISSION_PID:-}" "${VISION_PID:-}" "${GUARD_PID:-}"; do
    [ -n "$pid" ] && kill -TERM "$pid" 2>/dev/null || true
  done
  # 最多等 5 s 优雅退出，仍未退出则强杀，保证脚本一定能结束。
  for _ in 1 2 3 4 5 6 7 8 9 10; do
    alive=0
    for pid in "${MISSION_PID:-}" "${VISION_PID:-}" "${GUARD_PID:-}"; do
      [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null && alive=1
    done
    [ "$alive" -eq 0 ] && return 0
    sleep 0.5
  done
  for pid in "${MISSION_PID:-}" "${VISION_PID:-}" "${GUARD_PID:-}"; do
    [ -n "$pid" ] && kill -KILL "$pid" 2>/dev/null || true
  done
}
trap 'cleanup; exit 130' INT TERM
trap cleanup EXIT

# ---- 4. 监控：任一辅助节点异常退出就立即报错，避免空等 300 秒 ----
while kill -0 "$MISSION_PID" 2>/dev/null; do
  if ! kill -0 "$GUARD_PID" 2>/dev/null; then
    echo "[starter] velocity_guard exited unexpectedly" >&2
    cleanup; wait 2>/dev/null || true; exit 1
  fi
  if ! kill -0 "$VISION_PID" 2>/dev/null; then
    echo "[starter] competition_vision exited unexpectedly (check textures / cv_bridge / camera)" >&2
    cleanup; wait 2>/dev/null || true; exit 1
  fi
  sleep 1
done

# ---- 5. 任务节点结束：回收其它节点并退出 ----
wait "$MISSION_PID"
STATUS=$?
cleanup
wait 2>/dev/null || true

echo "[starter] mission finished with status $STATUS"
exit "$STATUS"