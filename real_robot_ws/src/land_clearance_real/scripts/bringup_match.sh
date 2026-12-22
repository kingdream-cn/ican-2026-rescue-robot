#!/usr/bin/env bash
# Run on the vehicle after sourcing Humble, original workspace and team overlay.
set -eo pipefail
usage() {
  cat <<'HELP'
Usage: bash bringup_match.sh --dry-fire --map /absolute/map.yaml \
  --nav-params /absolute/nav2_params.yaml --config-dir /absolute/team_config \
  [--model /absolute/ground_cls.onnx] [--check]

--check validates local files and the ROS graph without starting hardware.
Starts in wait_start. No shooter driver, official mission, or velocity smoother.
No live mode is implemented. Existing ROS nodes must be stopped by their operator.
HELP
}
TASK_MODE='' TASK_MAP='' TASK_NAV='' TASK_CONFIG='' TASK_MODEL='' TASK_CHECK=0
while (($#)); do
  case "$1" in
    --help|-h) usage; exit 0 ;;
    --dry-fire) TASK_MODE=dry; shift ;;
    --check) TASK_CHECK=1; shift ;;
    --map|--nav-params|--config-dir|--model)
      if (($# < 2)); then usage >&2; exit 2; fi
      case "$1" in
        --map) TASK_MAP=$2 ;; --nav-params) TASK_NAV=$2 ;;
        --config-dir) TASK_CONFIG=$2 ;; --model) TASK_MODEL=$2 ;;
      esac
      shift 2 ;;
    *) printf 'Unsupported argument: %s\n' "$1" >&2; usage >&2; exit 2 ;;
  esac
done
if [[ "$TASK_MODE" != dry || -z "$TASK_MAP" || -z "$TASK_NAV" || -z "$TASK_CONFIG" ]]; then
  usage >&2; exit 2
fi
if [[ "${ROS_DISTRO:-}" != humble ]]; then
  echo 'Source ROS 2 Humble, original workspace, then team overlay first.' >&2; exit 2
fi
if [[ ! "${ROS_DOMAIN_ID:-}" =~ ^[0-9]{1,3}$ ]] || ((10#$ROS_DOMAIN_ID > 232)); then
  echo 'Set ROS_DOMAIN_ID explicitly to the domain assigned to this vehicle (0..232).' >&2; exit 2
fi
# Keep the lock for the full launched process lifetime.
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/ican-dry-bringup-${UID}.lock"
flock -n 9 || { echo 'Another team bringup holds the lock.' >&2; exit 2; }
python3 - "$TASK_MAP" "$TASK_NAV" "$TASK_CONFIG" "$TASK_MODEL" <<'PY'
from pathlib import Path
import sys
import time
import rclpy
from ament_index_python.packages import get_package_share_directory
from land_clearance_real.configuration import load_config
from land_clearance_real.dry_bringup import load_navigation

map_path, nav_path, config_dir, model_path = sys.argv[1:]
share = Path(get_package_share_directory('land_clearance_real'))
for package in ('ican_bringup', 'nav2_map_server', 'nav2_amcl', 'nav2_controller',
                'nav2_planner', 'nav2_behaviors', 'nav2_bt_navigator', 'nav2_lifecycle_manager'):
    get_package_share_directory(package)
for name, value in [('map', map_path), ('nav_params', nav_path), ('config_dir', config_dir)]:
    if not Path(value).is_absolute():
        raise SystemExit(name + ' must be an absolute path')
load_navigation(nav_path, map_path, share/'behavior_trees/navigate_dry.xml')
config, _ = load_config(config_dir)
if model_path and (not Path(model_path).is_absolute() or not Path(model_path).is_file()):
    raise SystemExit('Explicit model path is missing or not absolute')
rclpy.init()
node = rclpy.create_node('team_dry_preflight')
try:
    deadline = time.monotonic()+3.
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.1)
    other = [name for name, ns in node.get_node_names_and_namespaces()
             if name != node.get_name() and not name.startswith('_ros2cli')]
    if other or node.get_publishers_info_by_topic('/cmd_vel'):
        raise SystemExit('ROS graph is not idle; operator must stop previous stack: ' + repr(other))
finally:
    node.destroy_node()
    rclpy.shutdown()
print('Preflight passed. calibrated=' + str(config['calibrated']))
print('Wait for localization and manual /mission/start; no physical execution backend.')
PY
if [[ "$TASK_CHECK" == 1 ]]; then exit 0; fi
ros2 launch land_clearance_real dry_match.launch.py \
  "map:=$TASK_MAP" "nav_params:=$TASK_NAV" "config_dir:=$TASK_CONFIG" "model_path:=$TASK_MODEL"
