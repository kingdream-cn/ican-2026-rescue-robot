#!/usr/bin/env bash
# Run on a Docker host. No host network, USB devices, or real robot are exposed.
set -euo pipefail
TASK_PACKAGE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TASK_IMAGE="${HUMBLE_CHECK_IMAGE:-ican-land-clearance-humble-check:local}"
TASK_RESULT_DIR="${1:-$(mktemp -d /tmp/ican-humble-check.XXXXXX)}"
mkdir -p "$TASK_RESULT_DIR"
TASK_RESULT_DIR="$(cd "$TASK_RESULT_DIR" && pwd)"
TASK_UID="$(id -u)"
TASK_GID="$(id -g)"
printf 'Validation results: %s\n' "$TASK_RESULT_DIR"

docker build --file "$TASK_PACKAGE_DIR/test/humble.Dockerfile" \
  --tag "$TASK_IMAGE" "$TASK_PACKAGE_DIR/test" \
  2>&1 | tee "$TASK_RESULT_DIR/image-build.log"
docker image inspect --format '{{.Id}}' "$TASK_IMAGE" > "$TASK_RESULT_DIR/image-id.txt"

docker run --rm -i --network none --cpus 2 --memory 2g \
  --env ROS_DOMAIN_ID=197 --env ROS_LOCALHOST_ONLY=1 \
  --env TASK_UID="$TASK_UID" --env TASK_GID="$TASK_GID" \
  --mount "type=bind,src=$TASK_PACKAGE_DIR,dst=/source/land_clearance_real,readonly" \
  --mount "type=bind,src=$TASK_RESULT_DIR,dst=/verification" \
  "$TASK_IMAGE" bash -s <<'HUMBLE' 2>&1 | tee "$TASK_RESULT_DIR/verification.log"
set -eo pipefail
trap 'chown -R "$TASK_UID:$TASK_GID" /verification' EXIT
source /opt/ros/humble/setup.bash
test "$ROS_DISTRO" = humble
python3 - <<'PY'
from pathlib import Path
import hashlib
import json
import os
import platform
import shutil
import sys
import cv2
import numpy
import onnxruntime

source = Path('/source/land_clearance_real')
target = Path('/verification/ws/src/land_clearance_real')
target.parent.mkdir(parents=True, exist_ok=True)
shutil.copytree(source, target, ignore=shutil.ignore_patterns(
    '__pycache__', '.pytest_cache', '*.egg-info'))
sources = {}
for p in sorted(target.rglob('*')):
    if p.is_file():
        sources[str(p.relative_to(target))] = hashlib.sha256(p.read_bytes()).hexdigest()
metadata = {'ros_distro': os.environ['ROS_DISTRO'], 'python': sys.version,
            'architecture': platform.machine(),
            'opencv': cv2.__version__, 'numpy': numpy.__version__,
            'onnxruntime': onnxruntime.__version__,
            'os_release': Path('/etc/os-release').read_text(), 'source_sha256': sources}
Path('/verification/environment.json').write_text(json.dumps(metadata, indent=2))
print('ROS', metadata['ros_distro'], 'Python', platform.python_version(),
      'architecture', metadata['architecture'], flush=True)
PY

cd /verification/ws
colcon --log-base /verification/log build --symlink-install \
  --base-paths src --build-base /verification/build --install-base /verification/install \
  --packages-select land_clearance_real
source /verification/install/setup.bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q -p no:cacheprovider src/land_clearance_real/test \
  --junitxml=/verification/pytest-results.xml
python3 - <<'PY'
import xml.etree.ElementTree as ET
suites = list(ET.parse('/verification/pytest-results.xml').getroot().iter('testsuite'))
assert suites and all(int(s.attrib.get(key, 0)) == 0 for s in suites
                      for key in ('errors', 'failures', 'skipped'))
print('PASS full Humble suite has zero failures and zero skips')
PY
# Reproduce the lightweight CI case without accidentally importing ROS via PYTHONPATH.
PYTHONPATH=src/land_clearance_real PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 - <<'PY'
import importlib.util
import pytest
assert importlib.util.find_spec('rclpy') is None
raise SystemExit(pytest.main(['-q', '-p', 'no:cacheprovider', 'src/land_clearance_real/test',
                             '--junitxml=/verification/no-ros-results.xml']))
PY
ros2 pkg executables land_clearance_real
ros2 launch land_clearance_real safety.launch.py --show-args
python3 src/land_clearance_real/test/ros_smoke.py
python3 src/land_clearance_real/test/ground_smoke.py
python3 - <<'PY'
import subprocess
result = subprocess.run(
    ['ros2', 'run', 'land_clearance_real', 'competition_node',
     '--ros-args', '-p', 'dry_run:=false'], capture_output=True, text=True, timeout=15)
assert result.returncode != 0 and 'Stage one has no validated live backend' in result.stderr, result.stderr
print('PASS live-mode interlock refuses startup')
PY
printf 'HUMBLE_VALIDATION_PASSED\n' > /verification/PASSED
HUMBLE
test -f "$TASK_RESULT_DIR/PASSED"
printf 'Humble validation passed. Results: %s\n' "$TASK_RESULT_DIR"
