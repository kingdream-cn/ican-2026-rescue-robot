#!/usr/bin/env bash
set -eo pipefail
TASK_SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec bash "$TASK_SCRIPT_DIR/../src/land_clearance_real/scripts/bringup_match.sh" "$@"
