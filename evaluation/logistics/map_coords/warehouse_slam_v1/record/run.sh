#!/usr/bin/env bash
# warehouse_slam_v1 센서 기록 (D). 예: bash run.sh preflight | bash run.sh record --label rec1 [--domain-id 90]
set -eo pipefail
D="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$D/../../../../.." && pwd)"   # record → warehouse_slam_v1 → map_coords → logistics → evaluation → repo
set +u
source /opt/ros/jazzy/setup.bash
source "$REPO/robot_ws/install/setup.bash"      # controller_recovery(robot_server_package)
cd "$REPO"
exec python3 "$D/wh_rec.py" "$@"
