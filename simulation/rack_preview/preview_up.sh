#!/usr/bin/env bash
# 9 x 9 m logistics warehouse rack layout Gazebo GUI preview (passive viewing only).
#
# Runs the repo's existing scripts/sim_sort_cell.launch.py with the warehouse rack world, in an isolated
# ROS_DOMAIN_ID / GZ_PARTITION. That brings up Gazebo GUI + UR5e/2F-85 (spawned by the repo launch,
# arm starts in the xacro initial_positions posture) + the controller spawners. The AMR is whatever the
# geometry builder embedded in the world SDF. No Nav2, RViz, pick or task flows are started.
#
# Usage:
#   simulation/rack_preview/preview_up.sh            # start (refuses if this preview is already up)
#   simulation/rack_preview/preview_up.sh --status   # show whether this preview is running
#   simulation/rack_preview/preview_up.sh --down     # stop ONLY the process group this script started
#   simulation/rack_preview/preview_up.sh --camera   # re-send the viewing camera pose to a running GUI
#
# Env overrides:
#   PREVIEW_WORLD     world SDF (default: <this dir>/worlds/sort_warehouse_racks.sdf)
#   Models are searched in <this dir>/models first, then simulation/models.
#   PREVIEW_CAM_POSE  "x y z roll pitch yaw" for the GUI user camera (m, rad)
#   PREVIEW_CAM_WAIT  seconds to wait for the GUI camera service (default 90)
set -euo pipefail

PREVIEW_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$PREVIEW_DIR/../.." && pwd)"
LAUNCH="$REPO/scripts/sim_sort_cell.launch.py"
WORLD="${PREVIEW_WORLD:-$PREVIEW_DIR/worlds/sort_warehouse_racks.sdf}"
# Logs/PID stay in the original _workspace run dir (gitignored) so this script and
# _workspace/compact_gazebo/preview_up.sh see the same running window/session.
RUN_DIR="$REPO/_workspace/compact_gazebo/run"
PID_FILE="$RUN_DIR/preview.pid"      # PID of the setsid'd launch = its process group id
TAG="eyetoarm_compact_preview_1207"

export ROS_DOMAIN_ID=74
export GZ_PARTITION="$TAG"
# Near top-down whole-room view (verified 2026-12-07 in the rack preview screenshots).
CAM_POSE="${PREVIEW_CAM_POSE:--2.65 0 8.5 0 1.55 0}"
CAM_WAIT="${PREVIEW_CAM_WAIT:-90}"

log() { printf '[preview_up] %s\n' "$*"; }

running_pgid() {
  # Prints the recorded PGID if that process still exists and is our launch; else nothing.
  [[ -f "$PID_FILE" ]] || return 0
  local pid; pid="$(cat "$PID_FILE" 2>/dev/null || true)"
  [[ "$pid" =~ ^[0-9]+$ ]] || return 0
  if kill -0 "$pid" 2>/dev/null && tr '\0' ' ' <"/proc/$pid/cmdline" 2>/dev/null | grep -q 'sim_sort_cell.launch.py'; then
    echo "$pid"
  fi
}

send_camera() {
  local x y z r p yw q
  read -r x y z r p yw <<<"$CAM_POSE"
  q="$(python3 -c 'import math,sys
r,p,y=map(float,sys.argv[1:4])
cr,sr=math.cos(r/2),math.sin(r/2);cp,sp=math.cos(p/2),math.sin(p/2);cy,sy=math.cos(y/2),math.sin(y/2)
print(f"x: {sr*cp*cy-cr*sp*sy:.6f}, y: {cr*sp*cy+sr*cp*sy:.6f}, z: {cr*cp*sy-sr*sp*cy:.6f}, w: {cr*cp*cy+sr*sp*sy:.6f}")' "$r" "$p" "$yw")"
  # Service is provided by the GUI's CameraTracking plugin (present in the default gz-sim 8 gui.config).
  gz service -s /gui/move_to/pose --reqtype gz.msgs.GUICamera --reptype gz.msgs.Boolean --timeout 2000 \
    --req "pose: {position: {x: $x, y: $y, z: $z}, orientation: {$q}}"
}

wait_and_set_camera() {
  local deadline=$((SECONDS + CAM_WAIT))
  while (( SECONDS < deadline )); do
    if gz service -l 2>/dev/null | grep -qx '/gui/move_to/pose'; then
      if send_camera >/dev/null 2>&1; then log "camera set to ($CAM_POSE)"; return 0; fi
    fi
    sleep 2
  done
  log "WARN: /gui/move_to/pose not available within ${CAM_WAIT}s; camera left at gui.config default (run --camera later)"
}

case "${1:-}" in
  --status)
    pg="$(running_pgid)"; [[ -n "$pg" ]] && log "running (pgid $pg)" || log "not running"; exit 0 ;;
  --down)
    pg="$(running_pgid)"
    if [[ -z "$pg" ]]; then log "not running"; rm -f "$PID_FILE"; exit 0; fi
    log "stopping process group $pg (SIGINT, then SIGTERM after 15 s)"
    kill -INT -- "-$pg" 2>/dev/null || true
    for _ in $(seq 15); do kill -0 "$pg" 2>/dev/null || break; sleep 1; done
    kill -0 "$pg" 2>/dev/null && kill -TERM -- "-$pg" 2>/dev/null || true
    rm -f "$PID_FILE"; exit 0 ;;
  --camera)
    send_camera; exit $? ;;
  "") ;;
  *) echo "usage: $0 [--status|--down|--camera]" >&2; exit 2 ;;
esac

# ---- start ----
[[ -f "$WORLD" ]]  || { log "ERROR: world not found: $WORLD"; exit 1; }
[[ -f "$LAUNCH" ]] || { log "ERROR: launch not found: $LAUNCH"; exit 1; }
[[ -f /opt/ros/jazzy/setup.bash ]] || { log "ERROR: /opt/ros/jazzy not installed"; exit 1; }
[[ -f "$REPO/robot_ws/install/setup.bash" ]] || { log "ERROR: robot_ws not built ($REPO/robot_ws/install)"; exit 1; }

pg="$(running_pgid)"
if [[ -n "$pg" ]]; then
  log "already running (pgid $pg, $PID_FILE). Use --down first. Not starting a second copy."; exit 0
fi
# Second guard: anything already serving this GZ_PARTITION (e.g. started by hand) — refuse, don't kill.
set +u; source /opt/ros/jazzy/setup.bash; source "$REPO/robot_ws/install/setup.bash"; set -u
if timeout 5 gz service -l 2>/dev/null | grep -q '^/world/'; then
  log "a Gazebo server is already active in GZ_PARTITION=$GZ_PARTITION; refusing to start (not killing it)."; exit 1
fi

# Preview-local models first, repo models are appended by the launch itself.
if [[ -d "$PREVIEW_DIR/models" ]]; then
  export GZ_SIM_RESOURCE_PATH="$PREVIEW_DIR/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
fi
export GZ_SIM_RESOURCE_PATH="${GZ_SIM_RESOURCE_PATH:+$GZ_SIM_RESOURCE_PATH:}$REPO/simulation/models"

mkdir -p "$RUN_DIR"
STAMP="$(date +%Y%m%d_%H%M%S)"
LOG="$RUN_DIR/launch_$STAMP.log"
{
  echo "# $STAMP ROS_DOMAIN_ID=$ROS_DOMAIN_ID GZ_PARTITION=$GZ_PARTITION"
  echo "# world=$WORLD"
  echo "# GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH"
} >"$LOG"

# setsid: own process group, so --down can stop exactly this tree and nothing else.
setsid ros2 launch "$LAUNCH" world:="$WORLD" gui:=true >>"$LOG" 2>&1 < /dev/null &
LPID=$!
echo "$LPID" >"$PID_FILE"
ln -sfn "$(basename "$LOG")" "$RUN_DIR/latest.log"
log "started pgid $LPID, log $LOG"

wait_and_set_camera
log "preview up. Stop with: $0 --down"
