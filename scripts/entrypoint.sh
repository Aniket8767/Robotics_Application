#!/usr/bin/env bash
# Container entrypoint: start Mosquitto + web dashboard, then the ROS 2 launch.
# Ctrl+C / `docker stop` (SIGINT or SIGTERM) is forwarded so every child
# process stops cleanly. tini (PID 1) reaps any leftover zombies.
set -uo pipefail

# ROS setup scripts read unset variables, so relax `set -u` while sourcing them.
set +u
source "/opt/ros/${ROS_DISTRO}/setup.bash"
source /app/install/setup.bash
set -u

MOSQ_PID=""; WEB_PID=""; LAUNCH_PID=""

stop_children() {
  local sig="$1"
  echo "[entrypoint] ${sig} received - stopping ROS 2 nodes, web UI and MQTT broker ..."
  if [[ -n "$LAUNCH_PID" ]] && kill -0 "$LAUNCH_PID" 2>/dev/null; then
    kill -INT "$LAUNCH_PID" 2>/dev/null
    # ros2 launch escalates to SIGTERM/SIGKILL itself if a node hangs.
    wait "$LAUNCH_PID" 2>/dev/null
  fi
  [[ -n "$WEB_PID" ]] && kill -TERM "$WEB_PID" 2>/dev/null
  [[ -n "$MOSQ_PID" ]] && kill -TERM "$MOSQ_PID" 2>/dev/null
  wait 2>/dev/null
  echo "[entrypoint] clean shutdown complete"
}
trap 'stop_children SIGINT;  exit 130' INT
trap 'stop_children SIGTERM; exit 143' TERM

# 1. MQTT broker
mosquitto -c /app/install/robotics_app/share/robotics_app/config/mosquitto.conf &
MOSQ_PID=$!
for _ in $(seq 1 50); do
  (exec 3<>/dev/tcp/127.0.0.1/1883) 2>/dev/null && break
  sleep 0.1
done
echo "[entrypoint] Mosquitto running (MQTT :1883, WebSockets :9001)"

# 2. Optional web dashboard (bonus) on :8080
if [[ "${WEB_UI:-true}" == "true" ]]; then
  # no-store: the browser always loads the current page (python3 -m http.server sends no cache header)
  python3 /app/web_server.py 8080 /app/install/robotics_app/share/robotics_app/web >/dev/null 2>&1 &
  WEB_PID=$!
  echo "[entrypoint] Dashboard: http://localhost:8080"
fi

# 3. ROS 2 application (robot simulation + 3 nodes)
rm -f /tmp/pick_place_exit_code
# A non-interactive bash starts background jobs with SIGINT *ignored*, and
# `ros2 launch` only shuts down cleanly on SIGINT. `trap - INT` in the subshell
# restores the default before exec, so the forwarded Ctrl+C reaches launch.
( trap - INT; exec ros2 launch robotics_app robotics.launch.py "$@" ) &
LAUNCH_PID=$!
wait "$LAUNCH_PID"
STATUS=$?
# The launch file records pick_place_node's exit code; a failed demo must fail the container.
if [[ -s /tmp/pick_place_exit_code ]]; then
  PP_STATUS=$(cat /tmp/pick_place_exit_code)
  [[ "$PP_STATUS" != "0" ]] && STATUS="$PP_STATUS"
fi

# Launch ended by itself (demo finished): stop the helpers too.
[[ -n "$WEB_PID" ]] && kill -TERM "$WEB_PID" 2>/dev/null
kill -TERM "$MOSQ_PID" 2>/dev/null
wait 2>/dev/null
echo "[entrypoint] finished (exit code ${STATUS})"
exit "$STATUS"
