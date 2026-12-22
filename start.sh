#!/usr/bin/env bash
# YardBot ROS 2 Jetson — One-Click Launcher (FastAPI + React Single-Port Console)
# Usage:
#   ./start.sh              # Build ROS 2 if needed & start FastAPI + React on port 8080
#   ./start.sh --build-ui           # Rebuild React (Vite) frontend dist/ before starting
#   ./start.sh --install-autostart  # Install & enable systemd auto-start on boot
#   PORT=9090 ./start.sh            # Start on custom port
#   ./start.sh --stop               # Stop Web Console and all background ROS 2 / Gazebo processes
set -e

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="${YARDBOT_WS:-$HOME/ros2_slam_ws}"
PORT="${PORT:-8080}"

if [ "${1:-}" = "--stop" ]; then
  echo "[YardBot] Stopping YardBot Web Console and ROS 2 simulation/navigation processes..."
  sudo systemctl stop yardbot-web.service 2>/dev/null || true
  pkill -f "yardbot_web/server.py" 2>/dev/null || true
  killall -9 gzserver gzclient rviz2 async_slam_toolbox_node map_server amcl \
    planner_server controller_server recoveries_server bt_navigator \
    lifecycle_manager robot_state_publisher yard_mapper_driver face_greeter \
    cat_wanderer waypoint_follower 2>/dev/null || true
  echo "[YardBot] Stopped."
  exit 0
fi

if [ "${1:-}" = "--install-autostart" ]; then
  shift
  exec sudo "$REPO_DIR/scripts/install_autostart.sh" "$@"
fi

if [ "${1:-}" = "--build-ui" ]; then
  echo "[YardBot] Building React + Vite frontend..."
  (cd "$REPO_DIR/src/yardbot_web/frontend" && npm install --no-audit --no-fund && npm run build)
fi

if [ ! -f /opt/ros/foxy/setup.bash ]; then
  echo "[ERROR] ROS 2 Foxy not found at /opt/ros/foxy/setup.bash"
  echo "Please install ROS 2 Foxy first (see README.md)."
  exit 1
fi

if dpkg -s ros-foxy-rmw-cyclonedds-cpp >/dev/null 2>&1; then
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  echo "[YardBot] Using RMW: rmw_cyclonedds_cpp (CycloneDDS)"
else
  echo "[YardBot] Tip: install ros-foxy-rmw-cyclonedds-cpp for best stability on ROS 2 Foxy."
fi

# Prepare ROS 2 workspace & sync packages if not already built
mkdir -p "$WS_DIR/src" "$WS_DIR/maps"
if [ ! -d "$WS_DIR/src/courtyard_patrol_bot" ]; then
  echo "[YardBot] Copying ROS 2 packages into $WS_DIR/src/ ..."
  cp -r "$REPO_DIR/src/courtyard_patrol_bot" "$REPO_DIR/src/lidar_slam_sim" "$WS_DIR/src/"
fi
if [ ! -f "$WS_DIR/maps/courtyard_map.yaml" ] && [ -f "$REPO_DIR/maps/courtyard_map.yaml" ]; then
  cp "$REPO_DIR/maps/courtyard_map."* "$WS_DIR/maps/"
fi

source /opt/ros/foxy/setup.bash
if [ ! -f "$WS_DIR/install/setup.bash" ]; then
  echo "[YardBot] Building ROS 2 workspace ($WS_DIR)..."
  (cd "$WS_DIR" && PYTHONNOUSERSITE=1 colcon build --packages-select courtyard_patrol_bot lidar_slam_sim)
fi
source "$WS_DIR/install/setup.bash"

LAN_IP="$(hostname -I 2>/dev/null | awk '{print $1}')"
echo "============================================================"
echo "  YardBot Console (FastAPI + React · Single Port ${PORT})"
echo "  Web UI   : http://127.0.0.1:${PORT}/#/"
[ -n "$LAN_IP" ] && echo "  LAN UI   : http://${LAN_IP}:${PORT}/#/"
echo "  API v1   : http://127.0.0.1:${PORT}/api/v1/health"
echo "  Swagger  : http://127.0.0.1:${PORT}/docs"
echo "  Press Ctrl+C to stop (or run: ./start.sh --stop)"
echo "============================================================"

export YARDBOT_PORT="$PORT"
exec python3 "$REPO_DIR/src/yardbot_web/server.py"
