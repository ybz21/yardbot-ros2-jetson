#!/usr/bin/env bash
# YardBot ROS 2 Jetson — Install / Uninstall systemd auto-start service
# Usage:
#   sudo ./scripts/install_autostart.sh
#   sudo ./scripts/install_autostart.sh --user jetson --port 8080 --ws /home/jetson/ros2_slam_ws
#   sudo ./scripts/install_autostart.sh --uninstall
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
TEMPLATE="$SCRIPT_DIR/yardbot-web.service.template"
SERVICE_NAME="yardbot-web.service"
SERVICE_PATH="/etc/systemd/system/${SERVICE_NAME}"

RUN_USER="${SUDO_USER:-$(whoami)}"
PORT="${PORT:-8080}"
WS_DIR=""
WEB_DIR=""
UNINSTALL=0

while [ $# -gt 0 ]; do
  case "$1" in
    --user) RUN_USER="$2"; shift 2 ;;
    --port) PORT="$2"; shift 2 ;;
    --ws) WS_DIR="$2"; shift 2 ;;
    --web-dir) WEB_DIR="$2"; shift 2 ;;
    --uninstall) UNINSTALL=1; shift ;;
    -h|--help)
      sed -n '2,6p' "$0"
      exit 0
      ;;
    *)
      echo "[ERROR] Unknown argument: $1" >&2
      exit 1
      ;;
  esac
done

if [ "$(id -u)" -ne 0 ]; then
  echo "[ERROR] Please run with sudo: sudo $0 $*" >&2
  exit 1
fi

if [ "$UNINSTALL" -eq 1 ]; then
  echo "[YardBot] Disabling and removing ${SERVICE_NAME}..."
  systemctl disable --now "$SERVICE_NAME" 2>/dev/null || true
  rm -f "$SERVICE_PATH"
  systemctl daemon-reload
  echo "[YardBot] Uninstalled ${SERVICE_NAME}."
  exit 0
fi

USER_HOME="$(getent passwd "$RUN_USER" | cut -d: -f6)"
if [ -z "$USER_HOME" ]; then
  echo "[ERROR] User not found: $RUN_USER" >&2
  exit 1
fi

WS_DIR="${WS_DIR:-${USER_HOME}/ros2_slam_ws}"
if [ -z "$WEB_DIR" ]; then
  if [ -f "${WS_DIR}/yardbot_web/server.py" ]; then
    WEB_DIR="${WS_DIR}/yardbot_web"
  else
    WEB_DIR="${REPO_DIR}/src/yardbot_web"
  fi
fi

if [ ! -f "${WEB_DIR}/server.py" ]; then
  echo "[ERROR] server.py not found at ${WEB_DIR}/server.py" >&2
  exit 1
fi

echo "[YardBot] Installing ${SERVICE_NAME}..."
echo "  User     : ${RUN_USER}"
echo "  Port     : ${PORT}"
echo "  WS_DIR   : ${WS_DIR}"
echo "  WEB_DIR  : ${WEB_DIR}"

sed \
  -e "s|__USER__|${RUN_USER}|g" \
  -e "s|__PORT__|${PORT}|g" \
  -e "s|__WS_DIR__|${WS_DIR}|g" \
  -e "s|__WEB_DIR__|${WEB_DIR}|g" \
  "$TEMPLATE" > "$SERVICE_PATH"

chmod 644 "$SERVICE_PATH"
systemctl daemon-reload
systemctl enable --now "$SERVICE_NAME"

echo "[YardBot] Waiting for health check on http://127.0.0.1:${PORT}/api/v1/health ..."
for _ in $(seq 1 15); do
  if curl -fsS "http://127.0.0.1:${PORT}/api/v1/health" >/dev/null 2>&1; then
    echo "[YardBot] OK — ${SERVICE_NAME} is enabled & active!"
    curl -fsS "http://127.0.0.1:${PORT}/api/v1/health"
    echo ""
    exit 0
  fi
  sleep 1
done

echo "[WARN] Service installed & enabled, but health check did not respond within 15s."
systemctl status "$SERVICE_NAME" --no-pager || true
exit 1
