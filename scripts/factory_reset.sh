#!/usr/bin/env bash
# YardBot 出货前一键重置与隐私清理脚本
# 用法:
#   ./scripts/factory_reset.sh              # 清理日志/配置/测试人脸（保留 Wi-Fi，防止误断 SSH）
#   sudo ./scripts/factory_reset.sh --wipe-wifi  # 额外清理 NetworkManager Wi-Fi 凭据（出货前执行）
set -euo pipefail

WIPE_WIFI=false

for arg in "$@"; do
  case "$arg" in
    --wipe-wifi)
      WIPE_WIFI=true
      ;;
    -h|--help)
      echo "用法: $0 [--wipe-wifi]"
      echo "  默认模式   : 清理运行日志、抓拍缓存、巡逻路线、告警配置、硬件配置，恢复默认熟人库（仅保留老王）。"
      echo "  --wipe-wifi: 额外清理 /etc/NetworkManager/system-connections/* 中的 Wi-Fi 连接凭据（建议出货前显式执行）。"
      exit 0
      ;;
    *)
      echo "❌ 未知参数: $arg（使用 --help 查看用法）"
      exit 1
      ;;
  esac
done

# 解析目标用户的 HOME 与 ROS 2 工作空间目录
if [ -n "${YARDBOT_WS_DIR:-}" ]; then
  WS_DIR="${YARDBOT_WS_DIR}"
elif [ -n "${YARDBOT_WS:-}" ]; then
  WS_DIR="${YARDBOT_WS}"
else
  if [ -n "${SUDO_USER:-}" ] && [ "${SUDO_USER}" != "root" ]; then
    TARGET_HOME="$(getent passwd "${SUDO_USER}" | cut -d: -f6 || echo "$HOME")"
  else
    TARGET_HOME="${HOME}"
  fi
  WS_DIR="${TARGET_HOME}/ros2_slam_ws"
fi

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
FACES_DIR="${WS_DIR}/known_faces"

echo "============================================================"
echo "  YardBot 出货前一键重置与隐私清理"
echo "  工作空间: ${WS_DIR}"
echo "============================================================"

# 1. 清理临时日志与抓拍图
echo "[1/5] 正在清理临时日志与仿真抓拍缓存..."
rm -f /tmp/yardbot_*.log /tmp/yardbot_gazebo.jpg 2>/dev/null || true
echo "  ✔ 已清理 /tmp/yardbot_*.log 与 /tmp/yardbot_gazebo.jpg"

# 2. 清理用户业务配置文件
echo "[2/5] 正在清理路线、告警与硬件配置文件..."
for cfg in \
  "${WS_DIR}/saved_routes.json" \
  "${WS_DIR}/alerts_config.json" \
  "${WS_DIR}/hardware_config.json"; do
  if [ -e "${cfg}" ]; then
    rm -f "${cfg}"
    echo "  ✔ 已删除 ${cfg}"
  else
    echo "  - 未发现 ${cfg}，无需清理"
  fi
done

# 3. 恢复默认熟人库（保留 laowang.png，清除额外测试人脸）
echo "[3/5] 正在重置熟人库（仅保留默认熟人 laowang.png）..."
mkdir -p "${FACES_DIR}"

# 如 laowang.png 缺失，尝试从已安装包或源码资源恢复
if [ ! -f "${FACES_DIR}/laowang.png" ]; then
  for candidate in \
    "${WS_DIR}/install/courtyard_patrol_bot/share/courtyard_patrol_bot/known_faces/laowang.png" \
    "${REPO_DIR}/src/courtyard_patrol_bot/known_faces/laowang.png" \
    "${REPO_DIR}/src/courtyard_patrol_bot/materials/textures/laowang.png"; do
    if [ -f "${candidate}" ]; then
      cp "${candidate}" "${FACES_DIR}/laowang.png"
      echo "  ✔ 已从 ${candidate} 恢复默认熟人图片 laowang.png"
      break
    fi
  done
fi

# 清除除 laowang.png 之外的所有测试人脸文件与旧元数据
find "${FACES_DIR}" -maxdepth 1 -mindepth 1 ! -name 'laowang.png' -exec rm -rf {} +

# 重建干净的 faces_meta.json
if [ -f "${FACES_DIR}/laowang.png" ]; then
  NOW_TS="$(date '+%Y-%m-%d %H:%M:%S')"
  cat <<EOF > "${FACES_DIR}/faces_meta.json"
{
  "laowang": {
    "key": "laowang",
    "name": "老王",
    "en_name": "LaoWang",
    "greeting": "你好，老王！欢迎回家！",
    "file": "laowang.png",
    "created_at": "${NOW_TS}"
  }
}
EOF
  echo "  ✔ 熟人库已重置完成（保留 laowang.png，已清除额外测试人脸）"
else
  echo "  ⚠ 熟人库已清空额外人脸，但未找到默认 laowang.png 模板文件"
fi

# 4. 可选清理 Wi-Fi 凭据（仅显式传入 --wipe-wifi 时执行）
echo "[4/5] 检查 Wi-Fi 凭据清理策略..."
if [ "${WIPE_WIFI}" = true ]; then
  NM_DIR="/etc/NetworkManager/system-connections"
  if [ -d "${NM_DIR}" ]; then
    if [ "${EUID:-$(id -u)}" -eq 0 ]; then
      rm -f "${NM_DIR}"/*
      echo "  ✔ 已清理 ${NM_DIR}/* 中的全部 Wi-Fi / 网络连接配置"
    elif command -v sudo >/dev/null 2>&1; then
      sudo rm -f "${NM_DIR}"/*
      echo "  ✔ 已通过 sudo 清理 ${NM_DIR}/* 中的全部 Wi-Fi / 网络连接配置"
    else
      echo "  ❌ 清理 ${NM_DIR}/* 需要 root 权限，请使用 sudo $0 --wipe-wifi 重新执行"
      exit 1
    fi
  else
    echo "  - 未检测到目录 ${NM_DIR}，已跳过 Wi-Fi 清理"
  fi
else
  echo "  ℹ 默认保留当前 Wi-Fi 配置（防止误断当前 SSH 连接）。"
  echo "    如需在最终出货装箱前抹除 Wi-Fi 密码，请显式执行："
  echo "    sudo ./scripts/factory_reset.sh --wipe-wifi"
fi

# 5. 尝试重启 yardbot-web.service（若存在）
echo "[5/5] 正在检查并重启 yardbot-web.service..."
if command -v systemctl >/dev/null 2>&1 && systemctl cat yardbot-web.service >/dev/null 2>&1; then
  if [ "${EUID:-$(id -u)}" -eq 0 ]; then
    systemctl restart yardbot-web.service && echo "  ✔ yardbot-web.service 已重启" || echo "  ⚠ yardbot-web.service 重启失败，请手动检查"
  elif command -v sudo >/dev/null 2>&1; then
    sudo systemctl restart yardbot-web.service && echo "  ✔ yardbot-web.service 已重启" || echo "  ⚠ yardbot-web.service 重启失败，请手动检查"
  else
    echo "  ⚠ 检测到 yardbot-web.service，但缺少 root/sudo 权限，请手动重启"
  fi
else
  echo "  - 未安装 yardbot-web.service，已跳过服务重启"
fi

echo ""
echo "============================================================"
echo "  ✅ YardBot 出货重置与隐私清理完成！"
echo "============================================================"
