#!/usr/bin/env bash
# YardBot Jetson 硬件权限一键修复与 udev 固定别名配置脚本
# 用法:
#   sudo ./scripts/setup_hardware_permissions.sh
set -euo pipefail

if [ "${EUID:-$(id -u)}" -ne 0 ]; then
  echo "❌ 请使用 root 权限运行本脚本："
  echo "   sudo $0"
  exit 1
fi

# 1. 确定需要授权的目标用户（优先 $SUDO_USER，其次 jetson，最后当前用户）
TARGET_USERS=()
if [ -n "${SUDO_USER:-}" ] && [ "${SUDO_USER}" != "root" ] && id -u "${SUDO_USER}" >/dev/null 2>&1; then
  TARGET_USERS+=("${SUDO_USER}")
fi
if id -u jetson >/dev/null 2>&1; then
  if [ "${#TARGET_USERS[@]}" -eq 0 ] || [ "${TARGET_USERS[0]}" != "jetson" ]; then
    TARGET_USERS+=("jetson")
  fi
fi
if [ "${#TARGET_USERS[@]}" -eq 0 ]; then
  CURRENT_USER="$(whoami)"
  TARGET_USERS+=("${CURRENT_USER}")
fi

echo "============================================================"
echo "  YardBot Jetson 硬件权限与 udev 规则一键配置"
echo "============================================================"

# 2. 将目标用户加入硬件访问用户组（存在的组才加，容错不报错）
GROUPS_TO_ADD=(dialout video i2c gpio)
for user in "${TARGET_USERS[@]}"; do
  echo "[1/3] 正在为用户 '${user}' 配置硬件用户组权限..."
  for grp in "${GROUPS_TO_ADD[@]}"; do
    if getent group "${grp}" >/dev/null 2>&1; then
      if usermod -aG "${grp}" "${user}" 2>/dev/null; then
        echo "  ✔ 已将 '${user}' 加入用户组: ${grp}"
      else
        echo "  ⚠ 加入用户组 ${grp} 失败，已跳过"
      fi
    else
      echo "  - 系统不存在用户组 ${grp}，已自动跳过"
    fi
  done
done

# 3. 写入 udev 规则，赋予 0666 权限并绑定常见串口芯片固定别名
UDEV_RULE_FILE="/etc/udev/rules.d/99-yardbot-sensors.rules"
echo "[2/3] 正在写入 udev 规则文件: ${UDEV_RULE_FILE}"

mkdir -p /etc/udev/rules.d
cat <<'EOF' > "${UDEV_RULE_FILE}"
# YardBot Jetson 机器人传感器与串口固定别名规则
# 由 scripts/setup_hardware_permissions.sh 自动生成

# 1. CP2102 (思岚 RPLIDAR / YDLIDAR 等常见激光雷达) -> /dev/rplidar
SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", MODE="0666", GROUP="dialout", SYMLINK+="rplidar"

# 2. CH340 / CH9102 常见 USB 转串口芯片
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", MODE="0666", GROUP="dialout"
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d4", MODE="0666", GROUP="dialout"

# 3. STM32 虚拟串口 (VCP) / Arduino 底盘控制器 -> /dev/yardbot_chassis
SUBSYSTEM=="tty", ATTRS{idVendor}=="0483", ATTRS{idProduct}=="5740", MODE="0666", GROUP="dialout", SYMLINK+="yardbot_chassis"
SUBSYSTEM=="tty", ATTRS{idVendor}=="2341", MODE="0666", GROUP="dialout", SYMLINK+="yardbot_chassis"

# 4. Jetson 板载高速 UART 串口 (ttyTHS0 / ttyTHS1 等)
KERNEL=="ttyTHS*", MODE="0666", GROUP="dialout"
EOF
chmod 644 "${UDEV_RULE_FILE}"
echo "  ✔ udev 规则写入完成"

# 4. 重载 udev 规则并触发设备事件
echo "[3/3] 正在重载 udev 规则并触发设备识别..."
if command -v udevadm >/dev/null 2>&1; then
  udevadm control --reload-rules && udevadm trigger
  echo "  ✔ udev 规则已生效"
else
  echo "  ⚠ 未检测到 udevadm 命令，请重启设备后生效"
fi

echo ""
echo "============================================================"
echo "  ✅ YardBot 硬件权限与 udev 规则配置完成！"
echo "============================================================"
echo "已配置的固定设备别名："
echo "  • CP2102 激光雷达 (10c4:ea60)      -> /dev/rplidar"
echo "  • STM32/Arduino 底盘 (0483:5740/2341:*) -> /dev/yardbot_chassis"
echo "  • CH340/CH9102 及 ttyTHS* 板载串口 -> 已放开 0666 读写权限"
echo ""
echo "提示："
echo "  1. 请重新插拔一次 USB 雷达/底盘线，以便立刻生成 /dev/rplidar 等软链接。"
echo "  2. 新加入的用户组权限将在「重新登录」或「重启 Jetson (sudo reboot)」后完全生效。"
