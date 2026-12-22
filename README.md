# YardBot ROS 2 Jetson — 院子自主建图、Nav2 巡逻避障与人脸比对打招呼系统

[![License](https://img.shields.io/badge/License-Apache--2.0-blue.svg)](LICENSE)
[![YardBot CI](https://github.com/ybz21/yardbot-ros2-jetson/actions/workflows/ci.yml/badge.svg)](https://github.com/ybz21/yardbot-ros2-jetson/actions/workflows/ci.yml)
![ROS 2 Foxy](https://img.shields.io/badge/ROS%202-Foxy-22314E?logo=ros&logoColor=white)
![FastAPI + React 18](https://img.shields.io/badge/Stack-FastAPI%20%2B%20React%2018-009688)
![YuNet + SFace ONNX](https://img.shields.io/badge/Face%20AI-YuNet%20%2B%20SFace%20ONNX-FF6F00)

面向 **NVIDIA Jetson Xavier NX / Orin（Ubuntu 20.04 + ROS 2 Foxy）** 的完整移动机器人自主建图、Nav2 避障导航、本地人脸识别打招呼与 **Web HTTP/WebSocket 控制台** 开源项目，支持 **仿真模式（Gazebo Classic 11）** 与 **物理世界（真机传感器）** 一键切换。

---

## 核心功能

1. **Web 实时控制台（`src/yardbot_web` · FastAPI + React 18）**
   - **环境切换 & 传感器探测**：一键切换「仿真模式（Gazebo）」与「物理世界（真机）」，实时探测 2D 激光雷达（`/scan` 与 USB 串口）、前置 RGB 相机（`/dev/video*` 与图像流）、底盘里程计（`/odom` 与 CAN/串口）、IMU 及 Nav2 服务就绪状态，并实时显示 Jetson 内存/温度/负载。
   - **MJPEG 连续视频流 & WebSocket 实时推送（v2.1+）**：前置相机与 Gazebo 3D 视窗支持低延迟 **MJPEG 连续流**；通过 **WebSocket（`/api/v1/ws/state`）** 实时推送机器人位姿、激光扫描、任务栈与事件流（断线自动重连并无缝降级 HTTP 轮询）。
   - **1. 建图（SLAM）与地图管理（v2.2+）**：一键启停 `slam_toolbox` 建图、RViz2 风格实时地图与 `/scan` 激光射线画布、虚拟方向键 & `W/A/S/D` 键盘遥控；**仿真模式同屏显示 Gazebo 3D + RViz 2D + Camera，物理模式仅显示 RViz 2D + Camera**，每个视窗均支持「放大」与「新页独立全屏打开（`/#/view/{rviz|gazebo|camera}`）」；支持保存地图、**地图 ZIP 一键导出**（打包 `.pgm`/`.yaml`/`.png`）与多余地图清理删除。
   - **2. 导航（多算法热切换 · 划定路线 · 避障 · 定时巡逻）**：在地图画布上鼠标点击划定并持久化巡逻路线，支持直接一键巡逻自动拉起 Nav2；内置 **全局规划（NavFn A\* / NavFn Dijkstra）+ 局部避障（DWB / Regulated Pure Pursuit 纯追踪）** 实时下拉切换，兼容 **3D 体素避障配置（`nav2_params_3d_voxel.yaml`）**，自动绕过未建图障碍物与动态目标；支持按时段配置的**定时自动巡逻**。
   - **3. 录入人脸、离线 TTS 打招呼与抓拍留证相册（v2.1/v2.2）**：内置 OpenCV **YuNet（5 点关键点检测）+ SFace（128 维深度特征余弦比对）** ONNX 离线模型（支持自动降级至 Haar/HOG），支持上传照片或机器人相机实时抓拍录入并热更新至巡逻库；识别熟人自动触发**离线 TTS 语音打招呼**，识别陌生人自动触发 **Webhook 告警推送**并保存至**抓拍留证相册**供 Web 端回看与管理。
   - **4. 一键系统体检 & 硬件诊断（v2.1+）**：提供一键系统体检（检测 ROS 2 环境、CycloneDDS、磁盘/内存、串口/摄像头权限、ONNX 模型、离线 TTS 与外设连接状态）及热插拔设备差异对比，支持生成 AI 诊断提示词包。

2. **ROS 2 院子巡逻功能包（`src/courtyard_patrol_bot`）**
   - `courtyard_mapping.world` / `courtyard_patrol.world`：12m×10m 室外院子场景（围墙、房屋、南门柱、中央花坛、4 棵院树、2 处未建图障碍物、熟人与陌生人立牌）。
   - `yard_bot.urdf`：差速底盘 + 360° 2D 激光雷达（10 Hz / 360 线 / 0.15–12.0 m）+ 前置 RGB 相机（640×480）。
   - `nav2_params.yaml` / `nav2_params_3d_voxel.yaml`：提供标准 2D 激光导航参数与支持深度相机/3D 点云体素层的室外立体避障参数模板。
   - `yard_mapper_driver` / `yard_patrol` / `face_greeter`：自动建图驱动、Nav2 A\* + DWB 巡逻避障节点、本地人脸比对打招呼节点。

3. **室内四房间 SLAM 仿真与运维脚本（`src/lidar_slam_sim`、`src/tools`、`scripts`）**
   - `src/lidar_slam_sim`：12m×10m 室内四房间闭环 SLAM 仿真功能包。
   - `src/tools/jetson_monitor_hud.py`：基于 `tegrastats` + `ps` 的轻量级 Tkinter 实时监控面板（6 核 CPU 频率/占比、RAM/Swap、GPU/EMC、温度、整板功耗、60s 趋势曲线与 ROS 2 进程明细）。
   - `scripts/setup_hardware_permissions.sh` & `scripts/factory_reset.sh`：一键配置 Jetson 硬件权限与 udev 固定设备别名，以及出货前隐私清理与一键恢复出厂设置脚本。

---

## 效果展示

### 1. 前置相机抓拍：识别熟人「老王」并主动打招呼
![熟人识别打招呼抓拍](docs/images/greeted_laowang.png)

### 2. Gazebo 院子 + RViz2 绕障闭环 + Jetson 实时资源监控总览
![院子巡逻与监控总览](docs/images/courtyard_patrol_final.png)

### 3. 高清带标尺 SLAM 建图特写 & 导航避障学习全景图
![SLAM 建图特写](docs/images/slam_map_closeup.png)
![ROS 2 导航与避障全景图](docs/design/nav_avoidance_roadmap.png)

---

## 仓库目录结构

```text
yardbot-ros2-jetson/
├── .github/
│   └── workflows/
│       └── ci.yml                     # GitHub Actions 自动测试、配置校验与前端构建流水线
├── README.md                          # 项目说明文档
├── LICENSE                            # Apache-2.0 开源协议
├── .gitignore
├── start.sh                           # 一键编译与启停 Web 控制台脚本（自动启用 CycloneDDS）
├── models/                            # 本地离线深度学习人脸 ONNX 模型
│   ├── face_detection_yunet_2023mar.onnx   # YuNet 5 点关键点人脸检测模型
│   └── face_recognition_sface_2021dec.onnx # SFace 128 维深度特征识别模型
├── scripts/                           # 真机运维与出货交付脚本
│   ├── install_autostart.sh           # 一键安装并启用 systemd 开机自启服务（支持冷重启自恢复）
│   ├── yardbot-web.service.template   # systemd 服务单元模板
│   ├── setup_hardware_permissions.sh  # 一键修复串口/摄像头/CAN 权限与 udev 固定别名
│   └── factory_reset.sh               # 出货前一键重置与隐私数据/Wi-Fi 清理脚本
├── src/                               # 核心源码
│   ├── courtyard_patrol_bot/          # ROS 2 院子建图 + Nav2 巡逻避障 + 人脸比对功能包
│   │   ├── config/                    # slam_params.yaml, nav2_params.yaml, nav2_params_3d_voxel.yaml
│   │   ├── courtyard_patrol_bot/      # yard_mapper_driver.py, yard_patrol.py, face_greeter.py
│   │   ├── known_faces/               # 默认熟人人脸底库
│   │   ├── launch/                    # yard_mapping.launch.py, yard_patrol.launch.py
│   │   ├── materials/                 # Gazebo 人物贴图与材质脚本
│   │   ├── rviz/                      # patrol_view.rviz
│   │   ├── urdf/                      # yard_bot.urdf (LiDAR + RGB Camera + DiffDrive)
│   │   └── worlds/                    # courtyard_mapping.world, courtyard_patrol.world
│   ├── lidar_slam_sim/                # ROS 2 室内四房间 SLAM 仿真功能包
│   ├── yardbot_web/                   # 单端口 Web 控制系统 (FastAPI 后端 /api/v1/* + React/Vite 前端 /#/)
│   │   ├── server.py                  # FastAPI + Uvicorn + WS/MJPEG + ROS 2 桥接 + 静态托管
│   │   ├── requirements.txt           # fastapi / uvicorn 依赖清单
│   │   └── frontend/                  # React 18 + Vite 源码 (src/pages/*) 与预编译静态产物 (dist/)
│   ├── hardware_drivers/              # 真实硬件接入三件套与设备嗅探器
│   │   ├── hardware_sniffer.py        # 自动嗅探 USB 摄像头 / 雷达串口 / CAN与UART 底盘
│   │   ├── camera_driver.py           # 1. 真实摄像头驱动 (/dev/video* -> /camera/image_raw)
│   │   ├── lidar_driver.py            # 2. 真实 2D 激光雷达驱动 (RPLIDAR/YDLIDAR -> /scan)
│   │   └── chassis_driver.py          # 3. 真实车身底盘驱动 (/cmd_vel <-> /odom + TF)
│   └── tools/
│       └── jetson_monitor_hud.py      # Jetson Xavier NX 实时资源监控 HUD
├── tests/                             # Python 单元测试（Web 后端、硬件驱动、UI 契约）
├── maps/                              # 已建好的标准先验地图 (.pgm / .yaml / .png)
│   ├── courtyard_map.pgm / .yaml / .png
│   └── slam_map.pgm / .yaml / .png
├── docs/                              # 文档中心（按小白/接线/二次开发清晰归类，详见 docs/README.md）
│   ├── README.md                      # 📚 文档总导航（按角色分流）
│   ├── guides/                        # 📖 核心指南（01~04 按顺序阅读）
│   │   ├── 01-QUICKSTART-VIBE-CODER.md # 零基础 & Vibe Coder 极速上手 + AI 提示词模板
│   │   ├── 02-HARDWARE-INTEGRATION.md # 万能传感器探测与真机驱动集成指南
│   │   ├── 03-SIM-TO-REAL-BOM.md      # Sim-to-Real 硬件选型 BOM 与室外动态避障调参
│   │   └── 04-DEVELOPMENT-GUIDE.md    # 完整二次开发手册（架构、ROS 2/HTTP 契约、5 大扩展实战）
│   ├── design/                        # 🎨 原型与技术全景图
│   │   ├── prototype.html             # 单文件可交互 4 标签页 Web UI 产品原型
│   │   ├── nav_avoidance_roadmap.html # 导航避障全景图源码
│   │   └── nav_avoidance_roadmap.png  # 导航避障全景图高清渲染图
│   ├── benchmarks/                    # 📊 Jetson 实测资源消耗汇总 JSON
│   └── images/                        # 🖼️ 运行截图与建图特写
└── assets/                            # 测试人像素材
    └── faces/
```

---

## 快速部署（Jetson Xavier NX / Ubuntu 20.04 + ROS 2 Foxy）

### 1. 安装 ROS 2 Foxy、Gazebo、SLAM、Nav2 与离线 TTS 依赖
```bash
sudo apt-get update
sudo apt-get install -y \
  ros-foxy-ros-base ros-foxy-rviz2 ros-foxy-slam-toolbox \
  ros-foxy-gazebo-ros-pkgs ros-foxy-navigation2 ros-foxy-nav2-bringup \
  ros-foxy-robot-state-publisher ros-foxy-cv-bridge \
  ros-foxy-rmw-cyclonedds-cpp \
  python3-colcon-common-extensions python3-opencv python3-pil xvfb ffmpeg espeak-ng
```

### 2. 一键启动（自动编译 + 启动 Web 控制台）
```bash
git clone https://github.com/ybz21/yardbot-ros2-jetson.git ~/yardbot
cd ~/yardbot
chmod +x start.sh
./start.sh
# 浏览器打开 http://<JETSON_IP>:8080
# 停止服务：./start.sh --stop
```

> 强烈建议安装 `ros-foxy-rmw-cyclonedds-cpp`，`start.sh` 会自动启用 CycloneDDS 避免 FastDDS 共享内存锁问题。

### 3. 配置关机重启开机自启（systemd）
生产或出货部署建议安装为 `systemd` 常驻服务（`After=network-online.target`、`Restart=always`、`StartLimitIntervalSec=0`），确保断电/重启后自动拉起 Web 控制台：
```bash
sudo ./scripts/install_autostart.sh
# 或通过快捷参数安装：
./start.sh --install-autostart

# 验证自启状态与健康接口
systemctl is-enabled yardbot-web.service   # enabled
systemctl is-active yardbot-web.service    # active
curl http://127.0.0.1:8080/api/v1/health

# 卸载自启服务
sudo ./scripts/install_autostart.sh --uninstall
```

---

## 真机联调验收与出货前一键重置指南

### 1. 真机硬件权限与 udev 固定别名配置
接入真实激光雷达、USB 摄像头与 CAN/串口底盘前，先在 Jetson 上执行权限一键修复脚本（自动将当前用户加入 `dialout`/`video`/`i2c`/`gpio` 组并写入 udev 固定别名规则）：
```bash
sudo ./scripts/setup_hardware_permissions.sh
# 重新登录或重启生效
```

### 2. 真机联调验收清单
1. **一键系统体检**：打开 Web 控制台执行「系统体检（`/api/v1/system/checkup`）」，确认 ROS 2、CycloneDDS、YuNet+SFace ONNX 模型、磁盘空间与设备权限全部通过。
2. **外设嗅探与热插拔绑定**：进入「硬件接入（`/#/hardware`）」页，执行全总线探测与热插拔对比，一键应用配置并启动雷达/相机/底盘三件套驱动。
3. **建图与地图交付**：切换至「物理世界（真机）」模式，在「建图（`/#/mapping`）」页遥控绕院子一圈完成闭环建图，保存地图后可直接打包导出 ZIP 备份。
4. **导航避障与语音/告警验收**：在「导航（`/#/navigation`）」页划定巡逻路线并测试急停/绕障；测试离线 TTS 语音播报（`/api/v1/tts/test`）、陌生人 Webhook 告警与抓拍留证相册记录。

### 3. 出货前一键重置（隐私清理）
交付或出货前，使用 `scripts/factory_reset.sh` 一键清理运行日志、抓拍留证相册、自定义巡逻路线、告警 Webhook 配置、硬件绑定配置及测试人脸（恢复默认熟人库）：
```bash
# 常规清理（保留 Wi-Fi 凭据，避免远程 SSH 断连）
./scripts/factory_reset.sh

# 出货前彻底重置（额外清理 /etc/NetworkManager/system-connections/* 中的 Wi-Fi 凭据）
sudo ./scripts/factory_reset.sh --wipe-wifi
```

---

## 核心 HTTP / WebSocket API（FastAPI · 统一 `/api/v1/*` · 交互文档 `/docs`）

前端单端口由后端托管，统一使用 `/#/` Hash 路由（`/#/mapping`、`/#/navigation`、`/#/faces`、`/#/hardware`）：

| 接口 | 方法 / 协议 | 说明 |
| :--- | :---: | :--- |
| `/api/v1/health` / `/docs` | `GET` | 服务健康检查 / FastAPI Swagger 交互文档 |
| `/api/v1/state` | `GET` | 获取模式、任务栈、传感器、机器人位姿、`/scan`、`/plan` 与事件流 |
| `/api/v1/ws/state` | `WebSocket` | 实时状态流推送（低延迟同步位姿、雷达、告警与系统状态，前端断线自动回退轮询） |
| `/api/v1/system/checkup` | `GET` | 一键系统体检（ROS 2 / DDS / 权限 / 磁盘内存 / ONNX 模型 / TTS / 外设状态） |
| `/api/v1/tts/test` | `POST` | 离线 TTS 语音播报测试（`espeak-ng` / `espeak` / `spd-say`） |
| `/api/v1/alerts/config` | `GET/POST` | 查询与保存陌生人 Webhook 告警推送配置及定时自动巡逻计划 |
| `/api/v1/sensors` / `/api/v1/mode` | `GET/POST` | 实时探测仿真/物理传感器；切换 `{"mode": "sim"}` 或 `{"mode": "real"}` |
| `/api/v1/mapping/start` / `/api/v1/mapping/save` | `POST` | 启动 SLAM 建图 / 保存地图为 `.pgm/.yaml/.png` |
| `/api/v1/maps` / `/api/v1/maps/{name}.zip` / `/api/v1/maps/{name}` | `GET/DELETE` | 查询已建地图列表、预览 PNG、打包 ZIP 导出地图包与删除多余地图 |
| `/api/v1/nav/start` / `/api/v1/nav/algo` / `/api/v1/nav/patrol` / `/api/v1/nav/stop` | `POST` | 启动 Nav2 / 实时切换多导航算法（`A*`/`Dijkstra` + `DWB`/`RPP`）/ 按划定路线巡逻避障 / 急停 |
| `/api/v1/routes` / `/api/v1/routes/save` | `GET/POST` | 查询与持久化自定义巡逻路线航点 |
| `/api/v1/faces` / `/api/v1/faces/enroll` / `/api/v1/faces/{key}` | `GET/POST/DELETE` | 查询底库与深度引擎状态（YuNet+SFace）、上传或抓拍录入、删除熟人人脸（实时热更新） |
| `/api/v1/snapshots` / `/api/v1/snapshots/{filename}` | `GET/DELETE` | 抓拍留证相册列表查询、原图查看与删除清理（熟人/陌生人识别留证） |
| `/api/v1/hardware/sniff` / `/api/v1/hardware/diff/*` / `/api/v1/hardware/ai_prompt` | `GET/POST` | 万能全总线探测 / 热插拔对比 / 一键生成 Vibe Coder AI 诊断包 |
| `/api/v1/stream/camera` / `/api/v1/stream/gazebo` | `GET (MJPEG)` | 前置相机人脸标注 **MJPEG 连续流**与 Gazebo 3D **MJPEG 连续流**（兼容 `/snapshot.jpg` 单帧快照） |

---

## Jetson Xavier NX 实测资源消耗（`MODE_20W_6CORE`）

详细原始统计数据见 `docs/benchmarks/`：

| 运行场景 | 内存占用 (总 6833 MB) | Swap 增量 | CPU 温度 | 整板功耗 `VDD_IN` |
| :--- | :---: | :---: | :---: | :---: |
| Web 控制台常驻待机 (`yardbot-web.service`) | ~42 MB | 0 MB | 31°C | ~3.8 W |
| 完整 Gazebo + RViz2 + SLAM + 1440×900 录屏 | 2768 MB (峰值 2896 MB) | 0 MB | 35.8–37.5°C | 6.21 W (峰值 6.47 W) |
| 完整 Gazebo + RViz2 + Nav2 + 人脸比对 + 录屏 | 3138 MB (峰值 3315 MB) | 0 MB | 37.8–39.0°C | 6.23 W (峰值 6.51 W) |

---

## License

本项目采用 [Apache-2.0](LICENSE) 开源协议。
