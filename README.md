# YardBot ROS 2 Jetson — 院子自主建图、Nav2 巡逻避障与人脸比对打招呼系统

面向 **NVIDIA Jetson Xavier NX / Orin（Ubuntu 20.04 + ROS 2 Foxy）** 的完整移动机器人自主建图、Nav2 避障导航、本地人脸识别打招呼与 **Web HTTP 控制台** 项目，同时支持 **仿真模式（Gazebo Classic 11）** 与 **物理世界（真机传感器）** 一键切换。

---

## 核心功能一览

1. **Web HTTP 控制台（`yardbot_web`）**：
   - 顶部全局栏支持一键切换 **仿真模式（Gazebo）** / **物理世界（真机）**，实时探测传感器可用性（2D 激光雷达 `/scan` 与 USB 串口、前置 RGB 相机 `/dev/video*` 与图像流、底盘里程计 `/odom` 与 CAN/串口、IMU 及 Nav2 服务状态）并展示 Jetson RAM/温度/负载。
   - **Tab 1 · 建图（SLAM）**：一键启停 `slam_toolbox` 建图、实时地图与 `/scan` 激光点云画布、虚拟方向键手动遥控（`/cmd_vel`）或自动巡航建图、一键保存标准 `.pgm/.yaml` 地图库。
   - **Tab 2 · 导航（划定路线 · 避障 · 打招呼）**：在院子地图画布上**鼠标点击划定任意巡逻路线**（支持一键载入推荐路线/撤销/清空/循环巡逻），调用 Nav2（AMCL + Costmap2D + NavFn A\* + DWB）实现实时绕障，右侧同步展示前置相机人脸检测/相似度/问候横幅画面与事件日志。
   - **Tab 3 · 录入人脸（熟人库）**：支持**上传人像照片**或**从机器人前置相机实时抓拍**录入熟人姓名与自定义问候语，后端自动执行 OpenCV 人脸检测裁剪并热更新至实时比对库。

2. **ROS 2 院子巡逻功能包（`courtyard_patrol_bot`）**：
   - `courtyard_mapping.world` & `courtyard_patrol.world`：12m×10m 室外院子场景（砖墙、北侧房屋、南门柱、中央花坛、4 棵院树、长椅/花槽、2 处未建图障碍物及熟人/陌生人立牌）。
   - `yard_bot.urdf`：差速底盘 + 360° 2D 激光雷达（10 Hz / 360 线 / 0.15–12.0 m）+ 前置 RGB 相机（640×480）。
   - `yard_mapper_driver` / `yard_patrol` / `face_greeter`：完整建图驱动、Nav2 A\* + DWB 双 Action 巡逻节点、OpenCV Haar + CLAHE/HOG/YCrCb-HSV 多特征本地人脸比对打招呼节点。

3. **室内四房间 SLAM 仿真与资源监控工具**：
   - `lidar_slam_sim`：12m×10m 四房间闭环 SLAM 仿真功能包。
   - `jetson_monitor_hud.py`：基于 `tegrastats` + `ps` 的轻量级 Tkinter 实时监控面板（6 核 CPU 频率/占比、RAM/Swap、GPU/EMC、温度、整板功耗、60s 趋势曲线与 ROS 2 进程明细）。
   - `nav_avoidance_roadmap.html` / `nav_avoidance_roadmap.png`：ROS 2 导航与避障全景技术栈与学习路线图。

---

## 效果展示

### 1. 前置相机抓拍：识别熟人「老王」并主动打招呼
![熟人识别打招呼抓拍](greeted_laowang.png)

### 2. Gazebo 院子 + RViz2 绕障闭环 + Jetson 实时资源监控总览
![院子巡逻与监控总览](courtyard_patrol_final.png)

### 3. 高清带标尺 SLAM 建图特写 & 导航避障学习全景图
![SLAM 建图特写](slam_map_closeup.png)
![ROS 2 导航与避障全景图](nav_avoidance_roadmap.png)

---

## 目录结构

```text
.
├── courtyard_patrol_bot/        # ROS 2 院子建图 + Nav2 巡逻避障 + 人脸比对功能包
│   ├── config/                  # slam_params.yaml, nav2_params.yaml
│   ├── courtyard_patrol_bot/    # yard_mapper_driver.py, yard_patrol.py, face_greeter.py
│   ├── known_faces/             # 默认熟人人脸底库
│   ├── launch/                  # yard_mapping.launch.py, yard_patrol.launch.py
│   ├── materials/               # Gazebo 人物贴图与材质脚本
│   ├── rviz/                    # patrol_view.rviz
│   ├── urdf/                    # yard_bot.urdf (LiDAR + RGB Camera + DiffDrive)
│   └── worlds/                  # courtyard_mapping.world, courtyard_patrol.world
├── lidar_slam_sim/              # ROS 2 室内四房间 SLAM 仿真功能包
├── yardbot_web/                 # Web HTTP 控制系统 (Python3 + ROS 2 桥接 + SPA 前端)
│   ├── server.py
│   └── static/                  # index.html, style.css, app.js
├── jetson_monitor_hud.py        # Jetson Xavier NX 实时资源监控 HUD (tegrastats)
├── nav_avoidance_roadmap.html   # ROS 2 导航避障全景图源码
├── courtyard_map.yaml / .pgm    # 已建好的院子先验地图 (239x199 @ 0.05m/px)
└── slam_map.yaml / .pgm         # 室内四房间 SLAM 地图
```

---

## 快速部署（Jetson Xavier NX / Ubuntu 20.04 + ROS 2 Foxy）

### 1. 安装 ROS 2 Foxy、Gazebo、SLAM 与 Nav2 依赖
```bash
sudo apt-get update
sudo apt-get install -y \
  ros-foxy-ros-base ros-foxy-rviz2 ros-foxy-slam-toolbox \
  ros-foxy-gazebo-ros-pkgs ros-foxy-navigation2 ros-foxy-nav2-bringup \
  ros-foxy-robot-state-publisher ros-foxy-cv-bridge \
  python3-colcon-common-extensions python3-opencv python3-pil xvfb ffmpeg
```

### 2. 编译 ROS 2 功能包
```bash
mkdir -p ~/ros2_slam_ws/src
cp -r courtyard_patrol_bot lidar_slam_sim ~/ros2_slam_ws/src/
cp -r yardbot_web ~/ros2_slam_ws/
mkdir -p ~/ros2_slam_ws/maps && cp courtyard_map.pgm courtyard_map.yaml ~/ros2_slam_ws/maps/

source /opt/ros/foxy/setup.bash
cd ~/ros2_slam_ws
PYTHONNOUSERSITE=1 colcon build
source install/setup.bash
```

### 3. 启动 Web HTTP 控制系统
```bash
source /opt/ros/foxy/setup.bash
source ~/ros2_slam_ws/install/setup.bash
PYTHONNOUSERSITE=1 python3 ~/ros2_slam_ws/yardbot_web/server.py
# 浏览器打开 http://<JETSON_IP>:8080
```

### 核心 HTTP API
| 接口 | 方法 | 说明 |
| :--- | :---: | :--- |
| `/api/state` | `GET` | 获取模式、任务栈、传感器、机器人位姿、`/scan`、`/plan` 与事件流 |
| `/api/sensors` | `GET` | 实时探测仿真/物理传感器（雷达、相机、底盘、IMU、Nav2） |
| `/api/mode` | `POST` | 切换 `{"mode": "sim"}` 或 `{"mode": "real"}` |
| `/api/mapping/start` / `/api/mapping/save` | `POST` | 启动 SLAM 建图 / 保存地图为 `.pgm/.yaml` |
| `/api/nav/start` / `/api/nav/patrol` / `/api/nav/stop` | `POST` | 启动 Nav2 / 按划定路线巡逻避障 / 急停 |
| `/api/faces` / `/api/faces/enroll` / `/api/faces/<key>` | `GET/POST/DELETE` | 查询、上传或相机抓拍录入、删除熟人人脸（实时热更新） |
| `/api/stream/camera` / `/api/camera/snapshot.jpg` | `GET` | 前置相机实时人脸检测与打招呼标注画面 |

---

## Jetson Xavier NX 实测资源消耗（MODE_20W_6CORE）

| 运行场景 | 内存占用 (总 6833 MB) | Swap 增量 | CPU 温度 | 整板功耗 `VDD_IN` |
| :--- | :---: | :---: | :---: | :---: |
| Web 控制台常驻待机 (`yardbot-web.service`) | ~42 MB | 0 MB | 31°C | ~3.8 W |
| 完整 Gazebo + RViz2 + SLAM + 1440×900 录屏 | 2768 MB (峰值 2896 MB) | 0 MB | 35.8–37.5°C | 6.21 W (峰值 6.47 W) |
| 完整 Gazebo + RViz2 + Nav2 + 人脸比对 + 录屏 | 3138 MB (峰值 3315 MB) | 0 MB | 37.8–39.0°C | 6.23 W (峰值 6.51 W) |
