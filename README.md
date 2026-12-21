# YardBot ROS 2 Jetson — 院子自主建图、Nav2 巡逻避障与人脸比对打招呼系统

面向 **NVIDIA Jetson Xavier NX / Orin（Ubuntu 20.04 + ROS 2 Foxy）** 的完整移动机器人自主建图、Nav2 避障导航、本地人脸识别打招呼与 **Web HTTP 控制台** 开源项目，支持 **仿真模式（Gazebo Classic 11）** 与 **物理世界（真机传感器）** 一键切换。

---

## 核心功能

1. **Web HTTP 控制台（`src/yardbot_web`）**
   - **环境切换 & 传感器探测**：一键切换「仿真模式（Gazebo）」与「物理世界（真机）」，实时探测 2D 激光雷达（`/scan` 与 USB 串口）、前置 RGB 相机（`/dev/video*` 与图像流）、底盘里程计（`/odom` 与 CAN/串口）、IMU 及 Nav2 服务就绪状态，并实时显示 Jetson 内存/温度/负载。
   - **1. 建图（SLAM）**：一键启停 `slam_toolbox` 建图、RViz2 风格实时地图与 `/scan` 激光射线画布、虚拟方向键 & `W/A/S/D` 键盘遥控；**仿真模式同屏显示 Gazebo 3D + RViz 2D + Camera，物理模式仅显示 RViz 2D + Camera**，每个视窗均支持「放大」与「新页独立全屏打开（`/#/view/{rviz|gazebo|camera}`）」。
   - **2. 导航（多算法热切换 · 划定路线 · 避障 · 打招呼）**：在地图画布上鼠标点击划定巡逻路线，支持直接一键巡逻自动拉起 Nav2；内置 **全局规划（NavFn A\* / NavFn Dijkstra）+ 局部避障（DWB / Regulated Pure Pursuit 纯追踪）** 实时下拉切换，自动绕过未建图障碍物与动态小猫。
   - **3. 录入人脸（深度学习 YuNet + SFace ONNX）**：内置 OpenCV **YuNet（5 点关键点检测）+ SFace（128 维深度特征余弦比对）** ONNX 离线模型（支持自动降级至 Haar/HOG），支持上传照片或机器人相机实时抓拍录入并热更新至巡逻库。

2. **ROS 2 院子巡逻功能包（`src/courtyard_patrol_bot`）**
   - `courtyard_mapping.world` / `courtyard_patrol.world`：12m×10m 室外院子场景（围墙、房屋、南门柱、中央花坛、4 棵院树、2 处未建图障碍物、熟人与陌生人立牌）。
   - `yard_bot.urdf`：差速底盘 + 360° 2D 激光雷达（10 Hz / 360 线 / 0.15–12.0 m）+ 前置 RGB 相机（640×480）。
   - `yard_mapper_driver` / `yard_patrol` / `face_greeter`：自动建图驱动、Nav2 A\* + DWB 巡逻避障节点、本地 OpenCV Haar + CLAHE/HOG/YCrCb-HSV 人脸比对打招呼节点。

3. **室内四房间 SLAM 仿真与工具（`src/lidar_slam_sim` & `src/tools`）**
   - `src/lidar_slam_sim`：12m×10m 室内四房间闭环 SLAM 仿真功能包。
   - `src/tools/jetson_monitor_hud.py`：基于 `tegrastats` + `ps` 的轻量级 Tkinter 实时监控面板（6 核 CPU 频率/占比、RAM/Swap、GPU/EMC、温度、整板功耗、60s 趋势曲线与 ROS 2 进程明细）。
   - `docs/design/nav_avoidance_roadmap.png`：ROS 2 机器人自主导航与避障全景技术栈与学习路线图。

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
├── README.md                          # 项目说明文档
├── LICENSE                            # Apache-2.0 开源协议
├── .gitignore
├── src/                               # 核心源码
│   ├── courtyard_patrol_bot/          # ROS 2 院子建图 + Nav2 巡逻避障 + 人脸比对功能包
│   │   ├── config/                    # slam_params.yaml, nav2_params.yaml
│   │   ├── courtyard_patrol_bot/      # yard_mapper_driver.py, yard_patrol.py, face_greeter.py
│   │   ├── known_faces/               # 默认熟人人脸底库
│   │   ├── launch/                    # yard_mapping.launch.py, yard_patrol.launch.py
│   │   ├── materials/                 # Gazebo 人物贴图与材质脚本
│   │   ├── rviz/                      # patrol_view.rviz
│   │   ├── urdf/                      # yard_bot.urdf (LiDAR + RGB Camera + DiffDrive)
│   │   └── worlds/                    # courtyard_mapping.world, courtyard_patrol.world
│   ├── lidar_slam_sim/                # ROS 2 室内四房间 SLAM 仿真功能包
│   ├── yardbot_web/                   # 单端口 Web 控制系统 (FastAPI 后端 /api/v1/* + React/Vite 前端 /#/)
│   │   ├── server.py                  # FastAPI + Uvicorn + ROS 2 桥接 + 单端口前端静态托管/开发代理
│   │   ├── requirements.txt           # fastapi / uvicorn 依赖清单
│   │   └── frontend/                  # React 18 + Vite 源码 (src/pages/*) 与预编译静态产物 (dist/)
│   ├── hardware_drivers/              # 真实硬件接入三件套与设备嗅探器
│   │   ├── hardware_sniffer.py        # 自动嗅探 USB 摄像头 / 雷达串口 / CAN与UART 底盘
│   │   ├── camera_driver.py           # 1. 真实摄像头驱动 (/dev/video* -> /camera/image_raw)
│   │   ├── lidar_driver.py            # 2. 真实 2D 激光雷达驱动 (RPLIDAR/YDLIDAR -> /scan)
│   │   └── chassis_driver.py          # 3. 真实车身底盘驱动 (/cmd_vel <-> /odom + TF)
│   └── tools/
│       └── jetson_monitor_hud.py      # Jetson Xavier NX 实时资源监控 HUD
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

### 1. 安装 ROS 2 Foxy、Gazebo、SLAM 与 Nav2 依赖
```bash
sudo apt-get update
sudo apt-get install -y \
  ros-foxy-ros-base ros-foxy-rviz2 ros-foxy-slam-toolbox \
  ros-foxy-gazebo-ros-pkgs ros-foxy-navigation2 ros-foxy-nav2-bringup \
  ros-foxy-robot-state-publisher ros-foxy-cv-bridge \
  python3-colcon-common-extensions python3-opencv python3-pil xvfb ffmpeg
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

> 若使用 ROS 2 Foxy，强烈建议额外安装 `sudo apt-get install -y ros-foxy-rmw-cyclonedds-cpp`，`start.sh` 会自动启用 CycloneDDS 避免 FastDDS 共享内存锁问题。

### 核心 HTTP API（FastAPI · 统一 `/api/v1/*` · 交互文档 `/docs`）
前端单端口由后端托管，统一使用 `/#/` Hash 路由（`/#/mapping`、`/#/navigation`、`/#/faces`、`/#/hardware`）：

| 接口 | 方法 | 说明 |
| :--- | :---: | :--- |
| `/api/v1/health` / `/docs` | `GET` | 服务健康检查 / FastAPI Swagger 交互文档 |
| `/api/v1/state` | `GET` | 获取模式、任务栈、传感器、机器人位姿、`/scan`、`/plan` 与事件流 |
| `/api/v1/sensors` | `GET` | 实时探测仿真/物理传感器（雷达、相机、底盘、IMU、Nav2） |
| `/api/v1/mode` | `POST` | 切换 `{"mode": "sim"}` 或 `{"mode": "real"}` |
| `/api/v1/mapping/start` / `/api/v1/mapping/save` | `POST` | 启动 SLAM 建图 / 保存地图为 `.pgm/.yaml` |
| `/api/v1/nav/start` / `/api/v1/nav/algo` / `/api/v1/nav/patrol` / `/api/v1/nav/stop` | `POST` | 启动 Nav2 / 实时切换多导航算法（`A*`/`Dijkstra` + `DWB`/`RPP`）/ 按划定路线巡逻避障 / 急停 |
| `/api/v1/faces` / `/api/v1/faces/enroll` / `/api/v1/faces/{key}` | `GET/POST/DELETE` | 查询底库与深度引擎状态（YuNet+SFace）、上传或抓拍录入、删除熟人人脸（实时热更新） |
| `/api/v1/hardware/sniff` / `/api/v1/hardware/diff/*` / `/api/v1/hardware/ai_prompt` | `GET/POST` | 万能全总线探测 / 热插拔对比 / 一键生成 Vibe Coder AI 诊断包 |
| `/api/v1/gazebo/snapshot.jpg` / `/api/v1/camera/snapshot.jpg` / `/api/v1/stream/camera` | `GET` | Gazebo 3D 实时裁剪画面（仿真模式）与前置相机实时人脸识别标注画面 |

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
