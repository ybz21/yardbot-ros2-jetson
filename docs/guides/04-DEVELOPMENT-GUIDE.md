# YardBot 二次开发指南（Developer & Extension Guide）

本文档面向基于 **YardBot ROS 2 Jetson** 进行功能扩展、算法替换、协议适配与产品化二次开发的工程师。

---

## 1. 代码架构与模块职责

```text
src/
├── courtyard_patrol_bot/              # [核心 ROS 2 功能包] 院子仿真、建图、Nav2 巡逻与人脸打招呼
│   ├── config/
│   │   ├── slam_params.yaml           # slam_toolbox 图优化与回环参数
│   │   └── nav2_params.yaml           # AMCL / Costmap2D / NavFn A* / DWB / Recoveries 参数
│   ├── courtyard_patrol_bot/
│   │   ├── yard_mapper_driver.py      # 自动建图巡航节点（可替换为前沿探索 explore_lite）
│   │   ├── yard_patrol.py             # Nav2 双 Action 巡逻编排节点（ComputePathToPose + FollowPath）
│   │   ├── face_greeter.py            # 独立人脸检测/比对/打招呼节点（ROS 2 独立运行模式）
│   │   └── cat_wanderer.py            # 仿真动态障碍物（3 只漫步猫咪）控制器
│   ├── launch/
│   │   ├── yard_mapping.launch.py     # 建图启动入口
│   │   └── yard_patrol.launch.py      # Nav2 巡逻 + 相机 + 动态障碍启动入口
│   ├── urdf/yard_bot.urdf             # 机器人几何、传感器外参与 Gazebo 插件定义
│   └── worlds/                        # courtyard_mapping.world / courtyard_patrol.world
│
├── hardware_drivers/                  # [真机硬件适配层] 独立可替换，带热插拔/看门狗/退避重启
│   ├── hardware_sniffer.py            # Linux 设备自动嗅探（V4L2 / USB Serial / SocketCAN）
│   ├── camera_driver.py               # 真机摄像头 -> /camera/image_raw + /hardware/camera/status
│   ├── lidar_driver.py                # 真机 2D 雷达 -> /scan
│   └── chassis_driver.py              # 真机底盘 <- /cmd_vel -> /odom + TF + /hardware/chassis/status
│
├── yardbot_web/                       # [单端口 Web 控制台] FastAPI (/api/v1/*) + React/Vite (/#/)
│   ├── server.py                      # FastAPI + Uvicorn + YardBotBridge + FaceEngine + ProcessController
│   ├── requirements.txt               # fastapi / uvicorn 依赖清单
│   └── frontend/                      # React 18 + Vite 源码 (src/pages/*) 与预编译静态产物 (dist/)
│
├── lidar_slam_sim/                    # 室内四房间 SLAM 仿真参考包
└── tools/jetson_monitor_hud.py        # Jetson Xavier NX 实时遥测监控 HUD (tegrastats)
```

---

## 2. ROS 2 内部接口契约

### 2.1 核心话题（Topics）
| 话题 | 消息类型 | QoS | 发布者 | 订阅者 | 说明 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `/scan` | `sensor_msgs/LaserScan` | Best Effort / Reliable | Gazebo 或 `lidar_driver` | `slam_toolbox` / `amcl` / `costmap_2d` / `yardbot_web` | 360° 2D 激光扫描，`frame_id: laser_link` |
| `/odom` | `nav_msgs/Odometry` | Reliable | Gazebo 或 `chassis_driver` | `yardbot_web` / `bt_navigator` | 轮式里程计 |
| `/cmd_vel` | `geometry_msgs/Twist` | Reliable | `controller_server` / `yardbot_web` | Gazebo 或 `chassis_driver` | 底盘速度控制指令 `(linear.x, angular.z)` |
| `/map` | `nav_msgs/OccupancyGrid` | Transient Local | `slam_toolbox` / `map_server` | `amcl` / `global_costmap` / `yardbot_web` | 2D 栅格地图（0.05 m/px） |
| `/plan` | `nav_msgs/Path` | Reliable | `planner_server` | `yardbot_web` / RViz2 | Nav2 A\* 全局规划路径 |
| `/camera/image_raw` | `sensor_msgs/Image` | Best Effort | `camera_driver` / 真机相机 | `yardbot_web` (`FaceEngine`) | 真机前置 RGB 图像 |
| `/front_camera/image_raw` | `sensor_msgs/Image` | Best Effort | Gazebo `libgazebo_ros_camera` | `yardbot_web` / `face_greeter` | 仿真前置 RGB 图像 |
| `/greeting_event` | `std_msgs/String` (JSON) | Reliable | `yardbot_web` / `face_greeter` | 语音播报 / 业务回调（二次开发入口） | 熟人识别与陌生人警戒事件 |
| `/hardware/camera/status` | `std_msgs/String` (JSON) | Reliable | `camera_driver` | 监控告警扩展 | 摄像头健康状态、帧率与重连计数 |
| `/hardware/chassis/status` | `std_msgs/String` (JSON) | Reliable | `chassis_driver` | 监控告警扩展 | 底盘通信状态、速度与看门狗触发标记 |

### 2.2 核心 Actions & TF 树
- **Actions**：
  - `/compute_path_to_pose`（`nav2_msgs/action/ComputePathToPose`）：Nav2 全局路径规划（Foxy 字段为 `goal.pose`）
  - `/follow_path`（`nav2_msgs/action/FollowPath`）：Nav2 DWB 局部避障跟踪（Foxy 字段为 `goal.path`, `goal.controller_id`）
- **TF 坐标系树**：
  ```text
  map ──(amcl / slam_toolbox)──> odom ──(chassis / diff_drive)──> base_footprint
                                                                       │ (robot_state_publisher)
                                                                       ▼
                                                                   base_link
                                                                  ├── laser_link
                                                                  └── camera_link
  ```

---

## 3. Web 后端 FastAPI HTTP API 完整契约（`src/yardbot_web/server.py` · 统一 `/api/v1/*` · Swagger `/docs`）

> 单端口（`:8080`）架构：后端统一 `/api/v1/*`，前端由后端托管并统一使用 `/#/` Hash 路由（`/#/mapping`、`/#/navigation`、`/#/faces`、`/#/hardware`，以及独立全屏视窗 `/#/view/rviz`、`/#/view/gazebo`、`/#/view/camera`）。开发态可设置 `YARDBOT_FRONTEND_DEV_URL=http://127.0.0.1:5173` 实现单端口代理 Vite 热更新。

| 分类 | 接口 | 方法 | 请求体 / 返回说明 |
| :--- | :--- | :---: | :--- |
| **健康/文档** | `/api/v1/health` & `/docs` | `GET` | 服务健康检查 / FastAPI 自动生成 Swagger 交互文档 |
| **状态** | `/api/v1/state` | `GET` | 聚合返回模式、任务栈、传感器、Jetson 遥测、位姿、`/scan`、`/plan`、猫咪坐标、`map_stats`、事件流 |
| **模式** | `/api/v1/mode` | `POST` | `{"mode": "sim" \| "real"}` — 切换仿真与物理世界并重置任务栈 |
| **建图** | `/api/v1/mapping/start` | `POST` | `{"auto_drive": true\|false}` — 启动 SLAM 建图并清空旧图状态 |
| **建图** | `/api/v1/mapping/save` | `POST` | `{"name": "courtyard_map"}` — 调用 `map_saver_cli` 落盘 `.pgm/.yaml` |
| **建图** | `/api/v1/map/live.png` | `GET` | 实时 `/map` PNG 渲染图（建图未出首帧前返回 404） |
| **地图库** | `/api/v1/maps` & `/api/v1/maps/{name}.png` | `GET` | 获取已保存地图列表及预览 PNG |
| **遥控** | `/api/v1/teleop` | `POST` | `{"vx": 0.4, "wz": 0.0}` — 实时发布 `/cmd_vel` |
| **导航** | `/api/v1/nav/start` | `POST` | `{"map": "courtyard_map"}` — 启动 Nav2 导航栈 |
| **导航算法** | `/api/v1/nav/algo` | `POST` | `{"planner_id": "GridBased"\|"Dijkstra", "controller_id": "FollowPath"\|"RPP"}` — 实时热切换全局/局部算法 |
| **导航** | `/api/v1/nav/patrol` | `POST` | `{"waypoints": [...], "planner_id", "controller_id", "greet_enabled": true, "match_threshold": 0.45, "loop": false}`（待机态自动拉起 Nav2） |
| **导航** | `/api/v1/nav/stop` / `/api/v1/stack/stop` | `POST` | 急停巡逻 / 停止全部任务栈 |
| **路线** | `/api/v1/routes` & `/api/v1/routes/save` | `GET/POST` | 读取/持久化巡逻航点路线至 `~/ros2_slam_ws/saved_routes.json` |
| **人脸** | `/api/v1/faces` / `/api/v1/faces/enroll` / `/api/v1/faces/{key}` | `GET/POST/DELETE` | 查询底库与深度引擎（YuNet+SFace ONNX）、上传 Base64 或 `{"source":"camera"}` 抓拍录入、删除 |
| **实景视窗** | `/api/v1/gazebo/snapshot.jpg` & `/api/v1/camera/snapshot.jpg` & `/api/v1/stream/camera` | `GET` | Gazebo 3D 实时视窗（仿真模式）与叠加 YuNet+SFace 识别框的相机实时帧 / MJPEG 视频流 |
| **万能探测** | `/api/v1/hardware/sniff` / `diff/baseline` / `diff/compare` / `auto_apply` / `ai_prompt` | `GET/POST` | 全总线嗅探 / 热插拔对比 / 智能推荐配置 / 生成 Vibe Coder AI 诊断包 |
| **硬件控制** | `/api/v1/hardware/config` / `start` / `stop` / `bringup_all` / `stop_all` | `GET/POST` | 持久化配置并独立或一键启停 `camera` / `lidar` / `chassis` 真实硬件驱动 |
| **日志** | `/api/v1/hardware/logs/{target}` | `GET` | 查看 `camera` / `lidar` / `chassis` / `stack` 最新 80 行运行日志 |

---

## 4. 五大高频二次开发实战指南

### 4.1 对接自定义底盘通信协议（STM32 / CAN / Modbus）
- **修改位置**：`src/hardware_drivers/chassis_driver.py`
- **做法**：
  1. 替换 `encode_uart_frame(vx, wz, max_vx, max_wz)` 为你的下位机串口协议帧格式；
  2. 在 `decode_uart_odom(frame)` 中解析下位机回传的左右轮编码器脉冲或速度，接入 `update_loop()` 计算真实里程计；
  3. 若走 CAN 总线，在 `_send_can_frame(vx, wz)` 中替换为你的电机驱动器 CAN Arbitration ID（如松灵 AgileX / 宇树 / 智元底盘 CAN 帧）。
- **安全保证**：内置 `0.5s` 看门狗会自动将失联速度归零并下发停车帧，切勿移除。

### 4.2 升级深度学习高精度人脸识别（InsightFace / ArcFace TensorRT）
- **修改位置**：`src/yardbot_web/server.py` 中的 `extract_face_descriptor()` 与 `FaceEngine.detect_faces()`（或同步修改 `src/courtyard_patrol_bot/courtyard_patrol_bot/face_greeter.py`）。
- **做法**：
  - 当前内置零依赖 OpenCV Haar + CLAHE/HOG/YCrCb-HSV 特征（CPU 占用极低，适合开箱演示）；
  - 生产环境可将 `detect_faces()` 替换为 **SCRFD / YuNet ONNX**，将 `extract_face_descriptor()` 替换为 **ArcFace (w600k_r50.onnx)** 512 维归一化向量，使用 `onnxruntime-gpu` 跑在 Jetson Volta/Ampere GPU 上，保持返回 `L2-normalized np.ndarray` 即可直接兼容现有余弦相似度与 Web 录入热更新逻辑！

### 4.3 接入真机语音播报（让机器人开口打招呼）
- **无需改现有核心代码**，新建一个轻量订阅节点监听 `/greeting_event`：
  ```python
  import json, subprocess, rclpy
  from rclpy.node import Node
  from std_msgs.msg import String

  class VoiceGreeter(Node):
      def __init__(self):
          super().__init__('voice_greeter')
          self.create_subscription(String, '/greeting_event', self.cb, 10)
      def cb(self, msg):
          evt = json.loads(msg.data)
          if evt.get('type') == 'familiar_greeting':
              text = evt.get('message', '欢迎回家')
              # 可替换为 espeak-ng / sherpa-onnx / 阿里云或离线 TTS
              subprocess.Popen(['espeak-ng', '-v', 'zh', text])
  ```

### 4.4 增加深度相机 3D 避障（躲低矮宠物/桌腿）与 IMU 融合
1. **3D 避障**：在 `src/courtyard_patrol_bot/config/nav2_params.yaml` 的 `local_costmap` 中，将 `obstacle_layer` 替换为 `nav2_costmap_2d::VoxelLayer`，增加 `depth_points` 观测源订阅 `/camera/depth/color/points`（设置 `min_obstacle_height: 0.05`, `max_obstacle_height: 1.2`）。
2. **IMU + 轮速融合**：安装 `ros-foxy-robot-localization`，配置 `ekf_node` 融合 `/odom` 与 `/imu/data`，由 EKF 统一发布更平滑的 `odom → base_footprint` TF（同时把底盘驱动的 TF 广播关闭避免冲突）。

### 4.5 扩展新的 Web 控制台功能页或业务接口
- **后端**：在 `src/yardbot_web/server.py` 的 `api_v1 = APIRouter(prefix='/api/v1')` 下新增 `@api_v1.get / @api_v1.post` 路由（自动出现在 `/docs` Swagger 文档），通过 `ROS_BRIDGE` 访问任意 ROS 2 话题或 Action；
- **前端**：在 `src/yardbot_web/frontend/src/pages/` 新增 React 页面组件并在 `App.jsx` 的 `TABS` 中注册 `/#/your_page` Hash 路由，使用 `apiRequest('/your_endpoint', 'POST', ...)` 调用后端，改完后运行 `cd src/yardbot_web/frontend && npm run build`（或 `./start.sh --build-ui`）生成静态产物即可单端口发布。

---

## 5. 本地开发、测试与 PR 提交流程

### 5.1 运行全量自动化单元测试（无需真机或完整 ROS 2 环境即可跑通）
```bash
# 运行全部 37 项单元测试（硬件驱动 / Web 后端 / 前端静态与 JS 语法校验）
python3 -m unittest discover -s tests -v

# Python 字节码语法检查
python3 -m py_compile src/hardware_drivers/*.py src/yardbot_web/server.py
```

### 5.2 Jetson 上重新编译 ROS 2 功能包
```bash
source /opt/ros/foxy/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
cd ~/ros2_slam_ws
PYTHONNOUSERSITE=1 colcon build --packages-select courtyard_patrol_bot lidar_slam_sim
sudo systemctl restart yardbot-web.service
```

### 5.3 Git 分支与 PR 规范
1. 从 `main` 切出语义化分支：`feat/<功能名>`、`fix/<问题名>`、`docs/<文档名>`；
2. 改动需附带对应单元测试并确保 `python3 -m unittest discover -s tests -v` 100% 通过；
3. 严禁提交大体积视频（`*.mp4`）、个人密钥、明文密码或私有内网 IP；
4. 推送分支并通过 `gh pr create` 创建 Pull Request，描述清楚变更范围与测试结果。
