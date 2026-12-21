# YardBot 真实硬件接入与动态避障落地指南（Sim-to-Real）

本文说明如何将当前在 Gazebo 中跑通的 **院子建图 → Nav2 自主避障巡逻 → 熟人人脸比对打招呼** 系统，无缝切换到 **Jetson + 真实底盘/雷达/相机** 的物理世界运行。

---

## 一、最小真机硬件清单（BOM）

| 模块 | 推荐硬件 | 接口 | 在系统中的作用 |
| :--- | :--- | :--- | :--- |
| **主控计算** | NVIDIA Jetson Xavier NX / Orin Nano（已有） | USB / CAN / ETH | 运行 ROS 2、SLAM、Nav2、OpenCV 人脸比对与 Web 控制台 |
| **移动底盘** | 差速 / 阿克曼 / 麦轮底盘（带轮速编码器 + 急停按钮） | USB 串口 (`/dev/ttyUSB*`) 或 `can0` | 订阅 `/cmd_vel` 执行运动，发布 `/odom` 与 `odom→base_footprint` |
| **2D 激光雷达** | 思岚 RPLIDAR A1/A2/S2 或 YDLIDAR X4/G4 | USB 串口 (`/dev/ttyUSB*`) | 发布 360° `/scan`，负责建图、AMCL 定位与水平面避障 |
| **前置相机** | **推荐深度相机** Intel RealSense D435i / 奥比中光 Gemini（或普通免驱 USB 相机） | USB 3.0 (`/dev/video*`) | 发布 `/camera/image_raw` 做熟人人脸比对；深度相机还可输出 3D 点云补盲**低矮/走动的猫、花盆、桌腿** |
| **IMU（可选）** | WT901C / MPU6050 / 相机内置 IMU | USB / I2C | 通过 `robot_localization` EKF 融合轮速，抑制院子地砖打滑引起的航向漂移 |

---

## 二、真机 ROS 2 驱动层标准接口（4 个对齐点）

本项目的 Web 控制台在切到 **「物理世界 (真机)」** 模式后，直接复用标准的 ROS 2 话题与 TF，只要你的真机驱动发布以下 4 个标准接口即可无缝接管：

| 接口 | 标准话题 / TF | 类型 | 常用 ROS 2 驱动包 |
| :--- | :--- | :--- | :--- |
| 1. 激光雷达 | `/scan`（`frame_id: laser_link`） | `sensor_msgs/LaserScan` | `rplidar_ros` / `ydlidar_ros2_driver` |
| 2. 底盘控制与里程计 | 订阅 `/cmd_vel`，发布 `/odom` + `odom → base_footprint` | `Twist` / `Odometry` | 底盘厂商 ROS 2 驱动 / `ros2_control` / `micro-ROS` |
| 3. 前置 RGB（+深度）相机 | `/camera/image_raw`（可选 `/camera/depth/color/points`） | `sensor_msgs/Image` | `v4l2_camera` / `usb_cam` / `realsense2_camera` |
| 4. 车身外参 TF | `base_footprint → base_link → laser_link / camera_link` | `tf2_msgs/TFMessage` | `robot_state_publisher`（按真机实测尺寸修改 `yard_bot.urdf`） |

> **关键一步（外参标定）**：用卷尺量出真机激光雷达中心、相机镜头相对于底盘中心（`base_link`）的 `(x, y, z)` 偏移（单位：米），填入 `src/courtyard_patrol_bot/urdf/yard_bot.urdf` 对应 `<origin xyz="..." rpy="..."/>` 即可。

---

## 三、如何做好动态避障（避开走来走去的猫 / 行人 / 临时障碍）

1. **水平面动态避障（当前已内置）**：
   - 仿真中的 3 只猫咪（`cat_orange`、`cat_calico`、`cat_black`）与真实宠物/行人一样具备物理轮廓，激光雷达 `/scan` 实时扫描到后会写入 Nav2 的 `local_costmap`（`ObstacleLayer` + `InflationLayer`）并开启射线清除（`clearing: true`），猫走开后障碍栅格自动消散；
   - `controller_server`（DWB）以 8–15 Hz 实时重算避障速度轨迹；遇到堵路时自动触发 `planner_server`（A\*）重规划绕行。
2. **低矮物体 / 趴着的猫 3D 避障（真机强烈推荐）**：
   - 若 2D 激光雷达安装高度为 `20–30 cm`，趴在地上的猫或低矮花盆可能处于雷达扫描面下方；
   - 接入 **RealSense / 奥比中光深度相机** 后，在 `nav2_params.yaml` 的 `local_costmap` 中将 `ObstacleLayer` 升级为 `VoxelLayer`（或 `STVL`），增加 `observation_sources: scan depth_points`，即可把 `z ∈ [0.05m, 1.2m]` 内的所有低矮宠物/悬空障碍统一投影到代价地图中安全绕开。
3. **动态躲避手感进阶调优**：
   - 室内窄路/猫频繁穿行：可将 DWB 替换为 **MPPI Controller**（ROS 2 Humble/Jazzy）或 **TEB Local Planner**，并适当增大 `local_costmap` 的 `inflation_radius`（如 `0.45–0.55 m`）和降低巡逻速度（`max_vel_x: 0.35–0.45 m/s`），给宠物留足安全退让距离。

---

## 四、Web 控制台真机一键上手步骤

1. 在 Jetson 上插好 USB 激光雷达、底盘串口/CAN 与 USB/深度相机，并启动对应的真机 ROS 2 驱动（建议写进一个 `real_hardware_bringup.launch.py`）。
2. 浏览器打开 `http://<JETSON_IP>:8080`，在顶部点击 **「物理世界 (真机)」**。
3. 点击 **「探测传感器」**，确认激光雷达 `/scan`、相机 `/dev/video*`、底盘 `/odom` 全部亮绿灯。
4. 进入 **「1. 建图」**，点击 **「启动建图」**，使用页面虚拟方向键或遥控手柄推车绕真实院子走一圈，点击 **「保存地图」**（例如 `my_real_yard`）。
5. 进入 **「3. 录入人脸」**，上传家人/熟人正面照片或直接用机器人相机抓拍录入，设置专属问候语。
6. 进入 **「2. 导航」**，选择刚保存的真院子地图 → 点击 **「启动导航系统」** → 在地图上鼠标点击划定巡逻路线 → 勾选 **「遇熟人主动打招呼」** → 点击 **「开始按路线巡逻」**！
