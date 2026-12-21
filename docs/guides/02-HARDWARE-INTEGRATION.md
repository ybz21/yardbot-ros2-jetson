# YardBot 系统集成文档（Integration Guide）

本文面向二次开发与真机落地工程师，详细说明如何将 **① 真实摄像头 · ② 真实激光雷达 · ③ 真实车身底盘** 集成到 YardBot ROS 2 + Web 控制台系统中，并完成端到端联调验收。

---

## 1. 整体集成架构

```text
┌────────────────────────────────────────────────────────────────────────────┐
│                        Web 控制台 (http://<IP>:8080)                        │
│  1.建图(SLAM)  │  2.导航(划路线+避障+打招呼)  │  3.录入人脸  │  4.真实硬件接入   │
└───────────────────────────────────┬────────────────────────────────────────┘
                                    │ HTTP REST + Live Snapshot/MJPEG
┌───────────────────────────────────▼────────────────────────────────────────┐
│               src/yardbot_web/server.py (ROS 2 Bridge + FaceEngine)        │
│   订阅: /map, /scan, /odom, /amcl_pose, /plan, /camera/image_raw           │
│   发布: /cmd_vel, /initialpose, /greeting_event                            │
│   调用: /compute_path_to_pose (Nav2 A*), /follow_path (Nav2 DWB)           │
└──────────────┬─────────────────────────┬──────────────────────────┬────────┘
               │                         │                          │
      ┌────────▼────────┐       ┌────────▼────────┐        ┌────────▼────────┐
      │ 1. 真实摄像头    │       │ 2. 真实激光雷达  │        │ 3. 真实车身底盘  │
      │ camera_driver.py│       │ lidar_driver.py │        │chassis_driver.py│
      │ /dev/video*     │       │ /dev/ttyUSB*    │        │ /dev/ttyTHS*/can│
      │ -> /camera/     │       │ -> /scan        │        │ <- /cmd_vel     │
      │    image_raw    │       │ (laser_link)    │        │ -> /odom + TF   │
      └─────────────────┘       └─────────────────┘        └─────────────────┘
```

### 核心标准契约（只要满足以下 4 条，上层建图/Nav2/人脸打招呼零改动直接复用）
1. **TF 坐标树完整**：`map → odom → base_footprint → base_link → {laser_link, camera_link}`
2. **激光雷达话题**：`/scan`（`sensor_msgs/LaserScan`，`frame_id: laser_link`，推荐 8–15 Hz）
3. **相机图像话题**：`/camera/image_raw` 或 `/front_camera/image_raw`（`sensor_msgs/Image`，`bgr8/rgb8`）
4. **底盘运动与里程计**：订阅 `/cmd_vel`（`geometry_msgs/Twist`），发布 `/odom`（`nav_msgs/Odometry`）并广播 `odom → base_footprint` TF。

---

## 2. 硬件权限与设备嗅探准备

### 2.1 配置 Linux 串口与摄像头权限（首次在 Jetson 执行一次）
```bash
sudo usermod -aG dialout,video $USER
# 立即生效或重新登录；临时调试也可：
sudo chmod 666 /dev/ttyUSB* /dev/ttyACM* /dev/ttyTHS* /dev/video* 2>/dev/null || true
```

### 2.2 命令行单独嗅探硬件
```bash
python3 src/hardware_drivers/hardware_sniffer.py
```
或在 Web 控制台进入 **「4. 万能真机接入（`/#/hardware`）」** 点击 **「一键万能探测」**（对应接口 `GET /api/v1/hardware/sniff`，同时支持「插拔对比向导」与「一键复制 AI 诊断包」）。

---

## 3. 三大真实硬件分模块集成

### 3.1 集成真实摄像头（`src/hardware_drivers/camera_driver.py`）
- **适用硬件**：普通免驱 USB 摄像头（UVC）、Jetson CSI 相机、Intel RealSense / 奥比中光 RGB 流。
- **直接启动**：
  ```bash
  source /opt/ros/foxy/setup.bash
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  python3 src/hardware_drivers/camera_driver.py --ros-args \
    -p device:=/dev/video0 -p width:=640 -p height:=480 -p fps:=15
  ```
- **如需接入深度相机（RealSense D435i，兼顾人脸识别 + 3D 低矮避猫）**：
  ```bash
  sudo apt install -y ros-foxy-realsense2-camera
  ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true pointcloud.enable:=true
  # 将彩色图重映射到 /camera/image_raw，点云接入 Nav2 local_costmap 的 VoxelLayer
  ```
- **验收**：打开 Web 控制台 Tab 4 实时预览窗口，或访问 `http://<JETSON_IP>:8080/api/stream/camera` 看到清晰实时画面且人脸检测绿框正常跟踪。

---

### 3.2 集成真实 2D 激光雷达（`src/hardware_drivers/lidar_driver.py`）
- **常见品牌驱动安装**：
  ```bash
  # 思岚 RPLIDAR (A1/A2/S1/S2)
  sudo apt install -y ros-foxy-rplidar-ros
  # 或 YDLIDAR 请按官方仓库编译 ydlidar_ros2_driver 到 ~/ros2_slam_ws/src
  ```
- **推荐配置 udev 固定设备名（防止重启后 `/dev/ttyUSB0` 与底盘串口串号）**：
  ```bash
  # 示例：将 CP210x 雷达固定为 /dev/rplidar
  echo 'KERNEL=="ttyUSB*", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", MODE:="0666", SYMLINK+="rplidar"' \
    | sudo tee /etc/udev/rules.d/99-yardbot-lidar.rules
  sudo udevadm control --reload-rules && sudo udevadm trigger
  ```
- **启动与验收**：
  - 在 Web Tab 4 选择嗅探到的端口（如 `/dev/rplidar` 或 `/dev/ttyUSB0`）、品牌与波特率（A1/A2M8 选 `115200`，A2M12/S2 选 `256000`），点击 **「启动雷达驱动」**；
  - 验证：`ros2 topic hz /scan` 稳定在 `8–15 Hz`，顶部状态栏「物理激光雷达」亮绿灯。

---

### 3.3 集成真实车身底盘控制（`src/hardware_drivers/chassis_driver.py`）
- **架构说明**：`chassis_driver.py` 已内置完整 ROS 2 骨架（订阅 `/cmd_vel`、安全超时看门狗 0.8s 自动停机、25 Hz 发布 `/odom` 并广播 `odom → base_footprint` TF），支持三种模式：
  1. `uart`（串口直连 STM32 / Arduino 下位机，默认 `/dev/ttyTHS0` 或 `/dev/ttyUSB*`）
  2. `can`（SocketCAN `can0` 总线直连工业底盘/伺服电机）
  3. `bench_mock`（无下位机时桌面联调测试 `/cmd_vel → /odom` 链路）
- **适配你自己的底盘串口协议**：
  打开 `src/hardware_drivers/chassis_driver.py`，修改 `encode_uart_frame(vx, wz)` 并在 `update_loop()` 中读取下位机编码器回传替换航位推算即可：
  ```python
  # 默认示例帧：0xAA 0x55 + int16(线速度 mm/s) + int16(角速度 mrad/s) + XOR校验
  payload = struct.pack('<BBhh', 0xAA, 0x55, vx_i, wz_i)
  ```
- **如使用 Jetson SocketCAN (`can0`)**：
  ```bash
  sudo modprobe can && sudo modprobe can_raw && sudo modprobe mttcan
  sudo ip link set can0 type can bitrate 500000
  sudo ip link set up can0
  ```
- **验收**：在 Web Tab 4 点击 **「点动前进 / 点动左转 / 急停」**，确认真机轮子响应方向与速度正确，`/odom` 位姿增量与实际卷尺测量距离误差 `< 5%`。

---

## 4. 机器人外参（URDF）与 Nav2 参数标定

1. **测量并更新外参**：编辑 `src/courtyard_patrol_bot/urdf/yard_bot.urdf`，按真机尺寸修改：
   - 雷达安装位置：`<joint name="laser_joint">` 的 `<origin xyz="x y z" rpy="0 0 yaw"/>`（注意雷达 0° 方向是否朝正前方）
   - 相机安装位置：`<joint name="camera_joint">` 的 `<origin xyz="x y z" rpy="0 pitch 0"/>`
2. **更新 Nav2 安全尺寸**：编辑 `src/courtyard_patrol_bot/config/nav2_params.yaml`：
   - `robot_radius`：填真机外接圆半径（米）
   - `inflation_radius`：建议设为 `robot_radius + 0.22 m`
   - `max_vel_x`：首次真机测试建议先调低至 `0.30–0.40 m/s`

---

## 5. 端到端集成验收清单

| 阶段 | 验收项 | 预期结果 |
| :---: | :--- | :--- |
| **1** | 硬件嗅探（Tab 4） | `/dev/video*`、`/dev/ttyUSB*`、`/dev/ttyTHS*`/`can0` 均正确列出且权限为可读写 |
| **2** | 三路驱动独立启动 | 顶部切至「物理世界 (真机)」后，雷达、相机、底盘 3 路状态卡全部绿灯且 Hz 正常 |
| **3** | 实时摄像头 & 人脸录入 | Tab 4/Tab 3 可见实时清晰画面；上传或抓拍录入熟人后，画面立即可框出姓名与相似度 |
| **4** | 真院子建图（Tab 1） | 点击「启动建图」推车绕院子一圈，RViz2 风格画布实时生长出清晰地图并保存 `.pgm/.yaml` |
| **5** | Nav2 巡逻避障 + 打招呼（Tab 2） | 加载真院子地图，划定路线启动巡逻，面对临时纸箱/走动宠物能平稳绕开，遇到熟人触发问候事件 |

---

## 6. 常见排错速查

- **切换仿真/真机后页面收不到话题**：确认 `export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` 已生效（`start.sh` 与 `yardbot-web.service` 已默认启用 CycloneDDS）。
- **串口报 `Permission denied`**：执行 `sudo usermod -aG dialout $USER` 或 `sudo chmod 666 /dev/ttyUSB0`。
- **Nav2 报 `Timed out waiting for transform from base_footprint to map`**：确认 AMCL 已收到初始位姿 `/initialpose`，且底盘驱动正在广播 `odom → base_footprint` TF。
- **摄像头黑屏或 `Waiting for Robot Camera Stream`**：确认 `camera_driver.py` 日志无报错，且 `/camera/image_raw` 有帧率输出（`ros2 topic hz /camera/image_raw`）。
