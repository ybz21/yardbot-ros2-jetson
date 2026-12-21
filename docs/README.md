# YardBot 文档中心 (`docs/`)

本目录按**使用阶段与读者角色**整理归纳。无论你是**第一次接触机器人的 Vibe Coder / 买家**，还是**准备对接真机或二次开发的工程师**，都可以按下方导航快速找到对应文档。

---

## 按角色快速导航

| 你是谁 / 你想做什么 | 推荐先看 |
| :--- | :--- |
| **小白 / Vibe Coder（不太懂 Linux 和 ROS 2，想用 AI 助手快速上手与魔改）** | 👉 [01. 零基础 & Vibe Coder 极速上手指南](guides/01-QUICKSTART-VIBE-CODER.md) |
| **买好了摄像头 / 激光雷达 / 底盘，想插上就跑** | 👉 [02. 万能传感器探测与真机集成指南](guides/02-HARDWARE-INTEGRATION.md) |
| **还没买硬件，想知道选型清单（BOM）和室外避障调参** | 👉 [03. Sim-to-Real 硬件选型 BOM 与避障调参](guides/03-SIM-TO-REAL-BOM.md) |
| **准备深入修改代码、扩展功能模块、查 API/话题契约** | 👉 [04. 完整二次开发手册](guides/04-DEVELOPMENT-GUIDE.md) |

---

## 目录总览

```text
docs/
├── README.md                              # 本导航页
├── guides/                                # 核心指南（按 01 -> 04 顺序阅读）
│   ├── 01-QUICKSTART-VIBE-CODER.md        # 零基础开箱、插拔找设备、AI 编程提示词模板、急救排错
│   ├── 02-HARDWARE-INTEGRATION.md         # 真实摄像头 / 激光雷达 / 底盘驱动对接与联调验收
│   ├── 03-SIM-TO-REAL-BOM.md              # 硬件采购 BOM、供电与散热、室外动态避障调优
│   └── 04-DEVELOPMENT-GUIDE.md            # 系统架构、ROS 2/HTTP 契约、5 大扩展实战与测试规范
├── design/                                # 产品原型与技术全景图
│   ├── prototype.html                     # 4 标签页 Web 控制台交互原型（浏览器直接双击打开）
│   ├── nav_avoidance_roadmap.png          # ROS 2 导航与避障全景技术栈高清图
│   └── nav_avoidance_roadmap.html         # 全景图 HTML 源码
├── benchmarks/                            # Jetson Xavier NX 实测性能与功耗数据
│   ├── jetson_metrics_summary.json        # SLAM 建图实测（内存 / 温度 / 功耗）
│   └── patrol_metrics_summary.json        # Nav2 巡逻 + 人脸识别实测
└── images/                                # 实机运行截图与高清建图特写
    ├── courtyard_patrol_final.png         # 院子巡逻 + 避障 + 资源监控总览
    ├── greeted_laowang.png                # 识别熟人打招呼抓拍
    ├── detected_stranger.png              # 陌生人识别告警抓拍
    ├── slam_map_closeup.png               # 高清带标尺 SLAM 建图特写
    ├── rviz_map_closeup.png               # RViz2 地图特写
    ├── final_monitored_view.png           # 带监控面板的 SLAM 运行画面
    └── final_slam_view.png                # 室内四房间 SLAM 画面
```
