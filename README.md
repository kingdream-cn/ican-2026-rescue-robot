<div align="center">

# 🤖 iCAN 2026 Autonomous Land-Clearance Rescue Robot

**Offline ROS 2 Humble Navigation, Anti-Glare Dual-Engine Vision & 551-pt LiDAR Precision Parking on a GPU-less Raspberry Pi 4B**

[![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/humble/)
[![Ubuntu 22.04](https://img.shields.io/badge/Ubuntu-22.04%20LTS-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/)
[![Raspberry Pi 4B](https://img.shields.io/badge/Compute-Raspberry%20Pi%204B%20(No%20GPU)-A22846?logo=raspberrypi&logoColor=white)](#key-engineering-highlights)
[![CI](https://github.com/kingdream-cn/ican-2026-rescue-robot/actions/workflows/ci.yml/badge.svg)](https://github.com/kingdream-cn/ican-2026-rescue-robot/actions/workflows/ci.yml)
[![Docker Ready](https://img.shields.io/badge/Docker-ROS%202%20Humble-2496ED?logo=docker&logoColor=white)](Dockerfile)
[![License](https://img.shields.io/badge/License-Apache%202.0-1D4ED8)](LICENSE)

<p>
  <a href="#-key-engineering-highlights">核心亮点</a> •
  <a href="#-system-architecture--state-machine">系统架构</a> •
  <a href="#-core-modules--source-map">源码导航</a> •
  <a href="#-real-robot-validation--thermal-performance">实车与温控</a> •
  <a href="#-engineering-trade-offs--lessons-learned">工程权衡</a> •
  <a href="#-quick-start">快速复现</a> •
  <a href="docs/technical-report.md">📄 完整技术报告</a>
</p>

<img src="assets/robot_hardware.jpg" alt="ROSBOT-G1-GTK 实车硬件布局与双电压实测" width="92%"/>

*晟功智能 ROSBOT-G1-GTK 实车平台：全向麦轮 + RPLIDAR 2D 激光雷达 + 低机位 MJPG 相机 + 双路独立电池监测（8.25 V / 12.0 V）*

</div>

---

## 🎯 Overview

面向 2026 年 iCAN“晟功杯”应急救援机器人挑战赛（陆地障碍物清除任务），本项目在**无独立 GPU 的树莓派 4B（8 GB）** 与**完全断网的赛场环境**下，独立设计并落地了一套端到端自主作业软件栈 **`land_clearance_real`**。

与仅验证单一功能的实验室 Demo 不同，本项目聚焦**真实多约束场景下的完整任务闭环**：将 **自主巡航定位 → 强反光灾情识别 → 2.0 cm 余量毫米级入框精停 → 定点清障 → 自主倒车返航** 串成可量化复盘的连续流程，重点解决端侧算力受限、麦轮打滑、顶灯反光与 `0.50 m/s` 严苛超速红线等典型实机工程难题。

| 关键指标 | 实车 / 容器验证结果 | 核心保障机制 |
| :---: | :---: | :--- |
| **速度安全红线** | **≤ 0.45 m/s · 0 次超速锁分** | 50 Hz 独立 `velocity_guard` 接管全车唯一 `/cmd_vel` 出口 + `0.49 m/s` 首帧急停 |
| **热管理与带宽** | **开机 ~30 °C · 稳态 ~60 °C (< 75 °C)** | V4L2 硬件 MJPG 降带宽约 **10×** + 单线程推理 + 巡航空闲期跳过视觉计算 |
| **抗反光灾情识别** | **置信度 0.792–0.994 · 十余轮全准** | 透视拉平 + 局部方差归一化 `CardMatcher` 优先 + 6 类轻量 ONNX 兜底 + 3 帧投票 |
| **极限防压线精度** | **2.0 cm 横向余量 · 残差 ≤ 1.2 cm** | 显式四车角旋转矩形校验 + 2 号远端框 **551 点激光雷达法向配准精停** |
| **全流程闭环实弹** | **112.65 s 完赛 · 0 卡弹 · 8/8/9 环** | 20 Hz 分级容错状态机 + 106 项隔离容器回归测试 + 双版本 SHA-256 离线冷备 |

<details>
<summary>📸 展开查看：比赛场地实景与三类障碍物目标实物（环靶 / 五叶旋转靶 / 三联平移靶）</summary>
<br/>
<p align="center">
  <img src="assets/field_and_targets.jpg" alt="比赛场地与三类目标实物" width="82%"/>
</p>
</details>

---

## 🏗️ System Architecture & State Machine

系统采用**“官方成熟驱动小脑 + 自研决策视觉大脑 + 50 Hz 唯一速度出口安全护栏”**的三层解耦架构。无论上层处于 Nav2 粗导航还是自研 `map` 系精调，**任何规划节点均无权直连底盘电机**；所有速度请求经 `velocity_guard` 统一审查、矢量保向限幅与三路心跳监控后，方可通过全车唯一的 `/cmd_vel` 通道输出。

<p align="center">
  <img src="assets/system_arch.png" alt="三层解耦软件架构与唯一 /cmd_vel 安全通道" width="94%"/>
</p>

上层任务决策由 20 Hz 独立壁钟状态机驱动，内置 6 项发车安全门控（标定/TF 鲜度/传感器在线/四车角在起点框/0.3 s 严停/Nav2 就绪），并在异常时支持 `skip_point` 单点安全跳点保分与 `hard_fail` 全局急停锁死：

<p align="center">
  <img src="assets/state_machine.png" alt="20 Hz 四点闭环状态机与异常安全降级" width="92%"/>
</p>

---

## 🔬 Key Technical Highlights

### 1. 低带宽采集与“去反光 + 轻量 AI”双引擎地面识别

针对 0.40 m 低机位梯形畸变与场馆顶灯强反光白斑，视觉链路先以硬件 MJPG 压缩流替代原厂 YUYV 降低 USB2 带宽约 10 倍，再执行**双引擎互补识别**：第一引擎通过单应反变换拉平图像并做局部均值/方差归一化抑制高光（`CardMatcher`）；遇跨车俯仰角公差时无缝切入单线程 6 类轻量 ONNX 模型（含 `background` 负类拒识与三组 ROI 轮换）；巡航期间（`mode=='idle'`）直接挂起图像处理，显著降低 CPU 温升。

<p align="center">
  <img src="assets/vision_pipeline.jpg" alt="双引擎地面灾情图卡识别链路" width="95%"/>
</p>

### 2. 一指宽（2.0 cm）极限防压线：四车角校验 + 551 点激光雷达精停

整车 `0.44 × 0.32 m` 停入 `0.53 × 0.38 m` 任务框，扣除 1 cm 安全缓冲后单侧仅余 **2.0 cm**。系统放弃中心点距离判定，实时校核四个物理外角顶点 $V_1 \sim V_4$ 全部在框；针对远端易漂移的 2 号框预先采集 551 个静止围挡激光点及局部法向（`box2.json`），通过五级迭代点到切线最小二乘配准（`BoxReference`）实现毫米级居中修正，并结合无 `Spin` 恢复行为树、3→4 受控右弧转向（`turn_for_four`）与末段倒车返航（`reverse_return`）彻底消除窄道蹭墙。

<p align="center">
  <img src="assets/lidar_and_box.png" alt="2号框激光雷达参考轮廓与四顶点入框余量" width="94%"/>
</p>

<details>
<summary>🗺️ 展开查看：实测 9 点位米制坐标与完整闭环行驶路径</summary>
<br/>
<p align="center">
  <img src="assets/field2_route.png" alt="Field 2 实测 9 点位坐标及闭环路径" width="64%"/>
</p>
</details>

---

## 📊 Real-Robot Validation & Thermal Performance

- **单轮全流程与低温稳态**：12 月 22 日实车以 **112.65 s** 跑通四点识别、话术发布、入框与返航；12 月 24 日优化定版连续现场调试中，**冷机启动仅约 29–30 °C，连续十余轮换图及实弹测试稳态始终维持在 60 °C 左右（约 58–62 °C），距 75 °C 自动停机红线留有超过 12 °C 的安全热裕度**。

<p align="center">
  <img src="assets/timeline_and_thermal.png" alt="112.65 s 闭环时间轴与优化后连续调试低温稳态曲线" width="95%"/>
</p>

- **多轮换图压力测试与 3 轮全流程实弹清障**：12 月 24 日在新车完成**十余轮随机换图四点+返航压力测试**（全部准确播报）及 **3 轮全流程实弹射击**——全程 **0 卡弹、双路电压达标**，**①号环形电子靶 3/3 全部命中（8 / 8 / 9 环，平均 8.33 环）**，②–④号动态靶均正常击发并观察到击倒与开环波动。

<p align="center">
  <img src="assets/real_live_results.jpg" alt="12 月 24 日实车四轮入框实拍与 ①号环靶三轮分析" width="95%"/>
</p>

---

## 🧠 Engineering Trade-offs & Lessons Learned

真实物理机器人调试中的四个关键工程取舍（详见 [完整技术报告](docs/technical-report.md)）：

1. **为什么在 EKF 中显式关闭 IMU（`use_imu=false`）？**  
   实车板载低成本陀螺仪存在明显零偏漂移，融合后反而污染航向估计；改为修正轮速里程计比例并交由 AMCL 激光定位闭环 + 2 号框 `BoxReference` 局部墙面配准后，重复入框精度显著提升。
2. **为什么不直接降分辨率，而是重写 MJPG 驱动 + 空闲跳算？**  
   原厂 YUYV 未压缩采集占满树莓派 USB2 带宽并频发内核 `-110` 超时；改用硬件 V4L2 MJPG（640×480 @ 10 fps）既保留了 640×480 细节，又将带宽直降约 10 倍；配合巡航期跳过推理，连续多轮运行 CPU 稳态压至 **~60 °C**。
3. **为什么采用“高精度定姿单发 + 预留 `Interface D`”而非在树莓派 CPU 硬跑 30 fps 动态追踪？**  
   赛制规定“每点首次上靶即锁定成绩”，无 GPU 树莓派强行并发高频目标跟踪会挤压定位与安全守卫算力。优先确保 ①号环靶 3/3 高分稳定上靶与 0 超速完赛，同时在 [vision.py](land_clearance_real/land_clearance_real/vision.py) 预留标准 JSON 视觉追踪协议，升级国产 RK3588 / Orin Nano 后可零改动合拢动态提前量拦截。
4. **为什么将纯数学/安全策略与 ROS 2 节点外壳彻底分离？**  
   把限速矢量缩放、四顶点旋转矩形判定、配置强校验与图像归一化抽离为纯 Python 模块，使得无实车硬件时 1 秒内即可在 GitHub Actions 跑完 60 项核心安全回归（隔离 ROS 2 Humble 容器完整回归达 106 项）。

---

## 🧭 Core Modules & Source Map

ROS 2 核心功能包直接置于仓库根目录，核心算法模块一键直达：

| 模块文件 | 核心职责 | 关键参数 / 设计要点 |
| :--- | :--- | :--- |
| [velocity_guard.py](land_clearance_real/land_clearance_real/velocity_guard.py) / [safety.py](land_clearance_real/land_clearance_real/safety.py) | 50 Hz 唯一 `/cmd_vel` 安全护栏 | `0.45 m/s` 矢量保向限幅、`0.49 m/s` 首帧刹停、3 帧锁停、单发布者巡检 |
| [competition_node.py](land_clearance_real/land_clearance_real/competition_node.py) | 20 Hz 四点闭环主控状态机 | 6 项发车门控、0.3 s 严停确认、`turn_for_four`、`reverse_return`、分级容错 |
| [card_matcher.py](land_clearance_real/land_clearance_real/card_matcher.py) | 第一视觉引擎：去反光模板匹配 | 单应反变换拉平 + 局部方差归一化 + 40 模板多视角匹配 |
| [ground_classifier.py](land_clearance_real/land_clearance_real/ground_classifier.py) / [vision.py](land_clearance_real/land_clearance_real/vision.py) | 第二视觉引擎与 `Interface D` 接口 | 单线程 6 类 ONNX（含 `background`）、3 组 ROI 轮换、空闲跳算 |
| [camera_mjpg_pub.py](land_clearance_real/land_clearance_real/camera_mjpg_pub.py) | 低带宽硬件 MJPG 采集节点 | V4L2 MJPG 10 fps、`BUFFERSIZE=1`、`~0.4 ms` 打包、防 USB 休眠 |
| [geometry.py](land_clearance_real/land_clearance_real/geometry.py) / [box_alignment.py](land_clearance_real/land_clearance_real/box_alignment.py) | 四车角校验与激光雷达精停 | 显式四顶点判定、551 点 `box2.json` 切线法向五级迭代最小二乘配准 |
| [scripts/onboard/bringup_match.sh](scripts/onboard/bringup_match.sh) | 车端统一启动与热保护守护 | 启动 `< 70 °C` 强检、`72 °C` 告警、`75 °C` 自动停机、SHA-256 自检 |
| [scripts/host/car_control.sh](scripts/host/car_control.sh) | 控制端远程运维 CLI | 按 MAC 自动扫描局域网 IP、一键双版本切换启动、收车与独立急停 |

<details>
<summary>📂 展开查看：完整仓库目录树</summary>

```text
ican-2026-rescue-robot/
├── .github/workflows/ci.yml      # GitHub Actions 门禁（大文件 / 隐私凭据 / 语法 / 60项核心单测）
├── land_clearance_real/          # ROS 2 Humble 核心功能包（根目录即用，支持直接 colcon build）
│   ├── config/                   # field1/field2 9点位坐标、无 Spin 行为树、box1~4.json 雷达轮廓
│   ├── land_clearance_real/      # 控制、安全守卫、双引擎视觉、激光雷达精停源码
│   ├── launch/                   # ROS 2 启动配置
│   ├── models/                   # 6 类轻量化地面灾情 ONNX 模型
│   └── test/                     # 隔离容器与纯 Python 回归测试套件
├── scripts/
│   ├── onboard/                  # 车端离线启动、热保护 (<70/72/75 °C) 与状态监控脚本
│   └── host/                     # 控制端自动寻车 IP、一键发车/收车与远程急停工具
├── docs/
│   ├── technical-report.md       # 完整版工程技术报告（Markdown）
│   ├── field-operations.md       # 赛场部署、安全发车 SOP 与异常速查手册
│   └── rules/                    # 裁判系统判分细则 V1.0 参考 PDF
├── assets/                       # 10 张轻量化展示图（2.58 MB）
├── Dockerfile                    # ROS 2 Humble 一键编译与回归测试镜像
├── LICENSE                       # Apache License 2.0
└── README.md
```

</details>

---

## 🚀 Quick Start

### Option 1: 纯 Python 10 秒运行核心安全与算法单测（零 ROS 依赖）

```bash
git clone https://github.com/kingdream-cn/ican-2026-rescue-robot.git
cd ican-2026-rescue-robot
pip install pyyaml numpy pytest

PYTHONPATH=land_clearance_real \
  pytest -v land_clearance_real/test/test_safety.py \
            land_clearance_real/test/test_mvp_50pt.py
```

### Option 2: Docker 一键复现完整 ROS 2 Humble 编译与测试

```bash
docker build -t ican-rescue-robot .
docker run --rm ican-rescue-robot
```

### Option 3: 实车 ROS 2 Humble 编译与现场部署

```bash
# 1. 在 ROS 2 Humble 工作空间编译
mkdir -p ~/ros2_ws/src && ln -s "$(pwd)/land_clearance_real" ~/ros2_ws/src/
cd ~/ros2_ws && colcon build --packages-select land_clearance_real --symlink-install
source install/setup.bash

# 2. 控制端按 MAC 自动寻车并一键启动（详见 docs/field-operations.md）
export ICAN_CAR_MAC="xx:xx:xx:xx:xx:xx"
bash scripts/host/start_car.sh      # 射击版（默认）
bash scripts/host/start_50pt.sh     # 50 分无射击保底版
bash scripts/host/stop_car.sh       # 返航停稳后安全收车
```

---

## 🔭 Roadmap (V1.0 → V3.0)

当前 V1.0 已在无 GPU 受限算力上跑通离线安全闭环；后续将复用现有 ROS 2 安全控制内核与预留的 `Interface D` 协议，向端侧 NPU 动态视觉闭环（V2.0）及复杂灾区多模态越障排障装备（V3.0）演进：

<p align="center">
  <img src="assets/evolution_roadmap.png" alt="陆地清障机器人 V1.0 到 V3.0 三代演进路线" width="95%"/>
</p>

- [x] **V1.0**：无 GPU 树莓派 4B 离线安全控制架构（50 Hz 守卫 + 20 Hz 状态机 + 双引擎抗反光视觉 + 551 点雷达精停 + ~60 °C 低温稳态 + 全流程实弹验证）
- [ ] **V2.0**：迁移国产 RK3588 / Orin Nano 端侧 NPU，激活 `Interface D` 实现 30+ fps 动态靶提前量拦截与 ①号靶偏置自标定
- [ ] **V3.0**：升级 RGB-D + 红外 + 毫米波 + 3D LiDAR 抗烟尘多模态感知、履带/足轮越障底盘与模块化排障执行机构

---

## 👤 Author & License

- **Author**：[@kingdream-cn](https://github.com/kingdream-cn) — 独立完成系统架构设计、50 Hz 安全守卫、20 Hz 状态机、双引擎抗反光视觉、551 点激光雷达精停、离线运维部署及完整工程文档。
- **Documentation**：[完整工程技术报告](docs/technical-report.md) · [现场安全操作手册](docs/field-operations.md)
- **Acknowledgements**：感谢 ROS 2 / Nav2 / OpenCV / ONNX Runtime 开源社区，以及赛事硬件平台（晟功智能 ROSBOT-G1-GTK）支持。
- **License**：基于 [Apache License 2.0](LICENSE) 开源。如果本项目的安全护栏、抗反光双引擎视觉或激光雷达精停方案对你有所启发，欢迎点亮右上角 ⭐ **Star**！
