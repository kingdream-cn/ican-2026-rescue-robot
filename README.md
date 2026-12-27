<div align="center">

# 🤖 iCAN 2026 陆地障碍物清除应急救援机器人

**Offline Autonomous ROS 2 Navigation, Anti-Glare Dual-Engine Vision & LiDAR Precision Parking on Raspberry Pi 4B**

[![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/humble/)
[![Ubuntu 22.04](https://img.shields.io/badge/Ubuntu-22.04%20LTS-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/)
[![Platform](https://img.shields.io/badge/Hardware-Raspberry%20Pi%204B%20(No%20GPU)-A22846?logo=raspberrypi&logoColor=white)](#硬件平台与约束)
[![CI](https://github.com/kingdream-cn/ican-2026-rescue-robot/actions/workflows/ci.yml/badge.svg)](https://github.com/kingdream-cn/ican-2026-rescue-robot/actions/workflows/ci.yml)
[![Tests](https://img.shields.io/badge/Regression%20Tests-106%20Passed-059669)](#实车测试与低温稳态表现)
[![License](https://img.shields.io/badge/License-Apache%202.0-1D4ED8)](LICENSE)

<p>
  <b>2026 年 iCAN 大学生创新创业大赛“晟功杯”应急救援机器人挑战赛（全国总决赛）</b><br/>
  河南科技学院 · 信息工程学院「奇点」队（入围序号 93）
</p>

<p>
  <a href="#-核心工程亮点">核心亮点</a> •
  <a href="#-系统架构与状态机">系统架构</a> •
  <a href="#-关键技术创新">关键算法</a> •
  <a href="#-实车测试与低温稳态表现">实测与温控</a> •
  <a href="#-快速部署与运行">快速上手</a> •
  <a href="docs/技术报告/2026_iCAN_应急救援机器人技术报告_河南科技学院奇点队.pdf">📄 17页完整技术报告 (PDF)</a>
</p>

<img src="assets/robot_hardware.jpg" alt="ROSBOT-G1-GTK 实车硬件布局与双电压实测" width="92%"/>

*图：晟功智能 ROSBOT-G1-GTK 实车硬件布局（左）与车尾双电压实测（右：射击 8.25 V > 7.5 V、底盘 12.0 V > 11.5 V）*

</div>

---

## 🎯 项目简介

面向突发灾害初期的断网、强光干扰与狭窄通道场景，本仓库开源了基于 **ROS 2 Humble** 与无独立 GPU 嵌入式平台（**Raspberry Pi 4B 8 GB**）构建的断网离线自治机器人软件系统 `land_clearance_real`。

针对传统竞赛作品多停留在“单点能走”或“静态能认”的孤立功能演示、一进入多约束现场便易断链失效的问题，**本系统聚焦端到端完整作业闭环，将“自主巡航定位 → 强光灾情识别 → 毫米级入框停靠 → 定点障碍清除 → 自主安全返航”贯通为可量化核验的连续流程**，在受限端侧算力下系统验证了移动机器人的环境感知、状态决策、精准控制与可靠执行能力。

<details>
<summary>📸 点击展开：查看比赛场地实景与三类障碍物目标实物</summary>
<br/>
<p align="center">
  <img src="assets/field_and_targets.jpg" alt="比赛场地与三类目标实物" width="82%"/>
</p>
</details>

---

## ✨ 核心工程亮点

| 工程维度 | 实车基线痛点 | 本系统解决方案 | 实车 / 容器量化效果 |
| :--- | :--- | :--- | :--- |
| **速度安全护栏** | 多节点直发底盘指令，切源毛刺极易突破 `0.50 m/s` 超速锁分红线 | 独立 **50 Hz `velocity_guard`** 接管全车唯一 `/cmd_vel` 出口 + `0.45 m/s` 矢量保向限幅 + `0.49 m/s` 首帧刹停 | **实车全程 0 次超速违规**；隔离容器 **106 项安全回归通过** |
| **低带宽与低温稳态** | 原厂未压缩 YUYV 占满树莓派 USB2 带宽，频发 `-110` 超时且持续升温 | 自研硬件 **MJPG 低带宽采集**（10 fps + 防休眠）+ 单线程推理 + **巡航空闲期跳过视觉计算** | USB 带宽直降约 **10 倍**，帧延迟 **91–180 ms**；**冷机 ~30 °C、多轮稳态 ~60 °C（全程 < 75 °C）** |
| **抗反光双引擎识别** | 场馆顶灯在覆膜地贴上形成强白斑，跨车相机俯仰微差易致单一算法失效 | **透视反变换 + 局部方差归一化模板匹配（`CardMatcher`）优先** + **6 类轻量 ONNX 兜底** + 3 帧投票 | 四点实测置信度 **0.792–0.994**；**十余轮随机换图播报全部准确** |
| **一指宽极限入框** | 车体 `0.44×0.32 m` 停入 `0.53×0.38 m` 框，扣安全边后**单侧仅余 2.0 cm** | **显式四车角旋转矩形校验** + 2 号远端框 **551 点激光雷达法向配准精停（`BoxReference`）** + 右弧掉头/倒车返航 | 配准中位残差门限 **≤ 1.2 cm** 抵消定位漂移；**多轮入框与倒车返航稳定** |
| **全流程实弹与冷备** | 固定枪管无调节机构、首次上靶锁分，且赛场断外网 | **0.3 s 严停确认 + 高精定姿单发** + 6 项发车门控 + 双版本 SHA-256 离线冷备包 | **112.65 s 四点闭环**；3 轮全流程实弹 **0 卡弹**，①号环靶 **3/3 命中（8 / 8 / 9 环）** |

---

## 🏗️ 系统架构与状态机

软件采用**“成熟底层驱动小脑 + 自研决策视觉大脑 + 独立安全护栏”**三层解耦架构：任何上层规划或精调模块均无权直连车轮，所有速度指令必须汇总至 50 Hz `velocity_guard` 审查限幅后，经全车唯一的 `/cmd_vel` 通道下发底盘；主控状态机以 20 Hz 独立壁钟运行，内置 `skip_point` 单点安全跳点与 `hard_fail` 全局急停分级保护。

<p align="center">
  <img src="assets/system_arch.png" alt="三层解耦软件架构与唯一 /cmd_vel 安全通道" width="94%"/>
</p>

<p align="center">
  <img src="assets/state_machine.png" alt="20 Hz 四点闭环状态机与异常安全降级" width="92%"/>
</p>

---

## 🔬 关键技术创新

### 1. 低带宽采集与“去反光 + 轻量 AI”双引擎地面灾情识别

自研 `camera_mjpg_pub` 将 USB 带宽压低约 10 倍，并采用**双引擎互补流水线**：先通过单应反变换拉平 0.40 m 低机位梯形畸变，再以局部均值/方差归一化滤除顶灯强反光白斑完成 `CardMatcher` 快速比对；遇跨车机位公差时无缝切换单线程 6 类轻量 ONNX 模型（含 `background` 负类拒识与 3 组 ROI 轮换），且巡航期（`mode=='idle'`）自动挂起图像处理与推理。

<p align="center">
  <img src="assets/vision_pipeline.jpg" alt="双引擎地面灾情图卡识别链路" width="95%"/>
</p>

### 2. 一指宽（2.0 cm）极限防压线：四车角判定与 551 点激光雷达精停

针对单侧仅 **2.0 cm** 的横向安全余量，放弃粗放的中心点距离判定，实时校核车体 4 个物理外角是否全部落入内缩任务框；在远端易漂移的 2 号框预先采集 551 个静止围挡有效点与法向（`box2.json`），通过五级迭代点到切线最小二乘配准（`BoxReference`）实现毫米级居中微调，并配套无原地盲旋（No-Spin）行为树、3→4 号点专用受控右弧转向（`turn_for_four`）与末段倒车返航（`reverse_return`）。

<p align="center">
  <img src="assets/lidar_and_box.png" alt="2号框激光雷达参考轮廓与四顶点入框余量" width="94%"/>
</p>

<details>
<summary>🗺️ 点击展开：查看赛场实测 9 点位米制坐标与完整闭环行驶路径</summary>
<br/>
<p align="center">
  <img src="assets/field2_route.png" alt="Field 2 实测 9 点位坐标及闭环路径" width="66%"/>
</p>
</details>

---

## 📊 实车测试与低温稳态表现

- **隔离容器自动化回归**：纯算法/安全模块与 ROS 2 通信外壳彻底解耦，12 月 22 日阶段性回归 **106 项核心测试全部通过**（本仓库 CI 每次提交自动运行 60 项零 ROS 依赖核心安全/几何/视觉单测）。
- **单轮闭环与全流程低温稳态**：12 月 22 日实车以 **112.65 s** 跑通四点识别、话术发布、四车角入框与自动返航；优化定版（硬件 MJPG + 单线程 + 巡航跳过推理）在 12 月 24 日连续现场调试中，**开机冷启动约 29–30 °C，连续十余轮换图与实弹测试稳态始终维持在 60 °C 左右，距 75 °C 自动停机红线留有超过 12 °C 安全热裕度**。

<p align="center">
  <img src="assets/timeline_and_thermal.png" alt="112.65 s 闭环时间轴与优化后连续调试低温稳态曲线" width="95%"/>
</p>

- **新车换图稳健性与 3 轮全流程实弹清障**：12 月 24 日在新车完成**十余轮随机换图四点+返航压力测试**（全部准确播报）与 **3 轮完整四点实弹测试**——**全程 0 卡弹、双路电压达标，①号环形电子靶 3/3 全部命中（8、8、9 环，平均 8.33 环）**，②–④号动态靶均正常击发并观察到击倒与无视觉相位同步下的误中波动，客观指明了下一代升级端侧 NPU 激活 `Interface D` 动态视觉闭环的方向。

<p align="center">
  <img src="assets/real_live_results.jpg" alt="12 月 24 日实车四轮入框实拍与 ①号环靶三轮分析" width="95%"/>
</p>

---

## 📂 仓库目录结构

```text
ican-2026-rescue-robot/
├── .github/workflows/ci.yml                 # GitHub Actions 自动门禁（大文件/安全/语法/60项核心单测）
├── assets/                                  # 轻量化网页展示图库（README 秒开加载）
├── docs/
│   ├── 技术报告/
│   │   ├── 技术报告.md                      # 17 页全国总决赛技术报告 Markdown 源码
│   │   ├── 2026_iCAN_应急救援机器人技术报告_河南科技学院奇点队.pdf
│   │   └── figures/                         # 报告 10 张 300 DPI 高清工程配图
│   ├── 现场操作手册.md                       # 实车发车与排障标准作业手册
│   ├── 现场操作大白话指南.md                 # 队友快速上手操作指南
│   └── reference/                           # 官方裁判系统判分细则 V1.0
├── src/real_robot_ws/src/land_clearance_real/
│   ├── land_clearance_real/
│   │   ├── safety.py / velocity_guard.py    # 平面矢量保向限幅 + 50 Hz 唯一 /cmd_vel 安全护栏
│   │   ├── geometry.py / box_alignment.py   # 四车角旋转矩形判定 + 激光雷达法向精停配准
│   │   ├── camera_mjpg_pub.py               # 低带宽硬件 MJPG 采集节点（单线程 ~0.4 ms 打包）
│   │   ├── card_matcher.py / ground_classifier.py / vision.py  # 双引擎抗反光识别与空闲跳算
│   │   ├── competition_node.py              # 20 Hz 四点闭环状态机、6 项发车门控与分级容错
│   │   └── configuration.py / rules.py      # 参数强校验 + 5 类灾情标准话术与靶号映射
│   ├── config/profiles/field2/              # 实测 9 点位坐标、精调标定与 box1~4.json 雷达轮廓
│   ├── models/ground_cls.onnx               # 6 类轻量化地面灾情分类模型（含 background 负类）
│   ├── launch/                              # ROS 2 实车启动文件与无 Spin Nav2 配置
│   └── test/                                # 离线隔离容器与纯 Python 自动化回归测试套件
├── runtime/                                 # 车端离线启动、热保护守护（<70/72/75°C）与自检脚本
├── tools/                                   # 控制端按 MAC 自动寻车 IP、一键启动、急停与收车工具
├── LICENSE                                  # Apache License 2.0
└── README.md
```

---

## 🚀 快速部署与运行

### 1. 本地零硬件运行核心安全与算法单元测试（推荐）

无需安装 ROS 2，在任意 Python 3.10+ 环境即可直接验证速度守卫、四车角几何判定、配置强校验与视觉预处理逻辑：

```bash
git clone https://github.com/kingdream-cn/ican-2026-rescue-robot.git
cd ican-2026-rescue-robot
pip install pyyaml numpy pytest

PYTHONPATH=src/real_robot_ws/src/land_clearance_real \
  pytest -v src/real_robot_ws/src/land_clearance_real/test/test_safety.py \
            src/real_robot_ws/src/land_clearance_real/test/test_mvp_50pt.py
```

### 2. 在 ROS 2 Humble（Ubuntu 22.04 / Raspberry Pi 4B）编译

```bash
cd src/real_robot_ws
colcon build --packages-select land_clearance_real --symlink-install
source install/setup.bash
```

### 3. 赛场一键启动与急停控制

```bash
# 通过环境变量指定小车 MAC（默认自动扫描局域网热点）
export ICAN_CAR_MAC="dc:a6:32:ea:04:df"

bash tools/start_car.sh      # 射击版一键预检发车（SHA-256 校验 + <70°C 温检 + 推理预热）
bash tools/start_50pt.sh     # 50 分无射击保底版
bash tools/stop_car.sh       # 返航结束后安全收车
bash tools/ssh_car.sh        # 快速进入车端终端（供独立急停窗口待命）
```

<details>
<summary>🛡️ 点击展开：实车现场标准化安全发车流程（SOP）</summary>

1. **上电强检**：紧固四轮麦轮螺丝；核对车尾双数显确认**底盘电压 > 11.5 V、射击电压 > 7.5 V**；逐颗装填干爽不粘手水弹；车体居中摆入起点框、四车角不压线。
2. **急停待命**：操作电脑与实车接入同一热点，独立终端预填 `kill_hard.sh` 随时待命。
3. **预检发车**：运行 `bash tools/start_car.sh` 完成完整性校验、开机温度 `< 70 °C` 强检、相机防休眠唤醒与定位自检；确认 `inside_home=True` 且 `READY in wait_start` 后输入 `go` 回车发车。
4. **规范收车**：返航停稳后执行收车命令，关机前务必 `sudo shutdown -h now` 待断网后再断总电。

</details>

---

## 🔭 演进路线（V1.0 → V3.0）

本项目当前 V1.0 完成了无 GPU 受限端侧平台下的离线安全闭环验证。后续可复用本仓库已验证的 ROS 2 安全控制内核与预留的 `Interface D` 协议，平滑向 **V2.0（国产 RK3588 / Orin Nano 端侧 NPU + 30 fps 动态靶提前量拦截）** 与 **V3.0（多模态抗烟尘感知 + 履带/足轮越障底盘 + 模块化破拆/推铲末端）** 演进：

<p align="center">
  <img src="assets/evolution_roadmap.png" alt="陆地清障机器人 V1.0 到 V3.0 三代演进路线" width="95%"/>
</p>

---

## 👥 团队成员与致谢

本项目由 **河南科技学院信息工程学院「奇点」队** 研发完成，感谢赛事主办方与 **晟功智能（SHENGGONGAI）** 提供的实车平台支持。

| 成员 | 角色定位 | 核心负责模块 |
| :---: | :--- | :--- |
| **骆裕彬** | 队长 / 系统架构与主控 | 总体软件架构、50 Hz `velocity_guard`、20 Hz 状态机、`BoxReference` 雷达精停 |
| **吴彦毅** | 视觉感知与模型算法 | `camera_mjpg_pub` 低带宽采集、`CardMatcher` 去反光匹配、6 类 ONNX 模型优化 |
| **邓念念** | 建图导航与轨迹规划 | SLAM 建图与 AMCL/Nav2 调优、无 `Spin` 行为树、右弧转向与倒车返航轨迹 |
| **沈子煜** | 硬件集成与实弹装调 | 外设 `udev` 固定绑定、双供电监测与水弹机构装调、9 点位标定及多轮实弹测试 |
| **王梦琪** | 软件测试、运维与文档 | 隔离容器 106 项回归测试、双版本 SHA-256 冷备与发车 SOP、17 页技术报告撰写 |

- **指导教师**：李国厚、林海波
- **开源协议**：本项目源码与文档基于 [Apache License 2.0](LICENSE) 开源。如果本项目的架构设计、安全守卫或去反光视觉思路对你的 ROS 2 机器人开发有帮助，欢迎点亮右上角 ⭐ **Star** 支持！
