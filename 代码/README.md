# 陆地障碍物清除（陆地清障）· iCAN「晟功杯」复赛

完成相机识别、1→2→3→4 点自主导航、指定靶射击及返航。

代码按**平台提交要求**组织成两个文件：

| 文件 | 说明 |
|---|---|
| `src.zip` | 工作空间 `src/` 目录的压缩包（**只含提交功能包** `land_clearance_mission`） |
| `run_example_mission.sh` | 平台一键启动脚本：只启动本队节点，不启动 Gazebo / 裁判 |

> 平台由主办方启动 Gazebo 世界、机器人、传感器、TF、仿真时钟、裁判与随机化；
> 平台会先 `colcon build`，再执行本脚本。**脚本里绝不能出现启动仿真或裁判的命令。**

---

## 1. 平台提交怎么做

1. 上传 `src.zip` 到「ROS 仿真平台 → 竞赛中心 → 仿真源码测评」，同时上传 `run_example_mission.sh`。
2. 代码有**两次上传机会**，取最好一次成绩；每次上传都会触发一次测评。
3. 另需上传：`.mp4` 演示视频（≤500 MB，建议 3–8 分钟、≥720P）、**PDF 技术文档**、**Word 技术文档**（各 ≤20 MB）。
4. 截止时间以竞赛中心页面为准（复赛通知为 2026-11-12 24:00）。

### run_mission.sh 做了什么

- 加载 `/opt/ros/humble/setup.bash`、官方仿真环境（只 source，不启动）和本工作空间 `install/setup.bash`；
- 启动三个本队节点：`velocity_guard`、`competition_vision`、`competition_node`；
- 任务节点以 **`feedback_mode=platform`（开环）** 运行：平台不提供命中反馈，
  射击服务返回成功后保持停稳约 1 s（真实时间）即进入下一点，**不等待命中结果**（等待会卡死整局）；
- 结束（`finish:return_start`）或不可恢复失败后，任务节点自动退出，脚本回收其余节点后退出，
  满足平台"流程走完 + 发对结束标志 + 用户节点正常退出"的判定。

### 目录结构

```text
代码/
├── src/
│   ├── land_clearance_mission/          ← 提交包（唯一进入 src.zip 的包）
│   │   ├── pictures/                    ← 10 张地面图片模板（包内，随 zip 上传）
│   │   ├── targets/                     ← 6 张靶面纹理（1–5.png、board.png，包内自带）
│   │   ├── resource/land_clearance_mission
│   │   ├── land_clearance_mission/
│   │   │   ├── competition_node.py      ← 任务状态机（含平台开环模式）
│   │   │   ├── vision.py                ← 地面图片 + 靶面标记识别
│   │   │   ├── rules.py                 ← 规则真值表（话术/靶号/限速/在框判定）
│   │   │   └── velocity_guard.py        ← 唯一 /cmd_vel 出口，合速度 ≤0.49 m/s
│   │   ├── package.xml
│   │   └── setup.py
│   └── land_clearance_practice/         ← 本地练习专用（不进入 src.zip）
│       └── practice_referee.py          ← 独立练习裁判（读 Gazebo 模型状态，仅本机）
├── run_example_mission.sh               ← 平台启动脚本（与 src.zip 一起提交）
├── start.sh                             ← 本地 Docker/容器一键启动（练习用）
├── scripts/                             ← 本地练习辅助（随机换图、接触插件、终端界面）
└── assets/point_targets/                ← 本地练习用原始候选图（包内另存了缩小版模板）
```

> 提交包里**没有任何 `/gazebo/*` 订阅**，也不依赖 `gazebo_msgs`；
> 练习裁判单独拆到 `land_clearance_practice`，只在本机练习时启动。

### 重新生成提交物

```bash
cd 复赛提交/代码
# 1) 源码包（只含提交功能包，排除缓存）
zip -r -X ../提交包/src.zip src/land_clearance_mission -x '*/__pycache__/*' '*.pyc'
# 2) 启动脚本
cp run_example_mission.sh ../提交包/run_example_mission.sh
```

---

## 2. 本地练习一键启动（不影响提交）

在宿主机终端执行：

```bash
cd '/home/cisyam/桌面/仿真比赛/复赛提交/代码'
bash start.sh
```

脚本自动启动已有容器 `ican-shoot-learning`，将代码复制到容器 `/submission_ws`，编译并启动比赛。
需要 Docker 权限和容器原有图形显示配置。若容器名不同，使用 `ICAN_CONTAINER=实际容器名 bash start.sh`。
每轮默认随机更换地面图片；重复同一场景可用 `bash start.sh --seed 1234`。

首次在宿主机运行过后，也可直接进入容器：

```bash
docker start ican-shoot-learning
docker exec -it ican-shoot-learning bash
cd /submission_ws
bash start.sh
```

依赖 `/opt/ros/humble/setup.bash`、`/opt/ican_shoot_sim/setup.bash`、colcon、OpenCV、cv_bridge、NumPy、Gazebo ROS 和 nav2_msgs。
窗口不出现时先检查容器 DISPLAY、X11 授权和显卡透传；`--headless` 仅用于无界面验证。
验证自动退出：`bash start.sh --seed 1234 --headless --exit-on-finish`。

### 本地成绩和计时

**本地练习裁判，非官方成绩。** 自动项满分 90：四点到达 40、四次射击 40、返航 10；技术文档与答辩 30 分由人工评审。
射击分来自真实子弹接触传感器与碰撞位置，不依据发射服务成功返回。首次实际命中锁定结果，错误靶号不补分。
环形靶按落点半径计分，轮靶按叶片编号，移动靶按碰撞局部坐标分区计分。

墙钟与仿真计时均从任务节点首次事件开始，包含任务等待准备阶段，完成后冻结；正式计时以平台为准。
控制合速度上限 0.49 m/s（规则上限 0.5 m/s），另有速度守卫和超速锁分。

### 本地 `--platform` 试跑

平台已启动场景时，可用 `bash start.sh --platform` 做接口联调：不随机改图、不起第二套 Gazebo、
不加载接触插件、不启动本地裁判；任务节点以 `feedback_mode=platform` 开环运行，官方分数从平台查看。
**该入口用于联调，正式成绩以指定平台为准。**

---

## 3. 接口一览

核心输入：`/camera/image`、`/camera/camera_info`、`/odom`、`/scan`、`/tf`、`/clock`。
核心输出：经守卫发布 `/cmd_vel`；按规则发布 `/referee/detections`、`/referee/current_target`、
`/referee/finish`（`finish:return_start`），调用 `/shooter/shoot`（`std_srvs/Trigger`）。

关键约束（来自裁判细则与平台官方回复）：

- 识别话术必须包含官方匹配关键词（"已识别到坍塌废墟"等），且要在进入任务点**之前**发布；
- 到达判定：整车进入任务点；返航判定：车中心落在原点 0.55×0.40 m 矩形内；
- 射击：每点不限次数，**首次命中即锁定**；平台**不提供命中/击倒反馈**；
- 线速度 ≤0.5 m/s，超速锁定后续计分；禁止使用 `/gazebo/*` 获取场景数据；
- 整局硬超时 300 s（从脚本启动起算）。

---

## 4. 识别与导航方案

识别采用边界透视矫正与归一化互相关，SIFT/RANSAC 作为补充；导航采用固定场景航点与里程计闭环，
接近点位后低速精调；移动与旋转靶依据相机观测预测拦截，停稳后射击。
适用当前规则固定场景，不宣称能够适应任意未知地图。

> 注意：平台每局会随机地面图种类顺序、靶位物理排布与全局亮度（0.6–1.0），
> 已按"读号不背位置"的方式实现；提交前若修改阈值，请在本机先回归 `wrong_category` 情况。