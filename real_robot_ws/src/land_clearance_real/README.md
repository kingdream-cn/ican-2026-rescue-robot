# land_clearance_real 安全基础与第二阶段接口接入

基线：团队仓库 `main` 的 `eb49e47`，只引用 `代码/src/land_clearance_mission/` 与 `docs/2_迁移方案与接口约定.md` v1.3。原仿真包不作修改。

## 本阶段交付

- `setup.py` 使用 `find_packages()`，安装 config、models、launch；无 Gazebo 依赖。
- 主控启动处于 `wait_start`，必须经 `/mission/start`（`std_srvs/Trigger`）人工确认。配置、定位、停稳、雷达、守卫或 Nav2 未就绪则拒绝发车；重复调用不会重启任务。
- 位置只取非阻塞 `map → base_footprint` TF；失效立即清空位姿并停车，绝不退回 `/odom.pose`。里程计仅提供速度及停稳信息，消息接收与原始时间戳均检查。
- 按车体四个实际顶点、几何中心偏移、任务框旋转和内缩余量检查入框；返航同样检查。去除中心入框替代及停稳三倍放宽，要求严格连续停稳0.3秒。接收间隔或消息时间戳间隔达到0.4秒时重新累计；重复、倒退或无效时间戳清空停稳证据，单帧数据不能靠等待变成连续停稳证据。
- 速度守卫统一输入 `/cmd_vel_nav` 和 `/mission/manual_cmd_vel`，唯一输出 `/cmd_vel`，合速度上限0.45 m/s。实测达到0.49 m/s或非有限时，首帧回调立即发布零速度；连续3帧异常才永久锁停。
- 切模式清空旧命令，同模式心跳不清缓存；超时或制动后旧命令不能恢复。禁止关闭其他速度发布者检测。
- 主控没有强射、降级补射、识别时盲倒车或无雷达继续行驶分支。超时停车跳点；底层故障终止。精调必须有新鲜雷达及保守全向净空，否则保持停车。
- Nav2回调绑定目标序号与Future；执行请求绑定Future、点位和token，发请求前扣预算，失败或迟到不返还。返航与结束消息防重复。

## 阶段边界

这是安全骨架，**不是已完成真机四点任务的程序**。本阶段没有移植仿真瞄准算法，也不提供实际击发决策；`aim` 只保持停车等待，超时记录跳点。`dry_run=false` 明确拒绝启动。`request_dry_action()` 是后续接入的受限回调接口，目前没有任何状态调用它，离线测试仅连接内存假服务。

第二阶段已有地面ONNX接口与不击发启动入口，仍需接入王的真实模型、吴的算法、骆的实测配置，以及独立核验过的实车执行服务。`bringup_match.sh --live` 明确拒绝，不应拿此骨架直接比赛。服务受理不会被标记为命中或得分；跳过点也不会伪造识别或声明。

`config/*.yaml` 是从 main 接口约定提取的占位示例，保留 `calibrated: false`。本阶段对空跑也采取保守门限：未完成点位标定时拒绝 `/mission/start`，不能仅为通过检查把它改成true。标定坐标、框尺寸和车体尺寸由骆负责实测确认。跳点的现场裁判规则仍按团队TBD事项核对。

## 开发顺序和验收

1. 查看 `configuration.py`、`geometry.py`，理解配置校验与四顶点判定；先运行其离线测试。
2. 查看 `safety.py` 的纯Python策略，再查看 `velocity_guard.py` 的ROS回调；验证首帧制动和模式切换。
3. 查看 `competition_node.py` 的 `/mission/start`、`read_map_pose()` 和 `health_error()`，核对人工门与反馈失联停车。
4. 用 `test_ros_adapter.py` 注入TF失联、旧里程计、迟到Future和超时；不得接真实执行模块进行此组测试。
5. 先完成下述Humble容器验证，再在车上按官方平台检查流程核对话题与QoS，完成实车不发射验收；避免官方任务、恢复行为或速度平滑器同时直发 `/cmd_vel`。

在已配置 ROS 2 Humble 的开发环境中：

```bash
cd real_robot_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select land_clearance_real
source install/setup.bash
python3 -m pytest -q src/land_clearance_real/test
```

仅启动本队安全节点的入口（不是硬件、视觉和Nav2一键启动）：

```bash
ros2 launch land_clearance_real safety.launch.py
```

它保持等待人工发车，默认占位配置会拒绝发车。完成全部标定并核验现场后，人工服务的接口形式为：

```bash
ros2 service call /mission/start std_srvs/srv/Trigger '{}'
```

人工门返回成功表示允许开始导航，不代表识别、执行或得分已完成。

## 验证记录

93项离线测试通过，覆盖合速度、首帧立即制动、三帧锁停、切模式旧命令、严格停稳、非阻塞TF、四顶点、发车门、迟到回调与返航幂等。新增8例验证里程计中断恢复、单帧等待、接收时钟与消息时间戳间隔，以及重复和倒退时间戳。ROS回调测试通过内存假发布器和假Future执行，不启动硬件或连接实际射击服务。

无ROS环境下，53项纯Python测试通过，ROS适配测试模块在导入任何ROS消息前由 `pytest.importorskip('rclpy')` 明确跳过（1个模块跳过）。这只表示无ROS CI可运行，不能当作ROS回调测试通过；后者必须在ROS环境运行。

本机 `colcon build` 成功，安装后的嵌套 `algo` 子包可导入；隔离的本地ROS网络（domain 197，仅localhost）待机检查确认所有速度输出为零、只有一个 `/cmd_vel` 发布者、真实 `/mission/start` 服务拒绝未标定配置。

2026-12-22已在 Ubuntu 22.04、ROS 2 Humble、Python 3.10.12、x86_64 的Docker容器中完成构建及93项测试，失败0项、跳过0项。安装后的两个节点入口和launch参数检查通过；真实ROS图待机检查收到20帧零速度，确认只有一个 `/cmd_vel` 发布者，未标定配置的 `/mission/start` 被拒绝；`dry_run=false` 启动被安全互锁拒绝。

在仓库根目录复跑（需要Docker，首次构建需联网下载官方镜像与依赖）：

```bash
bash real_robot_ws/src/land_clearance_real/test/verify_humble.sh
```

脚本固定官方Humble镜像摘要，只读挂载源码，在临时目录构建。验证容器禁用外部网络，仅使用本地ROS domain 197，不映射硬件。终端打印结果目录，其中包含 `PASSED`、`pytest-results.xml`、`ros-smoke.json`、环境及源码SHA256记录和构建日志；不会向仓库写入构建产物。镜像留在本机供复跑使用。

Humble容器验证已完成；ARM64实车环境、实际制动距离、导航和硬件接口仍待验收，不能将容器测试通过描述成真机比赛通过。构建、缓存和日志不提交仓库。

## 第二阶段：地面识别与不击发启动

已基于骆提供的原车备份核对接口，原始文件只读参考、不上传仓库：

| 原始资料 | SHA256 |
|---|---|
| `ros2_ws_src_20261222.tar.gz` | `b9b98d345658cf7e5ae0df358a750fc11983606123f21712c05c5e6266595963` |
| `icar_logs_scripts_20261222.tar.gz` | `37255113ebf911d7b84393f700efecdccdaedf44a469bc90191653c9526a4c03` |

### 实现范围

- `ground.py`：按原始 `mono8/rgb8/bgr8` 编码解码，处理行填充；默认地面ROI为 `x=[.10,.90], y=[.45,.95]`，线性缩放224×224，float32归一化与NCHW，类别顺序及有效票门槛遵循接口B。
- `ground_vision`：单线程CPU ORT会话、禁自旋；图像订阅BestEffort深度1；`idle` 不解码推理，请求切换清旧帧，相同请求心跳保留新帧；请求失联0.5秒丢帧。仅用相机原始时间戳，重复、未来、超过0.35秒或推理后过期的帧不能投票。同一帧只发布一次。未提供模型时空结果拒识。
- `dry_match.launch.py`：复用原车 `platform.launch.py` 的底盘、雷达、相机、TF、EKF和语音；独立组织地图、AMCL、Nav2节点，控制器和行为节点统一输出 `/cmd_vel_nav`，仅本队守卫发布 `/cmd_vel`。不启动原车任务、执行驱动或速度平滑器。行为树仅规划与跟踪，无旋转、后退等运动恢复。自动初始位姿关闭，需操作员核验定位。
- `bringup_match.sh --dry-fire`：先校验文件、软件包、空闲ROS图和单实例锁，再启动；原车参数不改写，运行用的临时导航YAML退出时删除。本队或导航关键节点退出时关闭整套launch。保持 `/mission/start` 人工门，不会自动发车；不提供真实击发后端。

### 车端准备和操作

先按团队操作卡确认车辆状态，明确设置 `ROS_DOMAIN_ID` 为本车分配值，并由操作员停止旧栈。本脚本要求当前ROS域没有其他节点，不会替操作者终止进程。**原车 `start.sh --no-run` 仍会启动 `dry_run=false` 执行驱动，不能作为本队空跑入口。**

车端在团队仓库根目录构建（先安装依赖；ARM64 CPU onnxruntime由王的离线包提供，测试用的onnx图生成器无需装上车）：

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
cd real_robot_ws
colcon build --symlink-install --packages-select land_clearance_real
source install/setup.bash
```

设置三个现场确认过的绝对路径；不直接使用备份中的参考车地图或本包占位坐标：

```bash
bash scripts/bringup_match.sh --dry-fire \
  --map /实际路径/现场地图.yaml \
  --nav-params /实际路径/nav2_params.yaml \
  --config-dir /实际路径/本队配置目录 \
  --check
```

`--check` 只查文件、依赖和ROS图，不启动硬件。核对通过后删除 `--check` 才启动；有已对齐模型时追加 `--model /绝对路径/ground_cls.onnx`。无模型可以待机检查，但不会识别成功。独立测试视觉时也可 `ros2 run land_clearance_real ground_vision --ros-args -p model_path:=/绝对路径/ground_cls.onnx`，不要与整套launch重复启动。

启动后检查 `ros2 topic info /cmd_vel --verbose`：唯一发布者应为 `velocity_guard`；检查 `/mission/speed_status` 无异常、定位与现场一致。占位配置保持拒绝发车；实测标定与所有安全门通过后才由现场操作者调用 `/mission/start`。退出用Ctrl+C，并确认实际停稳；进程退出后的硬件看门狗制动仍需现场验证。

### 未完成项与验收边界

真实 `ground_cls.onnx`、3图预处理对齐及实拍分类准确率待王提供模型与骆提供数据；缺失模型不会生成假结果。备份的相机标定文件可供后续适配参考，仍需运行态CameraInfo核验。9×9码、环靶检测、靶心一次去畸变与吴的算法尚未接入；`ring/markers` 请求明确返回空结果，不声称完整视觉已完成。实测地图、9点、车体尺寸和任务框参数仍待确认。

本轮的合成像素、合成ONNX与回调故障注入只验证接口和拒识行为，不代表真实场景识别准确率。完整Nav2运行、ARM64时延、单点导航认图和真机停车效果均待现场验收；当前主控仍会在目标处理等待超时后跳点。

第二阶段验证：Humble容器构建及148项测试通过、0跳过；包含真实CPU ORT加载合成ONNX、launch动作结构与回调故障注入。去除ROS导入路径后91项纯测试通过、3个ROS依赖模块跳过。隔离ROS图确认无模型返回空结果、相机时间戳及请求上下文透传，视觉节点不发布底盘速度；第一阶段待机与人工发车门检查继续通过。原车备份的Nav2参数与本队参数适配器可兼容解析，但这不等于Nav2实车运行通过。
