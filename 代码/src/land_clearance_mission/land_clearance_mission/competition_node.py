# 本节点是 iCAN 陆地清障比赛的主控状态机：按 1->2->3->4->home 顺序跑四个任务点，
# 每进入一个任务点之前都会先用相机识别目标，再瞄准、射击、等待命中证据
"""1 -> 2 -> 3 -> 4 -> home, with recognition before entering each point."""
# JSON：用于话题消息的序列化/反序列化（视觉结果、事件、裁判反馈都是 JSON 字符串）
import json
# math：atan2、hypot、cos/sin、sqrt 等，用于位姿与弹道几何计算。
import math
# time：time.monotonic() 取单调墙钟，不受仿真时钟影响，用于超时与节流。
import time

# ROS 2 Python 客户端入口。
import rclpy
# 捕获“外部要求关闭”的异常，正常退出时不再往外抛。
from rclpy.executors import ExternalShutdownException
# Clock/ClockType：单独建一个稳定时钟给 50 Hz 控制定时器用。
from rclpy.clock import Clock, ClockType
# Node：ROS 节点基类，提供参数、发布/订阅、定时器、日志等能力。
from rclpy.node import Node
# ActionClient：导航这类“带目标/反馈/结果”的异步动作客户端。
from rclpy.action import ActionClient
# 传感器类话题推荐的 QoS（尽力而为、队列较小），给里程计/图像/激光用。
from rclpy.qos import qos_profile_sensor_data
# 导航动作的终态枚举（SUCCEEDED 等），判断 Nav2 是否成功到点。
from action_msgs.msg import GoalStatus
# PoseStamped：带坐标系的位姿（发给 Nav2）；Twist：线/角速度（手控底盘）。
from geometry_msgs.msg import PoseStamped, Twist
# Odometry：里程计消息，提供车辆世界系位姿与实测速度。
from nav_msgs.msg import Odometry
# Nav2 的到点动作类型，navigation_mode='nav2' 时用它做规划避障。
from nav2_msgs.action import NavigateToPose
# CameraInfo：相机内参；LaserScan：单线激光雷达扫描。
from sensor_msgs.msg import CameraInfo, LaserScan
# String：通用字符串消息，本节点几乎所有话题都用它承载 JSON。
from std_msgs.msg import String
# Trigger：无参请求 + success/message 响应的简单服务，射击服务就用它。
from std_srvs.srv import Trigger
# 说明：ContactsState（gazebo_msgs）只在本地练习的 contacts 模式下按需导入，
# 平台提交包不依赖 gazebo_msgs，也不会订阅任何 /gazebo/* 话题。
# TF 缓冲与监听器：查询相机相对里程计坐标系的位姿。
from tf2_ros import Buffer, TransformListener
# 工程内规则模块：任务点坐标、播报短语、目标名映射，以及几何辅助函数。
from .rules import POINTS, PHRASES, TARGET_NAMES, target_id, inside_point, wrap, limit_planar


def yaw_of(q):
    # ROS 位姿用四元数表达三维旋转；地面控制只需要绕 z 轴的 yaw。
    # 标准公式：先算 2(w·z + x·y)，再算 1-2(y²+z²)，atan2 得偏航角。
    return math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))


class CompetitionNode(Node):
    def __init__(self):
        # 节点名 land_competition，供日志与 ros2 node list 识别。
        super().__init__('land_competition')
        # 是否强制要求裁判系统订阅者存在（否则就绪阶段会一直等待）。
        self.declare_parameter('require_referee', False)
        # 命中反馈来源：
        #   contacts = Gazebo 接触话题（本地练习，需要 prepare_contact_world.py）
        #   judge    = 外部适配的 /mission/judge_hit（仅当平台确实发布时）
        #   platform = 平台开环模式：官方明确不提供命中反馈，射击受理后按流程推进
        self.declare_parameter('feedback_mode', 'contacts')
        # 平台开环模式下，射击服务返回成功后保持停稳的真实时间（官方建议约 1 s）。
        self.declare_parameter('post_shot_settle_sec', 1.0)
        # 每个点连续射击几发：平台不反馈命中，多发几发提高“任务定稿/命中”的概率
        # （规则：每点不限次数、首次命中即锁定，后续命中不改变成绩）。
        self.declare_parameter('shots_per_point', 1)
        # 结束后是否让节点自行退出（平台要求"发完结束标志且节点正常退出"）。
        self.declare_parameter('exit_after_finish', False)
        # 不可恢复失败后是否让节点自行退出（平台建议主动结束，别卡到 300 s 硬超时）。
        self.declare_parameter('exit_on_failure', False)
        # 发布 finish 后/失败后，留给消息投递与 ROS 关闭的短暂保持时间（真实秒）。
        self.declare_parameter('exit_hold_sec', 1.0)
        # 停稳判定阈值（平台 odom 有残余/噪声时适当放宽）。
        self.declare_parameter('stop_speed_tol', 0.03)
        self.declare_parameter('stop_rotation_tol', 0.06)
        # 瞄准阶段超时（按仿真时间计）：到点后最多瞄这么久（仿真秒），超时强制开火。
        # 用仿真时间而不是墙钟，避免平台 RTF 偏低时“仿真里还没对准就被强制开火”。
        self.declare_parameter('aim_timeout_sim', 8.0)
        # 精调容差（平台低 RTF 下适当放宽，避免原地振荡）。
        self.declare_parameter('fine_position_tol', 0.012)
        self.declare_parameter('fine_yaw_tol', 0.012)
        # 返航只要求车中心落在 0.55x0.40 框内，允许更宽的容差。
        self.declare_parameter('home_position_tol', 0.10)
        self.declare_parameter('home_yaw_tol', 0.06)
        # 激光数据缺失多久后允许降级为“无雷达慢速走”。
        self.declare_parameter('scan_grace_sec', 2.0)
        # 平台模式下降级继续：单个任务点失败不再终止整局，而是补声明/补射后继续。
        self.declare_parameter('degrade_on_failure', False)
        # 射击服务调用到命中之间的预估延迟，用于运动目标提前量补偿。
        self.declare_parameter('service_latency_sec', 0.10)
        # 开局等待秒数，给仿真世界、控制器、相机留出就绪时间。
        self.declare_parameter('start_delay_sec', 3.0)
        # 单个任务点允许的最大射击次数，超过即判失败（避免无限补射刷分）。
        self.declare_parameter('maximum_shots_per_point', 3)
        # 导航模式：waypoints=自写闭环走点（默认），nav2=用 Nav2 规划。
        self.declare_parameter('navigation_mode', 'waypoints')
        # 读回导航模式参数并转成字符串，便于后续比较。
        self.navigation_mode = str(self.get_parameter('navigation_mode').value)
        # 参数校验：只接受两种合法导航模式，否则直接抛错，避免带错配置运行。
        if self.navigation_mode not in ('waypoints', 'nav2'):
            raise ValueError('navigation_mode must be waypoints or nav2')
        # 读回命中反馈模式。
        self.feedback = str(self.get_parameter('feedback_mode').value)
        # 校验：平台没有命中反馈，必须允许 platform 开环模式。
        if self.feedback not in ('contacts', 'judge', 'platform'):
            raise ValueError('feedback_mode must be contacts, judge or platform')
        # 开环模式下射击后的停稳/缓冲时间（真实秒）。
        self.post_shot_settle = float(self.get_parameter('post_shot_settle_sec').value)
        # 每个点连续射击的发数（平台模式建议 2）。
        self.shots_per_point = max(1, int(self.get_parameter('shots_per_point').value))
        # 结束后自动退出与失败后自动退出的开关、保持时间。
        self.exit_after_finish = bool(self.get_parameter('exit_after_finish').value)
        self.exit_on_failure = bool(self.get_parameter('exit_on_failure').value)
        self.exit_hold = float(self.get_parameter('exit_hold_sec').value)
        self.stop_speed_tol = float(self.get_parameter('stop_speed_tol').value)
        self.stop_rotation_tol = float(self.get_parameter('stop_rotation_tol').value)
        self.aim_timeout_sim = float(self.get_parameter('aim_timeout_sim').value)
        self.fine_position_tol = float(self.get_parameter('fine_position_tol').value)
        self.fine_yaw_tol = float(self.get_parameter('fine_yaw_tol').value)
        self.home_position_tol = float(self.get_parameter('home_position_tol').value)
        self.home_yaw_tol = float(self.get_parameter('home_yaw_tol').value)
        self.scan_grace = float(self.get_parameter('scan_grace_sec').value)
        self.degrade_on_failure = bool(self.get_parameter('degrade_on_failure').value)
        # 最近一次发布非零速度的墙钟时刻：用于“已命令停车”的兜底停稳判定。
        self.last_motion_wall = time.monotonic()
        # 本点是否已经向裁判发过点位声明（降级时保证顺序完整）。
        self.declared_point = None
        # 降级次数上限，防止无限降级。
        self.degraded_points = 0
        # 瞄准开始时刻（墙钟与仿真时间各记一份）。
        self.aim_at = time.monotonic()
        self.aim_at_sim = 0.
        # RTF 估计（仿真秒/墙钟秒），用于把仿真超时折算成墙钟兜底。
        self.rtf_est = 1.0
        self.rtf_samples = []
        self.rtf_last_wall = 0.
        # 激光缺失起始时刻 / 障碍持续时刻。
        self.scan_missing_since = None
        self.obstruction_since = None
        # 记录节点是否已经请求关闭，避免重复 shutdown。
        self.shutdown_requested = False
        # done 状态下是否已重发过一次 finish。
        self.finish_republished = False
        # TF 缓冲：缓存各坐标系之间的变换，供后续查询相机高度用。
        self.tf = Buffer()
        # TF 监听器绑定本节点，开始持续接收 /tf、/tf_static。
        self.listener = TransformListener(self.tf, self)
        # Nav2 到点动作客户端，绑到标准动作名 /navigate_to_pose。
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        # 射击服务客户端：调用 /shooter/shoot（Trigger 类型）请求发射一发子弹。
        self.shooter = self.create_client(Trigger, '/shooter/shoot')
        # 手控速度发布器：发布 Twist 直接驱动/刹停车体（自写走点模式下使用）。
        self.cmd = self.create_publisher(Twist, '/mission/manual_cmd_vel', 10)
        # 控制模式广播：告诉下层当前是 nav/manual/stop，供底盘节点切换策略。
        self.mode = self.create_publisher(String, '/mission/control_mode', 10)
        # 视觉请求发布：向视觉节点要“地面识别/环靶/标记”等指定模式的检测结果。
        self.vision_request = self.create_publisher(String, '/mission/vision_request', 10)
        # 把识别到的目标种类上报给裁判系统。
        self.detections = self.create_publisher(String, '/referee/detections', 10)
        # 向裁判系统声明“本任务点准备打哪个目标”。
        self.declaration = self.create_publisher(String, '/referee/current_target', 10)
        # 全部点位完成后发送完赛声明给裁判系统。
        self.finish = self.create_publisher(String, '/referee/finish', 10)
        # 事件流发布器（队列 50）：记录状态、识别、命中、失败等全过程证据。
        self.events = self.create_publisher(String, '/mission/events', 50)
        # 订阅里程计：拿世界系位姿与实测速度，用传感器 QoS。
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        # 订阅相机内参：用于针孔模型换算像素与角度。
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_camera_info, qos_profile_sensor_data)
        # 订阅激光雷达：走点途中做前方障碍急停保护。
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        # 订阅视觉识别结果（JSON 字符串）。
        self.create_subscription(String, '/mission/vision', self.on_vision, 10)
        # 订阅速度安全状态：peak/emergency，超限时触发失败保底。
        self.create_subscription(String, '/mission/speed_status', self.on_speed, 10)
        # 订阅子弹生成通知：确认射击服务真的生成了子弹。
        self.create_subscription(String, '/shooter/shot', self.on_spawn, 10)
        # 订阅裁判判命中话题（judge 模式下使用）。
        self.create_subscription(String, '/mission/judge_hit', self.on_judge_hit, 10)
        # 为每个任务目标订阅其专属碰撞话题（仅本地 contacts 模式使用）。
        # 平台模式不订阅、也不导入 gazebo_msgs：提交包完全不含 /gazebo 相关依赖。
        if self.feedback == 'contacts':
            from gazebo_msgs.msg import ContactsState
            for point, name in TARGET_NAMES.items():
                # 用默认参数 p=point 固化循环变量，避免闭包捕获到最后一个点。
                self.create_subscription(ContactsState, '/land_clearance/contacts/' + name,
                                         lambda m, p=point: self.on_contact(p, m), qos_profile_sensor_data)
        # 核心状态变量：当前任务点号、请求批次 token、状态机状态。
        self.point, self.token, self.state = 1, 0, 'ready'
        # 车辆位姿、位姿更新时刻、相机内参（k 矩阵关键项）。
        self.pose, self.odom_at, self.camera = None, 0., None
        # 位姿历史：(时间戳, yaw) 列表，用于按曝光时刻插值航向。
        self.pose_history = []
        # 最新视觉结果、地面识别投票历史。
        self.vision, self.history = None, []
        # 记录节点启动时刻，用于开头等待与总耗时统计。
        self.boot = self.now()
        # 记录当前状态开始时刻，用于各阶段独立超时。
        self.state_at = self.boot
        # 墙钟时刻，配合 time.monotonic() 做“不依赖仿真时钟”的兜底超时。
        self.wall_at = time.monotonic()
        # 节点启动墙钟时刻：即使平台没转发 /clock，也能超时退出而不是空等。
        self.wall_boot = time.monotonic()
        # 是否已经看到过非零仿真时钟。
        self.clock_seen = False
        # 当前导航目标句柄与结果 future。
        self.active_goal, self.nav_future = None, None
        # 当前识别出的目标类别及其对应目标 ID。
        self.category, self.selected_id = None, None
        # 旋转叶片靶选择的过靶窗口（+1 左侧 / -1 右侧）。
        self.wheel_intercept = None
        # 地面识别投票列表、最近一帧地面识别的时间戳（去重用）。
        self.recognition_votes, self.last_ground_stamp = [], None
        # 停车稳定时刻、上一帧运动目标位置（用于估计横向速度）。
        self.settled_at, self.previous_target = None, None
        # 本点已射击数、当前子弹名、是否已确认生成、是否已判定命中。
        self.shots, self.bullet, self.spawned, self.hit = 0, None, False, False
        # 已收到的子弹生成名字集合（可能在服务返回前就到了）。
        self.spawn_names = set()
        # 服务尚未返回时先到的碰撞消息缓存。
        self.pending_contacts = []
        # 服务尚未返回时先到的裁判命中消息缓存。
        self.pending_judge = []
        # 各任务点结果记录、全程峰值速度。
        self.results, self.peak = [], 0.
        # 最新激光扫描与其接收时刻。
        self.scan, self.scan_at = None, 0.
        # 上一次视觉请求的键与时间，用于防止同批次重复发送请求。
        self.last_request, self.last_request_at = None, 0.
        # 控制定时独立于 /clock 发布频率；位姿/图像仍按各自 ROS 时间对齐。
        self.control_clock = Clock(clock_type=ClockType.STEADY_TIME)
        # 用稳定时钟创建 20 ms（50 Hz）定时器，仿真时钟抖动不影响控制节奏。
        self.create_timer(.02, self.tick, clock=self.control_clock)
        # 发出 ready 事件，声明采用拦截 v5 + 摩擦反馈实现，并强调 0.49 m/s 限速。
        self.event('ready', message='Camera recognition; four points; 0.49 m/s norm limit.',
                   implementation='intercept-v5-friction-feedback')

    def now(self):
        # 返回 ROS 时钟当前秒数（纳秒转秒），全节点统一用它做仿真时间。
        return self.get_clock().now().nanoseconds * 1e-9

    def event(self, kind, **data):
        # 统一事件结构：事件类型 + 当前任务点 + 时间 + 调用方附加字段。
        out = {'event': kind, 'point': self.point, 'time': self.now(), **data}
        # 以 JSON 发出事件（ensure_ascii=False 保留中文），供裁判/回放消费。
        self.events.publish(String(data=json.dumps(out, ensure_ascii=False)))
        # 同时写日志，方便现场直接看时间线。
        self.get_logger().info(json.dumps(out, ensure_ascii=False))

    def transition(self, state):
        # 状态转换统一重置计时和停车稳定时间，每个阶段能独立超时。
        # 更新状态名与进入时刻（state_at 用于各状态 age 超时判断）。
        self.state, self.state_at = state, self.now()
        # 重置墙钟计时，作为仿真时钟失步时的兜底。
        self.wall_at = time.monotonic()
        # 清空“已停车稳定”时刻，避免上一状态残留影响本状态判断。
        self.settled_at = None
        # 重置播报去重标志（announce 状态只播报一次）。
        self.announcement_logged = False
        # 进入瞄准状态时记录起点，供“瞄准超时强制开火”使用。
        if state == 'aim':
            self.aim_at = time.monotonic()
            self.aim_at_sim = self.now()
        # 广播状态变化事件。
        self.event('state', state=state)

    def fail(self, reason):
        """失败入口：平台模式可降级继续，其余情况直接终止整局。"""
        # 已经是终态就直接返回，避免重复失败/覆盖已完成结果。
        if self.state in ('failed', 'done'):
            return
        # 不可恢复的底层故障（没时钟/没里程计/没相机/没射击服务/超速守卫）
        # 降级也没有意义，直接终止。
        text = str(reason).lower()
        unrecoverable = any(key in text for key in
                            ('odometry', '/clock', 'camera_info', 'shooter/shoot service',
                             'guard', 'invalid judge feedback'))
        if (self.degrade_on_failure and self.feedback == 'platform'
                and self.state not in ('ready',) and not unrecoverable
                and self.pose is not None):
            self.degrade(reason)
            return
        self.hard_fail(reason)

    def hard_fail(self, reason):
        """终止整局：取消导航、停车、进入 failed（随后按参数退出）。"""
        if self.state in ('failed', 'done'):
            return
        # 若还有正在执行的导航目标，异步取消它，防止车还在乱跑。
        if self.active_goal is not None:
            self.active_goal.cancel_goal_async()
        # 切到 failed 状态并重置计时。
        self.transition('failed')
        # 发布空 Twist（零速度）立即刹停车体。
        self.send_cmd(Twist())
        # 广播 stop 模式，让底盘也进入停止策略。
        self.mode.publish(String(data='stop'))
        # 记录失败事件与原因，并带峰值速度便于复盘。
        self.event('failed', reason=reason, peak_speed=self.peak)

    def degrade(self, reason):
        """平台模式降级：本点失败但不终止整局，保持裁判消息顺序后继续下一点。

        做法：先补发本点 shoot_N 声明（保证 1..4 顺序完整），再尝试补射一发，
        随后按正常流程推进到下一个任务点或返航。单个点失分远好于整局 0 分。
        """
        # 防止无限降级：同一局最多降级 6 次（四个点 + 余量）。
        self.degraded_points += 1
        if self.degraded_points > 6:
            self.hard_fail('Too many degraded steps: ' + str(reason))
            return
        self.event('degraded', reason=reason, state=self.state, point=self.point,
                   degraded_count=self.degraded_points)
        # 取消尚未完成的导航目标并停车。
        if self.active_goal is not None:
            try:
                self.active_goal.cancel_goal_async()
            except Exception:
                pass
            self.active_goal = None
        self.send_cmd(Twist())
        self.mode.publish(String(data='stop'))
        # 保证裁判侧点位顺序：本点若还没声明过 shoot_N，这里补一次。
        if self.declared_point != self.point:
            message = f'shoot_{self.point}'
            self.declaration.publish(String(data=message))
            self.get_logger().info('published /referee/current_target: ' + message + ' (degraded)')
            self.declared_point = self.point
        # 射击服务可用就补射一发（首个命中即锁定，打中算赚，打不中也不影响后续），
        # 然后沿用正常流程推进；服务不可用则直接推进。
        self.token += 1
        self.vision, self.previous_target = None, None
        self.shots = 0
        if self.shooter.service_is_ready():
            self.fire(0., 0.)
        else:
            self.complete_point()

    def on_odom(self, msg):
        # 取位置部分（x/y）。
        p = msg.pose.pose.position
        # 更新世界系位姿三元组 (x, y, yaw)，yaw 由四元数解算。
        self.pose = (p.x, p.y, yaw_of(msg.pose.pose.orientation))
        # 把消息头时间戳（秒 + 纳秒）合并成浮点秒，用于视觉时间对齐。
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        # 记录 (时间戳, yaw) 到历史，供按曝光时刻插值航向。
        self.pose_history.append((stamp, self.pose[2]))
        # 只保留最近 100 条，防止内存无限增长。
        self.pose_history = self.pose_history[-100:]
        # 记录本次里程计更新时刻，用于判断数据是否新鲜。
        self.odom_at = self.now()
        # 合成水平速度大小（x/y 矢量模），用于停车判定与限速监控。
        self.measured_speed = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)
        # 取角速度绝对值作为旋转量，用于判断是否停稳。
        self.measured_rotation = abs(msg.twist.twist.angular.z)
        # 保留带符号的 yaw 角速度，供转向摩擦补偿判断车是否真的在转。
        self.yaw_rate = msg.twist.twist.angular.z

    def on_camera_info(self, msg):
        # 从 3x3 内参矩阵 K 取关键项：fx(k[0])、fy(k[4])、cx(k[2])、cy(k[5])。
        # 这是针孔模型的核心参数：fx/fy 为焦距（像素），cx/cy 为主点（像素）。
        self.camera = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def on_scan(self, msg):
        # 保存最新激光扫描及到达时刻，用于时效判断与障碍测距。
        self.scan, self.scan_at = msg, self.now()

    def on_speed(self, msg):
        # 解析底盘速度监控 JSON。
        data = json.loads(msg.data)
        # 持续记录峰值速度（复盘与实际限速是否合规用）。
        self.peak = max(self.peak, data['peak'])
        # 一旦触发紧急限速保护，立即判失败并停止发送后续得分事件。
        if data['emergency']:
            self.fail('Measured-speed guard tripped; no further score events are sent.')

    def request(self, mode):
        # 请求键 = (模式, 任务点, 批次 token)，用于识别重复请求。
        key = (mode,self.point,self.token)
        # 100 ms 内同键请求只发一次，避免 50 Hz 控制循环把视觉请求刷爆。
        if key == self.last_request and time.monotonic()-self.last_request_at < .1:
            return
        # 记录本次请求键与时间。
        self.last_request, self.last_request_at = key,time.monotonic()
        # 向视觉节点发出请求：带模式、任务点和 token，视觉端据此回填。
        self.vision_request.publish(String(data=json.dumps(
            {'mode': mode, 'point': self.point, 'token': self.token})))

    def on_vision(self, msg):
        # token 是请求批次号：上一个点或上一次射击的迟到帧不能污染当前决策。
        # 解析视觉结果 JSON。
        data = json.loads(msg.data)
        # 批次或任务点不匹配（迟到帧）直接丢弃，这是防串帧的关键。
        if data.get('token') != self.token or data.get('point') != self.point:
            return
        # 记录最新视觉结果（供 aim 阶段读取）。
        self.vision = data
        # 只有“识别状态 + 地面模式”的帧才用于投票，其余仅作缓存。
        if self.state != 'recognize' or data.get('mode') != 'ground':
            return
        # 图像超过 0.35 s 太旧，或与上一帧相同（重复帧）都跳过。
        if self.now() - data['stamp'] > .35 or data['stamp'] == self.last_ground_stamp:
            return
        # 记下这一帧时间戳，用于下次去重。
        self.last_ground_stamp = data['stamp']
        # 本帧没识别到任何东西，清空投票重新积累。
        if not data['items']:
            self.recognition_votes.clear()
            return
        # 取首个（最可信）目标类别加入投票。
        self.recognition_votes.append(data['items'][0]['category'])
        # 投票窗口只保留最近 3 次，连续 3 次一致才认定为稳定识别。
        self.recognition_votes = self.recognition_votes[-3:]

    def on_spawn(self, msg):
        # 生成消息可能先于服务返回到达，缓存名字避免丢失确认。
        # 记录所有已生成的子弹名，防止服务返回前先到的生成消息被丢掉。
        self.spawn_names.add(msg.data)
        # 只有名字与本发子弹一致才算“本发已生成”。
        if msg.data == self.bullet:
            self.spawned = True
            # 记录子弹生成事件。
            self.event('bullet_spawned', bullet=self.bullet)

    def on_contact(self, point, msg):
        # 必须关联当前子弹名，排除旧子弹/车体触碰；第一次命中立刻锁定。
        # 碰撞只能提供练习证据，不能替代官方环数与指定靶得分反馈。
        # 非 contacts 模式（judge）下碰撞不作为判定依据，直接忽略。
        if self.feedback != 'contacts':
            return
        # 已进入 firing 但子弹名还没拿到（服务未返回）：先把碰撞缓存起来。
        if self.state == 'firing' and self.bullet is None:
            # 仅在确有碰撞状态时缓存，等拿到子弹名后再回放校验。
            if msg.states:
                self.pending_contacts.append((point, msg))
            return
        # 没有当前子弹名就无法关联，直接忽略（排除车体/旧子弹触碰）。
        if not self.bullet:
            return
        # 只接受射击/等待命中阶段，且尚未命中过（第一次命中即锁定）。
        if self.state not in ('firing', 'await_hit') or self.hit:
            return
        # 逐条遍历本次碰撞样本。
        for state in msg.states:
            # 把两个碰撞体名字拼在一起做子串匹配。
            names = state.collision1_name + ' ' + state.collision2_name
            # 碰撞双方里不含本发子弹名，说明是别的物体，跳过。
            if self.bullet not in names:
                continue
            # 默认无法识别实际命中的叶片编号。
            actual_id = None
            if point == 2:
                # 第 2 点是旋转叶片靶：从碰撞体名里解析叶子编号。
                import re
                match = re.search(r'leaf_(\d+)_collision', names)
                if match:
                    # 模型里叶片从 0 开始编号，比赛目标 ID 从 1 开始，故 +1。
                    actual_id = int(match.group(1)) + 1
            # 提取接触点坐标，作为命中位置的证据链。
            impact = [[p.x, p.y, p.z] for p in state.contact_positions]
            # 置位命中标志，await_hit 状态据此推进。
            self.hit = True
            # 记录命中事件：子弹名、碰撞体、期望与实际叶片编号、接触点。
            self.event('contact', bullet=self.bullet, collision=names,
                       selected_id=self.selected_id, actual_id=actual_id, positions=impact,
                       note='Practice contact evidence; not an official score.')
            # 击中的不是当前任务点：第一发即打错靶，重试无法挽回该点分数，判失败。
            if point != self.point:
                self.fail('First hit struck a different task target; retries cannot recover its score.')
                return
            # 命中叶片编号与实际打到的不同：同属不可挽回的错误，判失败。
            if actual_id is not None and actual_id != self.selected_id:
                self.fail('First hit was a wrong wheel leaf; retries cannot recover its score.')
            return

    def on_judge_hit(self, msg):
        # judge 模式才用裁判反馈；且只在射击/等待命中阶段处理。
        if self.feedback != 'judge' or self.state not in ('firing', 'await_hit'):
            return
        # 子弹名还没到（服务未返回）：先缓存裁判反馈，稍后回放。
        if self.state == 'firing' and self.bullet is None:
            self.pending_judge.append(msg)
            return
        try:
            # 解析裁判反馈 JSON。
            data = json.loads(msg.data)
            # 反馈里的子弹名与本发不符：属于别的子弹，忽略。
            if data['bullet'] != self.bullet:
                return
            # 字段校验：point 必须是 1..4 的整数。
            if type(data['point']) is not int or data['point'] not in POINTS:
                raise ValueError('point must be integer 1..4')
            # hit 必须是布尔。
            if type(data['hit']) is not bool:
                raise ValueError('hit must be boolean')
            # 命中但打的是别的任务点：第一发即打错，重试也救不回，判失败。
            if data['hit'] and data['point'] != self.point:
                self.hit = True
                self.fail('Judge reported this bullet hit another task target; no retries.')
                return
            if data['hit']:
                # 命中还需 correct/full_score 均为布尔，否则视为无效反馈。
                if type(data['correct']) is not bool or type(data['full_score']) is not bool:
                    raise ValueError('correct and full_score must be boolean')
                self.hit = True
                # 裁判判“命中但未满分/不正确”：第一发没打满分，判失败。
                if not data['correct'] or not data['full_score']:
                    self.fail('Judge reported a first hit without full score.')
        except (KeyError, ValueError, TypeError):
            # 字段缺失/类型错误统一视为无效反馈，判失败，防止用坏数据推进。
            self.fail('Invalid judge feedback; configure adapter to the documented schema.')

    def send_cmd(self, cmd):
        """发布速度指令并记录最后一次非零指令时刻（供停稳兜底判定）。"""
        if (abs(cmd.linear.x) + abs(cmd.linear.y) + abs(cmd.angular.z)) > 1e-9:
            self.last_motion_wall = time.monotonic()
        self.cmd.publish(cmd)

    def stopped(self):
        """停稳判定：阈值可配，并增加“已命令停车一段时间”的兜底。

        平台 odom 可能有残余速度/噪声，单纯用 8 mm/s 会把状态机永远卡住。
        """
        if self.measured_speed < self.stop_speed_tol and self.measured_rotation < self.stop_rotation_tol:
            return True
        # 兜底：已经连续 1 s 没有发过非零指令，且实测速度接近静止。
        if (time.monotonic() - self.last_motion_wall > 1.0
                and self.measured_speed < self.stop_speed_tol * 3
                and self.measured_rotation < self.stop_rotation_tol * 3):
            return True
        return False

    def yaw_at(self, stamp):
        """按相机曝光时间插值航向，不能用收到图像时的航向补偿旧图。"""
        # 没有位姿历史时退化为使用当前航向。
        if not self.pose_history:
            return self.pose[2]
        # 在相邻两条历史记录间线性插值，找到包含曝光时刻的那段区间。
        for (t0, y0), (t1, y1) in zip(self.pose_history, self.pose_history[1:]):
            if t0 <= stamp <= t1 and t1 > t0:
                # 按时间比例插值 yaw；用 wrap 处理绕圈，避免 ±π 跳变。
                return wrap(y0+wrap(y1-y0)*(stamp-t0)/(t1-t0))
        # 曝光时间早于最早记录取首条；晚于最新记录取末条。
        return self.pose_history[0][1] if stamp < self.pose_history[0][0] else self.pose_history[-1][1]

    def turn_command(self, error, gain, maximum):
        """用实际角速度补偿低速摩擦，避免固定最小速度在某些停车姿态失效。

        理想角速度为 gain*error。初始补偿 0.04 rad/s；若持续有误差
        但实际不转，每 0.15 s 增加 0.02，最多补偿 0.16。进入容差的
        调用方立即发零，不积累位置积分，也不会在目标附近持续推动车体。
        """
        # 记录墙钟时刻，用于判断“多久没真的转动”。
        wall = time.monotonic()
        # 读取/初始化摩擦补偿量（首次调用默认 0.04 rad/s）。
        drag = getattr(self,'turn_drag',.04)
        # 读取/初始化上次加速补偿的时刻。
        since = getattr(self,'turn_boost_at',wall)
        # 重点：若实际角速度仍接近零且距上次加速超过 0.15 s，说明存在摩擦死区，
        # 逐步加大补偿（每次 +0.02，上限 0.16），直到车真的转起来。
        if abs(getattr(self,'yaw_rate',0.)) < .015 and wall-since > .15:
            drag, since = min(.16,drag+.02),wall
        # 一旦观察到确实在转动，重置计时，不再继续加大补偿。
        elif abs(getattr(self,'yaw_rate',0.)) >= .015:
            since = wall
        # 保存补偿状态供下次调用。
        self.turn_drag, self.turn_boost_at = drag,since
        # 期望角速度：比例项与最小 0.04 rad/s 取大，保证能越过静摩擦。
        wanted = max(.04,abs(gain*error))
        # 最终输出 = min(上限, 期望+补偿)，符号跟随误差方向（copysign）。
        return math.copysign(min(maximum,wanted+drag),error)

    def fine_control(self, goal, limit=.16):
        # 返航阶段只要求车停在指挥中心框内，用更宽的容差；任务点保持精调。
        if getattr(self, 'nav_phase', '') == 'home':
            pos_tol, yaw_tol = self.home_position_tol, self.home_yaw_tol
        else:
            pos_tol, yaw_tol = self.fine_position_tol, self.fine_yaw_tol
        # 世界系误差乘 R(-yaw) 转成车体系误差，才能发给车体 cmd_vel。
        # 比例反馈 v=1.8e：越接近目标越慢；到达还需实际停车稳定 0.2 s。
        # 解包当前位姿。
        x, y, yaw = self.pose
        # 计算世界系的横向/纵向/航向误差；航向差用 wrap 归一到 ±π。
        dx, dy, da = goal[0] - x, goal[1] - y, wrap(goal[2] - yaw)
        # 新建一条待发的速度指令。
        cmd = Twist()
        # 把世界系误差旋转到车体系：bx 为车头方向分量，by 为车侧向分量。
        bx = math.cos(yaw) * dx + math.sin(yaw) * dy
        by = -math.sin(yaw) * dx + math.cos(yaw) * dy
        # 比例增益 1.8 生成线速度，并用 limit_planar 做平面限速（默认 0.16 m/s）。
        cmd.linear.x, cmd.linear.y = limit_planar(1.8 * bx, 1.8 * by, limit)
        # 当前接触物理有低速摩擦死区；误差尚未进入容差时，不能让
        # 比例输出无限趋近零而车却不动。最低修正仍远低于比赛限速。
        # 计算当前线速度大小。
        magnitude = math.hypot(cmd.linear.x,cmd.linear.y)
        # 最小修正速度取 0.04 与 limit 的较小者（防 limit 更小时超限）。
        minimum = min(.04,limit)
        # 若仍有位置误差但速度太小（低于最小修正），按比例抬高到最小值。
        if math.hypot(dx,dy) >= pos_tol and 0. < magnitude < minimum:
            cmd.linear.x *= minimum/magnitude
            cmd.linear.y *= minimum/magnitude
        # 航向误差大于 0.012 rad 才转向，否则发零角速度避免抖动。
        cmd.angular.z = self.turn_command(da,2.2,.5) if abs(da) >= yaw_tol else 0.
        # 位置与航向都进入容差（12 mm / 0.012 rad）才进入“停车稳定”判定。
        if math.hypot(dx, dy) < pos_tol and abs(da) < yaw_tol:
            # 进入容差后先发零速度，让车自然停稳。
            self.send_cmd(Twist())
            if self.stopped():
                # 记录首次停稳时刻。
                if self.settled_at is None:
                    self.settled_at = self.now()
                # 停稳持续超过 0.2 s 才算真正到点，返回 True。
                return self.now() - self.settled_at > .2
            # 进入容差后持续发零，不能在等待停车时又发布下面的修正速度。
            self.settled_at = None
            return False
        else:
            # 尚未进入容差，清空停稳计时。
            self.settled_at = None
        # 发布本周期计算出的修正速度。
        self.send_cmd(cmd)
        return False

    def navigate(self, goal, phase):
        # waypoints 模式：不依赖 Nav2，直接进入 driving 状态用自写闭环走点。
        if self.navigation_mode == 'waypoints':
            # 保存目标与阶段标签（approach/enter/home），供 drive 与到点分支使用。
            self.goal, self.nav_phase = goal, phase
            self.transition('driving')
            return True
        # nav2 模式：导航服务器未就绪时先返回 False，等 tick 下轮再试。
        if not self.nav.server_is_ready():
            return False
        # 记录目标与阶段，供结果校验和 precision 分支使用。
        self.goal, self.nav_phase = goal, phase
        # 组装 Nav2 的 NavigateToPose 目标。
        g = NavigateToPose.Goal()
        g.pose = PoseStamped()
        # 目标以 map 为参考系。
        g.pose.header.frame_id = 'map'
        # 时间戳用当前 ROS 时钟，满足 Nav2 对时间戳的要求。
        g.pose.header.stamp = self.get_clock().now().to_msg()
        # 填入目标 x/y。
        g.pose.pose.position.x, g.pose.pose.position.y = goal[:2]
        # 由 yaw 求四元数（只绕 z 轴）：z=sin(yaw/2)，w=cos(yaw/2)。
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(goal[2]/2), math.cos(goal[2]/2)
        # 清空旧结果 future，避免误读上一目标的返回。
        self.nav_future = None
        self.transition('navigating')
        # 异步发送目标，被接受/拒绝后回调 nav_accepted。
        self.nav.send_goal_async(g).add_done_callback(self.nav_accepted)
        return True

    def drive(self):
        """Holonomic closed-loop public waypoints, braking and directional laser stop."""
        # 先转向再平移，避免车体朝向错误造成窄区域内车角越界。
        # 当前官方插件支持 x/y 全向速度；不可照搬到差速实车。
        # 解包当前位姿。
        x, y, yaw = self.pose
        # 计算到目标的世界系位移。
        dx, dy = self.goal[0]-x, self.goal[1]-y
        # 直线距离。
        distance = math.hypot(dx, dy)
        # 航向误差（当前朝向到目标朝向，归一化）。
        angle = wrap(self.goal[2]-yaw)
        # 新建速度指令。
        cmd = Twist()
        # 航向偏差超过 0.03 rad 先转向（增益 2.2，上限 0.6 rad/s）。
        if abs(angle) > .03:
            cmd.angular.z = self.turn_command(angle,2.2,.6)
        # 距离 < 0.035 m 且朝向基本对齐：算到点，发零并进入 precision 精调。
        if distance < .035 and abs(angle) < .03:
            self.send_cmd(Twist())
            self.transition('precision')
            return
        # 朝向已大致对齐（<0.08 rad）且还有距离才允许平移前进。
        if abs(angle) < .08 and distance > .02:
            # 激光数据是否新鲜。
            scan_fresh = self.scan is not None and self.now() - self.scan_at <= .5
            if not scan_fresh:
                # 记录缺失起始时刻；短暂缺失先停车等，长时间缺失则降级为无雷达慢速走
                # （平台低 RTF 或雷达转发延迟时不会永久卡死）。
                if self.scan_missing_since is None:
                    self.scan_missing_since = time.monotonic()
                if time.monotonic() - self.scan_missing_since < self.scan_grace:
                    self.send_cmd(Twist())
                    return
                if not getattr(self, 'scan_degraded_logged', False):
                    self.scan_degraded_logged = True
                    self.event('scan_degraded', reason='no fresh /scan; continue without lidar')
                self.scan_ok = False
            else:
                self.scan_missing_since = None
                self.scan_ok = True
            # 把位移旋到车体系：bx 前向、by 侧向。
            bx = math.cos(yaw)*dx + math.sin(yaw)*dy
            by = -math.sin(yaw)*dx + math.cos(yaw)*dy
            # 速度取三者最小：全程 0.49 m/s 限速、比例接近（1.8d）、刹车约束。
            speed = min(.49, 1.8*distance, math.sqrt(1.2*max(0., distance-.015)))
            # v²=2ad，取 a=0.6；距离刹车约束和比例反馈共同限制接近速度。
            # 计算期望运动方向（车体系）。
            direction = math.atan2(by, bx)
            # 采集正前方 ±0.25 rad 扇区内的有效激光测距，用于定向障碍检测。
            if self.scan_ok:
                ranges = [r for i, r in enumerate(self.scan.ranges)
                          if abs(wrap(self.scan.angle_min+i*self.scan.angle_increment-direction)) < .25
                          and math.isfinite(r) and r >= self.scan.range_min]
                # 取扇区内最近距离；无有效点则按最大量程（视为前方空旷）。
                clearance = min(ranges, default=self.scan.range_max)
                # 前方 0.22 m 内有障碍：先停车；持续 2.5 s 仍挡住才判失败/降级。
                if clearance < .22:
                    self.send_cmd(Twist())
                    if self.obstruction_since is None:
                        self.obstruction_since = time.monotonic()
                    if time.monotonic() - self.obstruction_since > 2.5:
                        self.fail('Laser detected an obstruction on the public waypoint route.')
                    return
                self.obstruction_since = None
                # 再用刹车约束（距障碍 0.22 m 安全边距）压一次速度。
                speed = min(speed, math.sqrt(1.2*max(0., clearance-.22)))
            # 无雷达降级时降速通过。
            if not self.scan_ok:
                speed = min(speed, .20)
            # 按方向单位矢量分解成 x/y 线速度（全向底盘）。
            cmd.linear.x, cmd.linear.y = speed*bx/max(distance, 1e-9), speed*by/max(distance, 1e-9)
        # 发布本周期速度（可能含转向 + 平移）。
        self.send_cmd(cmd)

    def nav_accepted(self, future):
        try:
            # 拿到 Nav2 发送目标的应答句柄。
            handle = future.result()
            # 等待期间状态已变（如超时失败）：若目标已被接受就取消它。
            if self.state != 'navigating':
                if handle.accepted:
                    handle.cancel_goal_async()
                return
            # 目标被导航服务器拒绝：判失败。
            if not handle.accepted:
                self.fail('Navigation goal was rejected.')
                return
            # 保存目标句柄，并获取结果 future 供 tick 轮询。
            self.active_goal = handle
            self.nav_future = handle.get_result_async()
        except Exception as exc:
            # 任何异常都记为导航失败并带原因。
            self.fail('Navigation exception: ' + str(exc))

    def arrival_ok(self):
        """到点判定。

        练习模式：严格按整车投影判定（便于本地验证）。
        平台模式：按“车中心落在任务点框内”判定，给精调容差留余量；
        真正的到达得分由平台裁判按实际位置判定，这里只决定是否进入声明/射击流程。
        """
        if self.feedback != 'platform':
            return inside_point(*self.pose, self.point)
        cx, cy, _, _, heading = POINTS[self.point]
        dx, dy = self.pose[0] - cx, self.pose[1] - cy
        lx = math.cos(heading) * dx + math.sin(heading) * dy
        ly = -math.sin(heading) * dx + math.cos(heading) * dy
        # 任务点尺寸 0.40 x 0.55 m；留 2 cm 余量，避免边界抖动。
        return abs(lx) <= 0.22 and abs(ly) <= 0.26

    def approach(self):
        # 预观察点在任务矩形外。先识别并上报，再进入，满足到点计分前置。
        # 解包任务点坐标 (x, y, 朝向) 及其他字段。
        x, y, heading, _, _ = POINTS[self.point]
        # 1、2 号点在走廊侧：观察位沿走廊后退 0.75 m，朝向 -90°。
        if self.point in (1, 2):
            # Observe along the corridor, without placing the robot against the left wall.
            self.navigate((x, y + .75, -math.pi/2), 'approach')
        else:
            # 与 1/2 点采用相同观察距离，避免近处图片被车头遮挡。
            # 沿目标朝向后撤 0.75 m 作为观察点，朝向保持目标 heading。
            self.navigate((x - .75 * math.cos(heading), y - .75 * math.sin(heading), heading), 'approach')

    def tick(self):
        """50 Hz 状态机；传感器回调只更新数据，行动顺序集中在这里。

        ready -> approach -> recognize -> announce -> enter -> declare -> aim
        -> firing -> (await_hit | await_settle)；四点完成后 home_settle -> done。
        任一关键证据缺失进入 failed，不发送虚假的完成声明。
        feedback_mode=platform 时没有命中反馈，射击受理后按时间推进（开环）。
        """
        now = self.now()
        # 估计实时因子 RTF = 仿真时间增量 / 墙钟增量（2~4 s 窗口）。
        _wall = time.monotonic()
        if now > 0. and _wall - self.rtf_last_wall >= 0.5:
            self.rtf_last_wall = _wall
            self.rtf_samples.append((_wall, now))
            self.rtf_samples = [x for x in self.rtf_samples if _wall - x[0] <= 4.0]
            if len(self.rtf_samples) >= 2:
                w0, s0 = self.rtf_samples[0]
                w1, s1 = self.rtf_samples[-1]
                if w1 - w0 > 0.5 and s1 - s0 > 0:
                    self.rtf_est = max(0.05, min(2.0, (s1 - s0) / (w1 - w0)))
        # A late-started ROS node initially sees zero before its first /clock.
        # 节点可能在 /clock 首次发布前就起来了（now=0），补记一个真实启动时刻。
        if self.boot == 0. and now > 0.:
            self.boot = self.state_at = now
            self.wall_at = time.monotonic()
        if now > 0.:
            self.clock_seen = True
        # 终态：平台要求"流程结束/主动失败"后进程正常退出，否则会被判
        # "未检测到完整结束标志"；按参数在保持 exit_hold_sec 后关闭。
        # 放在时钟检查之前，保证没有 /clock 时也能退出。
        if self.state in ('failed', 'done'):
            self.mode.publish(String(data='stop'))
            if self.state == 'done' and not self.finish_republished:
                # finish 重发一次（裁判只结算一次，重复无害），防止单条丢失。
                self.finish.publish(String(data='finish:return_start'))
                self.finish_republished = True
            auto_exit = self.exit_after_finish if self.state == 'done' else self.exit_on_failure
            if auto_exit and not self.shutdown_requested and time.monotonic() - self.wall_at > self.exit_hold:
                self.shutdown_requested = True
                self.event('shutdown', state=self.state,
                           reason='terminal state reached; exiting so the platform can collect the result')
                # 不能在定时器回调里直接 rclpy.shutdown()（executor 正在执行回调，
                # 可能死锁）；用后台线程延迟关闭，让 spin 正常返回后进程退出。
                import threading
                threading.Thread(target=lambda: (time.sleep(0.2), rclpy.shutdown()),
                                 daemon=True).start()
            return
        # 仿真时钟还没走（未启动仿真/未发布 /clock）：发 stop 并等待；
        # 25 s 墙钟内仍没有 /clock 就明确报错退出，避免平台空等到超时。
        if now == 0.:
            self.mode.publish(String(data='stop'))
            if time.monotonic() - self.wall_boot > 25:
                self.fail('No /clock received within 25 s; check that use_sim_time is true '
                          'and the platform forwards /clock to the user domain.')
            return
        # 导航中用 nav 模式（交给 Nav2），其余走点用 manual 模式（自写控制）。
        mode = 'nav' if self.state == 'navigating' else 'manual'
        # 这些"本体不主动移动"的阶段统一广播 stop。
        if self.state in ('ready', 'failed', 'done', 'recognize', 'declare', 'await_hit',
                          'await_settle', 'firing', 'home_settle'):
            mode = 'stop'
        # 发布本周期控制模式。
        self.mode.publish(String(data=mode))
        # 里程计缺失或超过 0.4 s 未更新：先停；若开局 30 s 仍无则判失败。
        if self.pose is None or now - self.odom_at > .4:
            self.mode.publish(String(data='stop'))
            if now - self.boot > 30:
                self.fail('No fresh odometry.')
            return
        # 当前状态已持续时长（仿真时间）。
        age = now - self.state_at
        # 单状态仿真超时 100 s 或墙钟超时 300 s 都判失败，防止卡死。
        if age > 100 or time.monotonic() - self.wall_at > 300:
            self.fail('State timed out: ' + self.state)
            return
        if self.state == 'ready':
            # 相机内参 20 s（墙钟）内还没到：明确报错，避免空等。
            if self.camera is None:
                if time.monotonic() - self.wall_boot > 20:
                    self.fail('No /camera/camera_info received within 20 s.')
                return
            # 开局等待：未到 start_delay_sec 就继续等。
            if now - self.boot < float(self.get_parameter('start_delay_sec').value):
                return
            # 若要求裁判在线：检测/声明话题无人订阅时先等。
            if bool(self.get_parameter('require_referee').value) and (
                    self.detections.get_subscription_count() == 0 or self.declaration.get_subscription_count() == 0):
                return
            # 射击服务未就绪也先等；20 s 仍不可用则明确报错退出。
            if not self.shooter.service_is_ready():
                if time.monotonic() - self.wall_boot > 20:
                    self.fail('/shooter/shoot service is not available within 20 s.')
                return
            # 起始位姿必须在官方原点附近（<0.08 m、航向 <0.08 rad），否则判失败。
            if math.hypot(self.pose[0], self.pose[1]) > .08 or abs(wrap(self.pose[2])) > .08:
                self.fail('Start pose is not the official origin; restart the scene, do not reset odometry.')
                return
            # 一切就绪：开始接近 1 号点。
            self.approach()
        elif self.state == 'driving':
            # 自写走点闭环：每周期根据目标与激光更新速度。
            self.drive()
        elif self.state == 'navigating':
            # Nav2 结果已返回时进行处理。
            if self.nav_future is not None and self.nav_future.done():
                try:
                    # 读取导航动作终态码。
                    status = self.nav_future.result().status
                except Exception as exc:
                    self.fail('Navigation result exception: ' + str(exc))
                    return
                # 结果已处理，清空目标句柄。
                self.active_goal = None
                # 未成功：判失败（绝不盲射）。
                if status != GoalStatus.STATUS_SUCCEEDED:
                    self.fail(f'Navigation failed ({status}); no blind shooting.')
                # 声称成功但里程计距离目标 >0.35 m：不信任，判失败。
                elif math.hypot(self.pose[0]-self.goal[0], self.pose[1]-self.goal[1]) > .35:
                    self.fail('Nav2 reported success but odometry is far from goal.')
                else:
                    # 真正到位：进入近距离精调状态。
                    self.transition('precision')
        elif self.state == 'precision':
            # 近距离控制完成后才检查整车；到点声明不是导航服务器成功的同义词。
            # fine_control 返回 True 表示已停稳且到位。
            if self.fine_control(self.goal):
                if self.nav_phase == 'approach':
                    # 到达预观察点：切换请求批次、清空识别投票，进入地面识别。
                    self.token += 1
                    self.recognition_votes, self.last_ground_stamp = [], None
                    self.transition('recognize')
                elif self.nav_phase == 'home':
                    # 回到起点：进入停车结算状态。
                    self.transition('home_settle')
                # 到“进入任务点”阶段：必须整车都在任务点边界内才算到点。
                elif self.arrival_ok():
                    # 记录到点事件（位姿与停稳时速度）。
                    self.event('point_entered', pose=list(self.pose), speed=self.measured_speed,
                               rotation=self.measured_rotation)
                    # 点位声明只在 declare 状态发布一次（重复发送可能被判“点位顺序错误”）。
                    self.transition('declare')
                else:
                    # 车没完全进点，不满足计分前置，判失败。
                    self.fail('The entire robot footprint is not inside the task point.')
        elif self.state == 'recognize':
            # 持续请求地面识别。
            self.request('ground')
            # 识别超过 2.5 s 仍未成功时，先向后退 0.3 m 再识别，容忍观察位/航向偏差。
            if 2.5 < age < 4.5 and len(self.recognition_votes) < 3:
                self.mode.publish(String(data='manual'))
                cmd = Twist(); cmd.linear.x = -.15
                self.send_cmd(cmd)
            elif len(self.recognition_votes) < 3:
                self.send_cmd(Twist())
            # 15 s 还识别不出稳定结果就判失败（进点前必须完成识别）。
            if age > 15:
                self.fail('Ground image could not be reliably identified before entering.')
            # 连续 3 票一致（去重后只剩 1 种类别）才认定识别成功。
            elif len(self.recognition_votes) == 3 and len(set(self.recognition_votes)) == 1:
                # 取投票类别，并换算成该点对应的目标 ID。
                self.category = self.recognition_votes[0]
                self.selected_id = target_id(self.point, self.category)
                # 记录识别成功事件。
                self.event('recognized', category=self.category, target_id=self.selected_id,
                           pose=list(self.pose))
                self.transition('announce')
        elif self.state == 'announce':
            # 只播报一次识别结果（去重标志）。
            if not self.announcement_logged:
                self.event('detection_announced', phrase=PHRASES[self.category])
                # 把识别到的短语上报裁判系统：每条提示只发一次，
                # 平台裁判对重复的识别/点位消息敏感（可能判顺序错误）。
                self.detections.publish(String(data=PHRASES[self.category]))
                self.get_logger().info('published /referee/detections: ' + PHRASES[self.category])
                self.announcement_logged = True
            # 播报期间保持停车。
            self.mode.publish(String(data='stop'))
            # 播报 0.2 s 后进入任务点内部（enter 阶段）。
            if age > .2:
                x, y, heading, _, _ = POINTS[self.point]
                self.navigate((x, y, heading), 'enter')
        elif self.state == 'declare':
            # 点位声明每个点只发一次（重复发送可能被判“点位顺序错误”）。
            if not self.announcement_logged:
                message = f'shoot_{self.point}'
                self.declaration.publish(String(data=message))
                self.get_logger().info('published /referee/current_target: ' + message)
                self.declared_point = self.point
                self.announcement_logged = True
            # 声明 0.2 s 且车已停稳后，准备进入瞄准。
            if age > .2 and self.stopped():
                self.token += 1
                # 清空旧视觉与运动目标估计，避免上一发残留。
                self.vision, self.previous_target = None, None
                self.target_velocity = (0.,0.)
                # 本点射击计数归零，重新开始计数。
                self.shots = 0
                self.wheel_intercept = None
                self.transition('aim')
        elif self.state == 'aim':
            # 1 号点看环靶（ring），其余看标记（markers），持续请求对应视觉模式。
            self.request('ring' if self.point == 1 else 'markers')
            # 进入瞄准闭环（内部按点分派）。
            self.aim()
            # 平台低 RTF 下可能在目标附近来回振荡：超过墙钟上限就按当前姿态开火，
            # 不再无限等待（比赛中每点允许多次射击，打进总比卡死强）。
            # 只在平台开环模式生效：练习模式（contacts/judge）需要等真正命中证据。
            if self.feedback == 'platform' and self.state == 'aim':
                # 各点给足“仿真秒”：环靶 6 s、旋转靶 20 s、移动靶 12/22 s。
                limit_sim = self.aim_timeout_sim * {1: 0.75, 2: 2.5, 3: 1.5, 4: 2.75}.get(self.point, 1.0)
                sim_elapsed = self.now() - self.aim_at_sim
                wall_elapsed = time.monotonic() - self.aim_at
                # 主判据：仿真时间超限；兜底：仿真时钟停住时，按 RTF 折算的墙钟上限。
                wall_limit = limit_sim / max(self.rtf_est, 0.1)
                if sim_elapsed > limit_sim or wall_elapsed > wall_limit:
                    self.event('aim_timeout_force_fire', point=self.point,
                               sim_elapsed=round(sim_elapsed, 2),
                               wall_elapsed=round(wall_elapsed, 2),
                               rtf=round(self.rtf_est, 3), limit_sim=limit_sim)
                    self.fire(0., 0.)
        elif self.state == 'firing':
            # 射击服务 3 s 未返回视为失败。
            if age > 3:
                self.fail('Shooting service did not return.')
        elif self.state == 'await_hit':
            # 服务受理 != 子弹生成 != 命中。只有本弹命中才推进下一任务。
            # 未命中可重试；第一次命中错误叶片则失败，不能补射刷分。
            if self.hit:
                # 命中：记录本点结果并推进。
                self.complete_point()
            # 等待 2 s 仍无命中：进入重试/失败判定。
            elif age > 2.0:
                # 子弹都没确认生成：重试会打出重复弹，直接判失败。
                if not self.spawned:
                    self.fail('No bullet-spawn confirmation; retry could create duplicate shots.')
                # 已达该点最大射击次数仍无命中：判失败。
                elif self.shots >= int(self.get_parameter('maximum_shots_per_point').value):
                    self.fail('No hit feedback after maximum allowed attempts.')
                else:
                    # 允许补射：清空子弹/命中标志，切新批次并重新瞄准。
                    self.bullet, self.hit = None, False
                    self.token += 1
                    self.vision, self.previous_target = None, None
                    self.transition('aim')
        elif self.state == 'await_settle':
            # 平台开环模式：射击服务已受理。官方不提供命中反馈，
            # 保持停稳 post_shot_settle_sec（真实时间）后再补一发或进入下一点。
            if time.monotonic() - self.wall_at >= self.post_shot_settle:
                if self.shots < self.shots_per_point:
                    self.fire_extra()
                else:
                    self.complete_point()
        elif self.state == 'next':
            # 切下一点前的短暂停车，随后重新接近该点。
            self.mode.publish(String(data='stop'))
            self.approach()
        elif self.state == 'home_settle':
            # 回起点停稳 0.3 s 后结算。
            if self.stopped() and age > .3:
                # 发送完赛声明。
                self.finish.publish(String(data='finish:return_start'))
                self.get_logger().info('published /referee/finish: finish:return_start')
                # 汇总全程证据：各点结果、峰值速度、总耗时、反馈模式、回点位姿等。
                self.event('route_completed', points=self.results, peak_speed=self.peak,
                           elapsed=now-self.boot, feedback=self.feedback,
                           home_pose=list(self.pose), home_speed=self.measured_speed,
                           shot_scores_verified=self.feedback == 'judge',
                           official_score_verified=False)
                self.transition('done')

    def complete_point(self):
        """本点射击流程结束：记录结果，并推进到下一点或返航。"""
        # 记录本点结果（点号、类别、目标 ID、发射次数）。
        self.results.append({'point': self.point, 'category': self.category,
                             'target_id': self.selected_id, 'shots': self.shots})
        self.event('point_completed', shots=self.shots)
        # 4 号点完成后回起点；否则进入下一点。
        if self.point == 4:
            self.navigate((0., 0., 0.), 'home')
        else:
            self.point += 1
            # 清空类别与目标 ID，为下一点重新识别做准备。
            self.category, self.selected_id = None, None
            self.transition('next')

    def aim(self):
        """分派环靶视觉闭环、旋转叶片拦截及移动图案拦截。"""
        # 瞄准过程中若车体移出任务点，判失败。
        # 平台模式用放宽的中心判定，避免原地转向时车角轻微越界就终止整点。
        if not self.arrival_ok():
            self.fail('Aiming moved the footprint outside its task point.')
            return
        # 2 号点是旋转叶片靶，走专门的拦截逻辑。
        if self.point == 2:
            self.aim_wheel()
            return
        # 3、4 号点是移动图案靶，走移动目标拦截逻辑。
        if self.point in (3,4):
            self.aim_moving_intercept()
            return
        # 以下为 1 号环靶（静止目标）的视觉闭环。
        data = self.vision
        # 没有视觉结果或结果过期（>0.25 s）：发零速等待，不凭旧图瞄准。
        if data is None or self.now() - data['stamp'] > .25:
            self.send_cmd(Twist())
            self.settled_at = None
            return
        # 从视觉结果中找出本点选定目标 ID 对应的条目。
        item = next((v for v in data['items'] if v['id'] == self.selected_id), None)
        if item is None:
            # 没看到选定目标：同样停住等待。
            self.send_cmd(Twist())
            self.settled_at = None
            return
        # 解包相机内参 fx/fy/cx/cy。
        fx, fy, cx, cy = self.camera
        # Public target plane and camera-to-muzzle offset, not simulator target states.
        try:
            # 查询里程计到相机的变换，取相机离地高度。
            cam = self.tf.lookup_transform('odom', 'camera_link', rclpy.time.Time())
            camera_height = cam.transform.translation.z
        except Exception:
            # 查不到变换先停住。
            self.send_cmd(Twist())
            return
        # 相机到目标平面的水平距离 = 任务点给定距离 - 相机到枪口前伸量。
        distance = POINTS[self.point][3] - .08067
        # 用针孔模型算“枪口弹道”在图像中的行坐标 muzzle_y。
        muzzle_y = cy - fy * (.26 - camera_height) / distance
        # 针孔模型：像素纵坐标 = 主点 - 焦距 * 高度差 / 距离。
        # 相机比枪口低，所以图像中心不等于子弹的水平弹道。
        # 此分支只处理静止环靶，不估计目标运动，避免量化噪声生成提前量。
        # 取该帧曝光时刻的航向（插值），而非处理时刻航向。
        frame_yaw = self.yaw_at(data['stamp'])
        # 先把曝光时的视线按自身已发生的转向投影到“现在”的相机，
        # 再预测靶运动。否则 0.12 s 的图像延迟足以造成十几个像素的过调。
        # ray = 目标相对光轴的角（图像列偏移）+ 曝光后车体转过的角度补偿。
        ray = math.atan((item['x']-cx)/fx)+wrap(self.pose[2]-frame_yaw)
        # ex 为水平像素误差，ey 为竖直像素误差（相对弹道）。
        ex, ey = fx*math.tan(ray), item['y']-muzzle_y
        # 每秒最多记录一次瞄准观测，避免刷屏。
        if self.now()-getattr(self, 'last_aim_event', 0.) > 1.:
            self.last_aim_event = self.now()
            self.event('aim_observation', error=[ex, ey],
                       rotation=self.yaw_rate, stopped=self.stopped(), image_age=self.now()-data['stamp'])
        # 像素向右为正；车向左转为正，所以水平偏差前带负号。
        # atan(ex/fx) 是针孔投影的角误差，2.8 是闭环比例增益。
        cmd = Twist()
        # 重点：角速度 = -2.8*atan(ex/fx)，限幅 ±0.3 rad/s，先粗对准。
        cmd.angular.z = max(-.3, min(.3, -2.8 * math.atan(ex/fx)))
        # 水平误差大于 1.5 px：用带摩擦补偿的 turn_command 继续转，不射击。
        if abs(ex) > 1.5:
            cmd.angular.z = self.turn_command(-math.atan(ex/fx),2.8,.3)
            self.send_cmd(cmd)
            self.settled_at = None
            return
        # 水平已对准：发零速，进入停稳判定。
        self.send_cmd(Twist())
        # 还没停稳就继续等（清空停稳计时）。
        if not self.stopped():
            self.settled_at = None
            return
        # 记录首次停稳时刻。
        if self.settled_at is None:
            self.settled_at = self.now()
        # 停稳不满 0.2 s 再稳一会，确保稳定再击发。
        if self.now() - self.settled_at < .20:
            return
        # 满足条件：开火，并带上竖直误差 ey。
        self.fire(ex, ey)

    def aim_wheel(self):
        """视觉选择下一过靶窗口，在固定公开几何位置等待指定叶片。

        转靶轴心 (1.575,-2.7,0.26)、叶片半径 0.09 m 来自官方模型；
        使用这类固定几何与使用任务点坐标相同，不读取实时靶标位姿。
        何时发射仍由新鲜相机帧的正确 ID/像素位置决定。
        """
        data = self.vision
        # 从视觉结果里找选定 ID 的目标条目；无数据则为 None。
        item = None if data is None else next((v for v in data['items'] if v['id'] == self.selected_id), None)
        # 该帧是否足够新鲜（0.35 s 内）。
        fresh = data is not None and self.now()-data['stamp'] <= .35
        # 相机内参。
        fx, fy, cx, cy = self.camera
        # 相机到 2 号点靶面的水平距离。
        distance = POINTS[2][3]-.08067
        try:
            # 查询相机离地高度。
            height = self.tf.lookup_transform('odom', 'camera_link', rclpy.time.Time()).transform.translation.z
        except Exception:
            self.send_cmd(Twist())
            return
        # 弹道在图像中的行坐标（针孔模型，同环靶分支）。
        muzzle_y = cy-fy*(.26-height)/distance
        # 还没选过靶窗口时：需要一帧新鲜且能看到目标的图来选。
        if self.wheel_intercept is None:
            if not fresh or item is None:
                self.send_cmd(Twist())
                return
            # 正向 roll：图中下半圈先到左侧，上半圈先到右侧。
            # 依据目标当前在弹道行上方还是下方，选 +1（左）/ -1（右）窗口。
            self.wheel_intercept = 1. if item['y'] >= muzzle_y else -1.
            self.event('wheel_intercept_selected', side='left' if self.wheel_intercept > 0 else 'right')
        # 取出已选窗口方向。
        side = self.wheel_intercept
        # 轴心在 (1.575,-2.7)、叶片半径 0.09 m；算应指向“叶片即将穿过”的几何点。
        heading = math.atan2(-2.7+side*.09-self.pose[1], 1.575-self.pose[0])
        # 相对当前朝向的航向误差。
        angle = wrap(heading-self.pose[2])
        # 每秒记录一次靶盘观测，便于复盘。
        if self.now()-getattr(self,'last_wheel_observation',0.) > 1.:
            self.last_wheel_observation = self.now()
            self.event('wheel_observation', angle_error=angle, stopped=self.stopped(),
                       fresh=fresh, marker=None if item is None else [item['x'],item['y']],
                       muzzle_row=muzzle_y, pose=list(self.pose))
        cmd = Twist()
        # 0.004 rad 对应靶面约 6 mm，且比低速修正的离散步长留有余量。
        # 还没对准过靶位置（角误差 > 0.004 rad）就继续转。
        if abs(angle) > .004:
            cmd.angular.z = self.turn_command(angle,2.8,.2)
            self.send_cmd(cmd)
            self.settled_at = None
            return
        # 已对准：发零速等待停稳。
        self.send_cmd(Twist())
        if not self.stopped():
            self.settled_at = None
            return
        if self.settled_at is None:
            self.settled_at = self.now()
        # 帧不新鲜、看不到目标、或停稳不足 0.1 s 都先不发。
        if not fresh or item is None or self.now()-self.settled_at < .1:
            return
        # 重点：提前量 lead = 图像延迟 + 服务延迟 + 子弹飞行时间（距离/30 m/s）。
        lead = self.now()-data['stamp']+float(self.get_parameter('service_latency_sec').value)+(distance-.27)/30.
        # 交点处切向运动主要是竖直方向，方向由选择的左右窗口决定。
        # 按叶片的切向角速度预测命中时刻目标所在的行坐标。
        predicted_y = item['y']-side*fy*.09*.24166/distance*lead
        # 视线角补偿曝光到现在的车体转向。
        ray = math.atan((item['x']-cx)/fx)+wrap(self.pose[2]-self.yaw_at(data['stamp']))
        # 水平/竖直预测误差。
        ex, ey = fx*math.tan(ray), predicted_y-muzzle_y
        # 3 px 约 10 mm 竖向误差，加实际弹道下落约 9 mm，仍在 5 cm 叶片内。
        # 误差都在 3 px 内才允许击发。
        if abs(ex) <= 3. and abs(ey) <= 3.:
            self.fire(ex,ey)

    def aim_moving_intercept(self):
        """固定瞄准公开运动中线，视觉确认正确图案将穿过弹道再射击。

        板中心往复 ±0.15 m，三个图案距中线不超过 0.06 m，所以每个
        指定图案都会经过中线。不追踪整块板可避免转向时停稳条件反复失效。
        """
        # 3 号点运动中线 y=-2.97，4 号点 y=0.27。
        target_y = -2.97 if self.point == 3 else .27
        # 板心固定在 x=1.125；计算应指向中线点位的航向。
        heading = math.atan2(target_y-self.pose[1],1.125-self.pose[0])
        # 相对当前朝向的航向误差。
        angle = wrap(heading-self.pose[2])
        cmd = Twist()
        # 还未对准中线（角误差 > 0.004 rad）继续转。
        if abs(angle) > .004:
            cmd.angular.z = self.turn_command(angle,2.8,.2)
            self.send_cmd(cmd)
            self.settled_at = None
            return
        # 已对准：发零速等车停稳。
        self.send_cmd(Twist())
        if not self.stopped():
            self.settled_at = None
            return
        if self.settled_at is None:
            self.settled_at = self.now()
        # 取最新视觉结果。
        data = self.vision
        # 无数据或过期（>0.35 s）则不发。
        if data is None or self.now()-data['stamp'] > .35:
            return
        # 找选定目标的条目。
        item = next((v for v in data['items'] if v['id'] == self.selected_id), None)
        if item is None:
            return
        # 相机内参。
        fx,fy,cx,cy = self.camera
        # 相机到靶面水平距离。
        distance = POINTS[self.point][3]-.08067
        try:
            # 相机离地高度。
            height = self.tf.lookup_transform('odom','camera_link',rclpy.time.Time()).transform.translation.z
        except Exception:
            return
        # 该帧曝光时刻航向（插值）。
        frame_yaw = self.yaw_at(data['stamp'])
        # 沿用上一次估计的目标横向速度（像素/秒）。
        vx = self.target_velocity[0]
        # 有上一次观测则用差分估计目标的像素速度。
        if self.previous_target is not None:
            stamp,px,_,old_yaw = self.previous_target
            dt = data['stamp']-stamp
            # 时间间隔合理（0.02~0.5 s）才算有效差分。
            if .02 < dt < .5:
                # 目标像素位移/时间 - 车体转向引起的视差改正 = 目标横向像素速度。
                vx = (item['x']-px)/dt-fx*wrap(frame_yaw-old_yaw)/dt
                # 限幅：横向速度不超过按距离换算的速度上限（防量化噪声放大）。
                vmax = fx*.03/distance*1.3
                vx = max(-vmax,min(vmax,vx))
                self.target_velocity = (vx,0.)
            # 间隔过大（目标可能已换向）则速度清零。
            elif dt >= .5:
                vx = 0.
        # 保存本次观测，供下次差分。
        self.previous_target = (data['stamp'],item['x'],item['y'],frame_yaw)
        # 提前量：图像延迟 + 服务延迟 + 子弹飞行时间。
        lead = self.now()-data['stamp']+float(self.get_parameter('service_latency_sec').value)+(distance-.27)/30.
        # 视线角补偿曝光到现在的车体转向。
        ray = math.atan((item['x']-cx)/fx)+wrap(self.pose[2]-frame_yaw)
        # 命中时刻的预测横向误差 = 当前误差 + 目标速度 × 提前量。
        ex = fx*math.tan(ray)+vx*lead
        # 竖直误差（针孔模型）。
        ey = item['y']-(cy-fy*(.26-height)/distance)
        # 横向 3.5 px 在当前距离约 7 mm，远小于图案半宽 25 mm；
        # 保留命中余量，并让 10 Hz 识别有机会捕获通过窗口，避免整周期等待。
        # 停稳满 0.2 s 且横竖误差都在阈值内才击发。
        if self.now()-self.settled_at >= .2 and abs(ex) <= 3.5 and abs(ey) <= 4.:
            self.fire(ex,ey)

    def fire_extra(self):
        """平台开环模式补射：不重新瞄准，直接再打一发（用于提高命中/定稿概率）。

        规则允许每个点多次射击，首次命中即锁定；平台没有命中反馈，
        多发一发只增加命中机会，不会改变已锁定成绩。
        """
        if not self.shooter.service_is_ready():
            # 服务不可用就不再补射，按已完成处理，继续后面的任务点。
            self.complete_point()
            return
        # 计数 +1，清空本发状态后重新调用射击服务。
        self.shots += 1
        self.bullet, self.spawned, self.hit = None, False, False
        self.pending_contacts, self.pending_judge = [], []
        self.transition('firing')
        self.event('shot_requested', target_id=self.selected_id,
                   predicted_error=[0., 0.], extra=True)
        self.shooter.call_async(Trigger.Request()).add_done_callback(self.on_fire)

    def fire(self, ex, ey):
        # 射击服务不可用：判失败。
        if not self.shooter.service_is_ready():
            self.fail('Shooting service unavailable.')
            return
        # 本点射击计数 +1。
        self.shots += 1
        # 重置本发状态：子弹名/已生成/已命中全部清空。
        self.bullet, self.spawned, self.hit = None, False, False
        # 清空上一发遗留的缓存消息。
        self.pending_contacts = []
        self.pending_judge = []
        # 进入 firing 状态（等待服务返回）。
        self.transition('firing')
        # 记录射击请求事件，带上目标 ID 与预测的像素误差。
        self.event('shot_requested', target_id=self.selected_id, predicted_error=[ex, ey])
        # 异步调用射击服务，返回后回调 on_fire 处理子弹名。
        self.shooter.call_async(Trigger.Request()).add_done_callback(self.on_fire)

    def on_fire(self, future):
        # Trigger 的返回值仅接受实际子弹模型名，后续按名字关联生成/碰撞。
        # 仅在 firing 状态处理服务返回，其他情况忽略。
        if self.state != 'firing':
            return
        try:
            # 取服务响应。
            response = future.result()
        except Exception as exc:
            # 服务异常：无法确定是否已发射，判失败更安全。
            self.fail('Ambiguous service failure: ' + str(exc))
            return
        # 服务明确拒绝：判失败并带原因。
        if not response.success:
            self.fail('Shooting service refused: ' + response.message)
            return
        # 重点证据链：用服务返回的子弹名关联后续生成与碰撞消息。
        self.bullet = response.message
        # 若该名字此前已在生成话题里出现过，则直接认为已生成（防时序丢失）。
        self.spawned = self.bullet in self.spawn_names
        # 进入等待状态：平台开环模式只等停稳缓冲，练习/裁判模式等命中证据。
        self.transition('await_settle' if self.feedback == 'platform' else 'await_hit')
        self.event('shot_accepted', bullet=self.bullet)
        # 回放服务返回前先到的碰撞消息（此时才有子弹名可关联）。
        for point, contact in self.pending_contacts:
            self.on_contact(point, contact)
        self.pending_contacts = []
        # 回放先到的裁判命中消息。
        for message in self.pending_judge:
            self.on_judge_hit(message)
        self.pending_judge = []


def main():
    # 初始化 rclpy。
    rclpy.init()
    # 创建比赛主节点。
    node = CompetitionNode()
    try:
        # 进入自旋，持续处理回调与定时器，直到被中断。
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # Ctrl-C 或外部要求关闭：正常退出，不打印异常。
        pass
    except RuntimeError:
        # 只抑制已关闭上下文引起的并发收消息错误；正常运行错误仍抛出。
        if rclpy.ok():
            raise
    finally:
        # 退出清理：尽力取消导航并停车。
        try:
            # 还有未完成的导航目标就取消它，避免残留移动。
            if rclpy.ok() and node.active_goal is not None:
                node.active_goal.cancel_goal_async()
            if rclpy.ok():
                # 广播 stop 模式并发布零速度，确保底盘停下。
                node.mode.publish(String(data='stop'))
                node.cmd.publish(Twist())
        except RuntimeError:
            # 上下文已关闭时的清理异常忽略；否则继续抛出。
            if rclpy.ok():
                raise
        # 销毁节点释放资源。
        node.destroy_node()
        # 若上下文仍有效则关闭。
        if rclpy.ok():
            rclpy.shutdown()
