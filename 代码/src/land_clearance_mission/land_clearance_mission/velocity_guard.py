"""Sole /cmd_vel publisher for competition launch; wall-time watchdog."""
import math  # 数学库：用 math.hypot 求合速度、math.isfinite 做数值有效性检查
import time  # 时间库：用 time.monotonic 单调时钟做超时/心跳判断

import rclpy  # ROS 2 Python 客户端入口，负责初始化与运行节点
from rclpy.executors import ExternalShutdownException  # 外部关闭异常：Ctrl+C 或外部请求关闭时抛出
from rclpy.node import Node  # 所有 ROS 2 节点的基类
from rclpy.qos import qos_profile_sensor_data  # 传感器 QoS 档：低开销，适合高频里程计
from geometry_msgs.msg import Twist  # 速度指令消息：linear(x,y) 平移 + angular(z) 转向
from nav_msgs.msg import Odometry  # 里程计消息：用实测速度做兜底保护
from std_msgs.msg import String  # 字符串消息：用于控制模式与状态上报
from .rules import limit_planar  # 本包 rules.py 的合速度限制函数（裁判规则实现）


class VelocityGuard(Node):  # 速度守卫节点：全工程唯一真正发布 /cmd_vel 的节点
    def __init__(self):  # 构造函数：声明参数、建通信接口、创建两个定时器
        super().__init__('competition_velocity_guard')  # 注册节点名，在 ROS 图中唯一标识
        self.declare_parameter('maximum_speed', 0.49)  # 声明最大合速度参数，默认 0.49 m/s
        # 是否检查“其他节点也在发 /cmd_vel”。平台用户域里平台本身不发 /cmd_vel，
        # 该自检没有意义，且误判会让整局立刻失败；平台启动脚本里关掉。
        self.declare_parameter('check_other_publishers', True)
        self.maximum = float(self.get_parameter('maximum_speed').value)  # 读出并转 float 保存为成员
        limit_planar(0., 0., self.maximum)  # 启动即自检：参数非法会抛异常，避免带病运行
        self.mode, self.mode_time = 'stop', 0.  # 当前控制模式 与 最近收到模式消息的时间（默认 stop）
        self.inputs, self.odom_time = {}, 0.  # 各路速度输入缓存 与 最近一次里程计时间戳
        self.speed, self.peak = 0., 0.  # 当前实测合速度 与 历史峰值速度（用于上报）
        self.emergency = False  # 重点：紧急锁定标志，一旦置 True 就只发零速度且单向锁定
        self.output = self.create_publisher(Twist, '/cmd_vel', 10)  # 唯一出口：向底盘发布速度指令
        self.status = self.create_publisher(String, '/mission/speed_status', 10)  # 对外广播限速状态
        for name in ('nav', 'manual'):  # 分别为导航、手动两路输入建立订阅
            self.create_subscription(Twist, '/mission/' + name + '_cmd_vel',
                                     lambda m, key=name: self.input(key, m), 10)  # 用默认参数 key 绑定来源，回调写入缓存
        self.create_subscription(String, '/mission/control_mode', self.select, 10)  # 订阅模式切换话题
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)  # 订阅里程计做实测兜底
        self.create_timer(0.02, self.tick)  # 50 Hz 主循环：限速后发布 /cmd_vel
        self.create_timer(1.0, self.report)  # 1 Hz 上报：状态广播 + 抢占发布者检测

    def select(self, msg):
        # 心跳决定当前谁有控制权；未知模式默认停车，防止消息拼写错误。
        self.mode = msg.data if msg.data in ('stop', 'nav', 'manual') else 'stop'  # 白名单校验，非法模式一律降级为 stop
        self.mode_time = time.monotonic()  # 记录最近一次模式消息时间，用于模式心跳超时判断

    def input(self, key, msg):
        self.inputs[key] = (time.monotonic(), msg)  # 把来源、时间戳、消息一起缓存，tick 时判断是否新鲜

    def on_odom(self, msg):
        # 输入限速保护命令，里程计保护实际运动；二者不能互相替代。
        self.odom_time = time.monotonic()  # 记录里程计数据时间，判断里程计是否新鲜
        self.speed = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)  # 计算实测合速度（x、y 平方和开根）
        self.peak = max(self.peak, self.speed)  # 更新历史峰值速度，便于赛后核查
        if not math.isfinite(self.speed) or self.speed >= 0.499:  # 实测速度非有限(NaN/Inf) 或 达到 0.499 阈值
            if not self.emergency:  # 只在第一次触发时打印错误，避免刷屏
                self.get_logger().error('Measured speed reached 0.499 m/s; stop is latched.')  # 记录“已锁定停车”
            self.emergency = True  # 重点：锁定急停，之后 tick 永远只发零速度

    def tick(self):
        # 默认先构造零速度。仅当所有输入新鲜且没有锁定故障时才放行。
        # monotonic 不受 ROS 仿真暂停或系统校时影响，防止旧速度持续执行。
        now = time.monotonic()  # 取当前单调时钟，作为所有超时判断的基准
        cmd = Twist()  # 重点：默认命令即全零速度，任何条件不满足都会“默认停车”
        item = self.inputs.get(self.mode)  # 取当前模式对应的最新输入（可能为 None）
        if (not self.emergency and item and now - item[0] < 0.25  # 未锁定 + 有输入 + 输入在 0.25s 内（输入心跳）
                and now - self.mode_time < 0.3 and now - self.odom_time < 0.5):  # 模式 0.3s 内 + 里程计 0.5s 内（双超时保护）
            src = item[1]  # 取出源头速度消息
            try:  # 数值校验包在 try 内，任何异常都退化为零速度
                x, y = limit_planar(src.linear.x, src.linear.y, self.maximum)  # 重点：按裁判规则对合速度等比例缩放限速
                if not math.isfinite(src.angular.z):  # 检查角速度是否非有限
                    raise ValueError('nonfinite angular velocity')  # 非有限则抛错，进入下方兜底
                cmd.linear.x, cmd.linear.y = x, y  # 写入限速后的线速度
                cmd.angular.z = max(-0.7, min(0.7, src.angular.z))  # 角速度单独夹紧到 ±0.7 rad/s
            except ValueError:
                pass  # 出错时什么都不做，cmd 保持零速度
        self.output.publish(cmd)  # 每个 tick 必发一条命令：要么动、要么被明确置零

    def report(self):
        # 其他节点直接发布 /cmd_vel 会绕开限速；发现后停止本任务。
        # 本节点无法撤销其他发布者，运行比赛必须关闭键盘/旧演示节点。
        import json  # 延迟导入 json，仅上报时需要，不影响启动
        if bool(self.get_parameter('check_other_publishers').value) and \
                len(self.get_publishers_info_by_topic('/cmd_vel')) > 1:  # 重点：/cmd_vel 出现多于本节点一个发布者
            if not self.emergency:  # 仅首次打印
                self.get_logger().error('Another /cmd_vel publisher bypasses the guard; stopping mission.')  # 提示被旁路
            self.emergency = True  # 检测到第三方抢发布立即锁定停车
        self.status.publish(String(data=json.dumps({'speed': self.speed, 'peak': self.peak,
                                                    'emergency': self.emergency})))  # 将实测速度、峰值、锁定标志打包为 JSON 上报


def main():
    rclpy.init()  # 初始化 ROS 2 上下文
    node = VelocityGuard()  # 实例化速度守卫节点
    try:
        rclpy.spin(node)  # 阻塞运行节点，持续处理回调
    except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl+C 或外部关闭视为正常退出
        pass  # 静默结束，不报错
    except RuntimeError:  # 其它运行时错误
        if rclpy.ok():  # 若上下文仍正常，说明是真实错误
            raise  # 向上抛出，便于排查
    finally:
        try:
            if rclpy.ok():  # 退出前若上下文仍可用
                node.output.publish(Twist())  # 重点：临退出再补发一条零速度，确保底盘最终静止
        except RuntimeError:
            if rclpy.ok():  # 补发失败且上下文仍正常则抛出
                raise
        node.destroy_node()  # 销毁节点、释放资源
        if rclpy.ok():  # 上下文仍可用则关闭
            rclpy.shutdown()
