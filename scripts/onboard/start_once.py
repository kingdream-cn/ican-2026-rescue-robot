"""Connect to the local mission before asking the operator for one start."""
import fcntl
import os
from pathlib import Path
import sys
import time

import rclpy
from std_srvs.srv import Trigger


def check_round():
    active = Path.home() / 'icar_logs/match.active'
    if not active.is_file() or active.read_text().strip() != os.environ['FIELD2_MATCH_ID']:
        sys.exit('本轮已结束或切换，取消发车。')
    if len(sys.argv) != 4 or any(not Path('/proc', pid).is_dir() for pid in sys.argv[1:]):
        sys.exit('底盘、速度保护或任务节点已退出，取消发车。')


def start_once(node):
    check_round()
    client = node.create_client(Trigger, '/mission/start')
    started = time.monotonic()
    print('正在连接本轮发车服务…')
    while not client.wait_for_service(timeout_sec=1.0):
        check_round()
        if time.monotonic() - started >= 30:
            sys.exit('30 秒内未找到发车服务，尚未发送指令。')
    print(f'发车服务已连接，用时 {time.monotonic() - started:.1f} 秒。')
    if not sys.stdin.isatty():
        sys.exit('请使用现场交互终端。')
    print('现场确认起点、场地净空、急停就绪。输入 go 回车发车，其他输入停机。')
    if sys.stdin.readline().rstrip('\r\n') != 'go':
        sys.exit('已取消发车。')
    with (Path.home() / 'icar_logs/match.start.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        check_round()
        if not client.service_is_ready():
            sys.exit('发车服务已断开，尚未发送指令。')
        future = client.call_async(Trigger.Request())
        print('已发送一次发车请求，等待小车回应。')
        rclpy.spin_until_future_complete(node, future, timeout_sec=8.0)
        if not future.done():
            sys.exit('发车请求已发送，回应超时，请确认现场停车，勿重复发车。')
        response = future.result()
        print(f'success={response.success} {response.message}')
        if not response.success:
            sys.exit('小车拒绝发车。')


if __name__ == '__main__':
    rclpy.init(args=[])
    node = rclpy.create_node('field2_manual_start')
    try:
        start_once(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
