"""Local ROS graph test: synthetic camera input and missing-model refusal only."""
import json
import os
from pathlib import Path
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from land_clearance_real.ground_vision import GroundVision


def main():
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or os.environ.get('ROS_DOMAIN_ID') != '197':
        raise RuntimeError('Ground smoke requires isolated localhost domain 197')
    rclpy.init()
    vision, observer = None, None
    executor = SingleThreadedExecutor()
    try:
        vision = GroundVision()
        observer = rclpy.create_node('ground_contract_probe')
        executor.add_node(vision); executor.add_node(observer)
        results = []
        subscription = observer.create_subscription(String, '/mission/vision',
            lambda msg: results.append(json.loads(msg.data)), 10)
        requests = observer.create_publisher(String, '/mission/vision_request', 10)
        camera = observer.create_publisher(Image, '/camera/image', qos_profile_sensor_data)
        deadline, sent_at = time.monotonic()+6., 0.
        while time.monotonic() < deadline and not results:
            executor.spin_once(timeout_sec=.01)
            now = time.monotonic()
            if now-sent_at >= .1:
                requests.publish(String(data=json.dumps({'mode': 'ground', 'point': 1, 'token': 7})))
                image = Image()
                image.header.stamp = observer.get_clock().now().to_msg()
                image.width, image.height, image.step, image.encoding = 10, 10, 30, 'rgb8'
                image.data = bytes([127]*300)
                camera.publish(image)
                sent_at = now
        assert results, 'no ground result received'
        result = results[-1]
        assert (result['mode'], result['point'], result['token']) == ('ground', 1, 7)
        assert result['stamp_valid'] and result['stamp_source'] == 'camera_header'
        assert result['items'] == [] and result['reason'] == 'model unavailable'
        assert not observer.get_publishers_info_by_topic('/cmd_vel')
        report = {'missing_model_rejected': True, 'camera_header_preserved': True,
                  'result_context': [result['mode'], result['point'], result['token']],
                  'cmd_vel_publishers': 0}
        print('PASS isolated ground ROS graph:', json.dumps(report))
        output = Path('/verification')
        if output.is_dir():
            (output/'ground-smoke.json').write_text(json.dumps(report, indent=2))
    finally:
        for node in (observer, vision):
            if node is not None:
                executor.remove_node(node); node.destroy_node()
        executor.shutdown()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
