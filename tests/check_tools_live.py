"""Subscribe to the nine live sensor streams in one overlapping 20 s window."""

import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image

SIDES = ('left', 'right')
OUTPUTS = ('rectify', 'force', 'force_resultant')
WRENCH = '/ft_sensor/wrench'


def main():
    rclpy.init()
    node = rclpy.create_node('check_tools_live')
    topics = [f'/xense/{side}/{name}' for side in SIDES for name in OUTPUTS]
    topics.extend(['/camera/d405/color/image_raw', '/camera/d435/color/image_raw', WRENCH])
    stamps = {topic: [] for topic in topics}
    previous = {}

    def receive(topic, msg):
        history = stamps[topic]
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        assert stamp > 0 and (not history or stamp > history[-1]), (topic, stamp)
        frame = msg.header.frame_id
        if topic.startswith('/xense/'):
            assert frame == f'{topic.split("/")[2]}_xense', frame
        if isinstance(msg, WrenchStamped):
            f, t = msg.wrench.force, msg.wrench.torque
            assert all(map(math.isfinite, (f.x, f.y, f.z, t.x, t.y, t.z))), topic
        else:
            assert len(msg.data) == msg.height * msg.step > 0
            if topic.startswith('/camera/'):
                assert frame.startswith(topic.split('/')[2] + '_'), frame
                assert msg.encoding in ('rgb8', 'bgr8')
            elif topic.endswith('/rectify'):
                assert (msg.height, msg.width, msg.encoding, msg.step) == (700, 400, 'bgr8', 1200)
                assert previous.get(topic) != msg.data, f'Duplicate image on {topic}'
                previous[topic] = msg.data
            else:
                assert (msg.height, msg.width, msg.encoding, msg.step) == (35, 20, '32FC3', 240)
                assert np.isfinite(np.frombuffer(msg.data, '<f4')).all()
        history.append(stamp)

    # The remote 1 kHz wrist stream can arrive in bursts exceeding depth 5.
    wrist_qos = QoSProfile(depth=512, reliability=ReliabilityPolicy.BEST_EFFORT)
    for topic in topics:
        kind = WrenchStamped if topic == WRENCH or topic.endswith('/force_resultant') else Image
        node.create_subscription(kind, topic, lambda msg, key=topic: receive(key, msg),
                                 wrist_qos if topic == WRENCH else qos_profile_sensor_data)

    deadline = time.monotonic() + 45
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if all(stamps.values()):
            start = max(v[0] for v in stamps.values())
            end = min(v[-1] for v in stamps.values())
            if end - start >= 20 * 10**9:
                break
    else:
        raise TimeoutError({key: len(v) for key, v in stamps.items()})

    for topic, history in stamps.items():
        samples = stamps[topic] = [t for t in history if start <= t <= end]
        assert len(samples) > 1, topic
        hz = (len(samples) - 1) * 1e9 / (samples[-1] - samples[0])
        print(f'{topic}: {len(samples)} samples, {hz:.2f} Hz, '
              f'max gap {np.diff(samples).max()/1e6:.2f} ms')
    for topic in topics:
        assert node.count_publishers(topic) == 1, topic
        if topic != WRENCH:
            assert 28 <= len(stamps[topic]) * 1e9 / (end - start) <= 32, topic
    for side in SIDES:
        assert not node.count_publishers(f'/xense/{side}/force_norm')
        group = [stamps[f'/xense/{side}/{key}'] for key in OUTPUTS]
        assert all(seq == group[0] for seq in group), side
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
