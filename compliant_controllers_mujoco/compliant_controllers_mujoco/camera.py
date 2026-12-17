"""Render aligned RGB and metric depth from measured joints in the prepared scene."""

import os
import sys
import time

os.environ.setdefault('MUJOCO_GL', 'egl')
import mujoco
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, JointState


WIDTH, HEIGHT = 640, 480


class Camera:
    def __init__(self, path):
        self.model = model = mujoco.MjModel.from_xml_path(str(path))
        self.data = mujoco.MjData(model)
        self.joints = [model.joint(i).name for i in range(model.njnt)]
        model.vis.global_.offwidth, model.vis.global_.offheight = WIDTH, HEIGHT
        model.vis.quality.offsamples = 0
        model.vis.map.znear = 0.003 / model.stat.extent
        self.renderer = mujoco.Renderer(model, height=HEIGHT, width=WIDTH)

    def render(self, positions):
        self.data.qpos[:] = positions
        mujoco.mj_forward(self.model, self.data)
        renderer = self.renderer
        renderer.update_scene(self.data, camera='d405')
        renderer.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 0
        color = renderer.render()
        renderer.enable_depth_rendering()
        depth = renderer.render()
        renderer.disable_depth_rendering()
        return color, depth

    def info(self):
        info = CameraInfo()
        info.header.frame_id = 'd405_preview_optical_frame'
        info.width, info.height = WIDTH, HEIGHT
        fovy = self.model.cam_fovy[self.model.camera('d405').id]
        f = float(HEIGHT / (2 * np.tan(np.deg2rad(fovy) / 2)))
        x, y = (WIDTH - 1) / 2, (HEIGHT - 1) / 2
        info.distortion_model, info.d = 'plumb_bob', [0.] * 5
        info.k = [f, 0., x, 0., f, y, 0., 0., 1.]
        info.r = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
        info.p = [f, 0., x, 0., 0., f, y, 0., 0., 0., 1., 0.]
        return info


class Publisher(Node):
    def __init__(self, camera):
        super().__init__('mujoco_d405')
        self.camera = camera
        self.streams = []
        for channel, topic, encoding in [('color', 'image_raw', 'rgb8'), ('depth', 'image_rect_raw', '32FC1')]:
            base = '/camera/d405/' + channel + '/'
            self.streams.append((self.create_publisher(Image, base + topic, 1),
                                 self.create_publisher(CameraInfo, base + 'camera_info', 1), encoding))
        self.next_frame = 0.
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(JointState, '/joint_states', self.update, qos)

    def update(self, msg):
        now = time.monotonic()
        if now < self.next_frame or len(msg.name) != len(msg.position):
            return
        positions = dict(zip(msg.name, msg.position))
        if not positions.keys() >= set(self.camera.joints):
            return
        q = [positions[name] for name in self.camera.joints]
        if not np.isfinite(q).all():
            return
        self.next_frame = now + 0.125
        info = self.camera.info()
        info.header.stamp = msg.header.stamp
        for (pub, calibration, encoding), pixels in zip(self.streams, self.camera.render(q)):
            image = Image()
            image.header = info.header
            image.width, image.height, image.encoding = WIDTH, HEIGHT, encoding
            image.step = pixels.nbytes // HEIGHT
            image.data.frombytes(pixels.tobytes())
            calibration.publish(info)
            pub.publish(image)


if __name__ == '__main__':
    rclpy.init()
    camera = Camera(sys.argv[1])
    node = Publisher(camera)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        camera.renderer.close()
        node.destroy_node()
        rclpy.try_shutdown()
