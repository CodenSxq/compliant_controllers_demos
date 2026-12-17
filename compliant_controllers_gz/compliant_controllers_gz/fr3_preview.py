"""Gazebo-only visuals and RGB-D sensor for the FR3 wrist."""

import math
from pathlib import Path
import warnings
import xml.etree.ElementTree as ET

import numpy as np
from ament_index_python.packages import get_package_share_directory
from scipy.spatial.transform import Rotation

from compliant_controllers_tools.sim_tools import origin, transforms


OPTICAL = 'd405_preview_optical_frame'
WIDTH, HEIGHT = 640, 480
FOCAL = HEIGHT / (2 * math.tan(math.radians(58) / 2))


def _values(seq):
    return ' '.join(str(float(v)) for v in seq)


def _rpy(matrix):
    # The sensor connector has a pitch of pi/2. Any equivalent URDF RPY is valid.
    with warnings.catch_warnings():
        warnings.filterwarnings('ignore', message='Gimbal lock detected')
        return Rotation.from_matrix(matrix).as_euler('xyz')


def _camera(root, pose):
    # Gazebo camera axes (+X forward, +Y left, +Z up) in ROS optical coordinates.
    axes = np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]])
    angles = _rpy(pose[:3, :3] @ axes)
    extension = ET.SubElement(root, 'gazebo', reference='fr3_link7')
    sensor = ET.SubElement(extension, 'sensor', name='d405', type='rgbd_camera')
    ET.SubElement(sensor, 'pose').text = _values([*pose[:3, 3], *angles])
    ET.SubElement(sensor, 'topic').text = '/fr3/d405'
    ET.SubElement(sensor, 'always_on').text = 'true'
    ET.SubElement(sensor, 'update_rate').text = '8'
    camera = ET.SubElement(sensor, 'camera')
    ET.SubElement(camera, 'horizontal_fov').text = str(2 * math.atan(WIDTH / (2 * FOCAL)))
    image = ET.SubElement(camera, 'image')
    ET.SubElement(image, 'width').text = str(WIDTH)
    ET.SubElement(image, 'height').text = str(HEIGHT)
    ET.SubElement(image, 'format').text = 'R8G8B8'
    clip = ET.SubElement(camera, 'clip')
    ET.SubElement(clip, 'near').text = '0.01'
    ET.SubElement(clip, 'far').text = '10'


def preview_model(arm_xml, tool_xml):
    """Freeze preview visuals on the last dynamic link, before SDFormat lumps fixed joints."""
    arm = ET.fromstring(arm_xml)
    tools = ET.fromstring(tool_xml)
    wrist = arm.find("link[@name='fr3_link7']")
    flange = transforms(arm, 'fr3_link7')['fr3_link8']
    poses = transforms(tools)
    for link in tools.findall('link'):
        name = link.get('name')
        for index, visual in enumerate(link.findall('visual')):
            pose = flange @ poses[name] @ origin(visual)
            visual.set('name', f'preview_{name}_{index}')
            placement = visual.find('origin')
            if placement is None:
                placement = ET.SubElement(visual, 'origin')
            placement.set('xyz', _values(pose[:3, 3]))
            placement.set('rpy', _values(_rpy(pose[:3, :3])))
            mesh = visual.find('geometry/mesh')
            if mesh is not None and mesh.get('filename').startswith('package://'):
                package, path = mesh.get('filename')[10:].split('/', 1)
                asset = Path(get_package_share_directory(package)) / path
                if not asset.is_file():
                    raise FileNotFoundError(asset)
                mesh.set('filename', asset.as_uri())
            wrist.append(visual)
    if OPTICAL in poses:
        _camera(arm, flange @ poses[OPTICAL])
    return ET.tostring(arm, encoding='unicode')
