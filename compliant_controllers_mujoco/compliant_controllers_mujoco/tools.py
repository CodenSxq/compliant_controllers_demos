"""Prepare a private MJCF with the expanded, zero-position tool visuals."""

from pathlib import Path
import sys
import xml.etree.ElementTree as ET

from compliant_controllers_tools.sim_tools import read_tools, transforms
from trimesh.transformations import quaternion_from_matrix

from .model import add_visuals


def prepare(scene, output, description, parent='fr3_link8'):
    scene = scene.resolve()
    root = ET.parse(scene).getroot()
    # The private scene lives outside the original mesh directory.
    for mesh in root.findall('asset/mesh[@file]'):
        mesh.set('file', str(scene.parent / mesh.get('file')))
    flange = root.find(f".//body[@name='{parent}']")
    if flange is None:
        raise ValueError(f'Missing MuJoCo tool parent: {parent}')
    robot = ET.fromstring(description)
    for name, pose in transforms(robot, parent).items():
        if name == parent:
            continue
        # Keep the seven controlled axes. Tools add no joints, mass or contacts.
        body = ET.SubElement(flange, 'body', name=name,
                             pos=' '.join(map(str, pose[:3, 3])),
                             quat=' '.join(map(str, quaternion_from_matrix(pose))))
        if name == 'd405_preview_optical_frame':
            # Optical +Z forward and +Y down become MuJoCo -Z and +Y.
            ET.SubElement(body, 'camera', name='d405', quat='0 1 0 0', fovy='58')
    add_visuals(robot, root, output.parent)
    ET.ElementTree(root).write(output, encoding='unicode')


if __name__ == '__main__':
    prepare(Path(sys.argv[1]), Path(sys.argv[2]), read_tools(), sys.argv[3])
