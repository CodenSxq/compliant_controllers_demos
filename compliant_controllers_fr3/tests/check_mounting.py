#!/usr/bin/env python3
"""Offline mounting audit using cylindrical holes extracted from the actual STLs.

Run after sourcing the workspace: python3 compliant_controllers_fr3/tests/check_mounting.py
Requires numpy, scipy, trimesh and xacro. The axial checks verify the modeled
adapter seat and sensor frame as well as the TCP from the end-effector profile.
"""
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import trimesh
import xacro
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from ament_index_python.packages import get_package_share_directory

ROOT = Path(__file__).resolve().parents[1]

def holes(path, radius, z, transform=None):
    mesh = trimesh.load(path, force='mesh')
    if transform is not None:
        mesh.apply_transform(transform)
    vertical = np.abs(mesh.face_normals[:, 2]) < 1e-4
    adj = mesh.face_adjacency
    adj = adj[vertical[adj].all(axis=1)]
    graph = coo_matrix((np.ones(2*len(adj)),
        (np.r_[adj[:, 0], adj[:, 1]], np.r_[adj[:, 1], adj[:, 0]])),
        shape=(len(mesh.faces), len(mesh.faces)))
    _, labels = connected_components(graph)
    result = []
    for label in np.unique(labels[vertical]):
        faces = np.where((labels == label) & vertical)[0]
        if len(faces) < 12:
            continue
        vertices = mesh.vertices[np.unique(mesh.faces[faces])]
        xy = vertices[:, :2]
        fit = np.linalg.lstsq(np.c_[2*xy, np.ones(len(xy))],
                             (xy*xy).sum(axis=1), rcond=None)[0]
        radii = np.linalg.norm(xy-fit[:2], axis=1)
        if (radii.std() < .02 and abs(radii.mean()-radius) < .02
                and vertices[:, 2].min() <= z <= vertices[:, 2].max()):
            result.append([*fit[:2]/1000, z/1000, 1])
    return np.array(result)

def matrix(origin):
    if origin is None:
        return np.eye(4)
    t = trimesh.transformations.euler_matrix(*map(float, origin.get('rpy', '0 0 0').split()))
    t[:3, 3] = list(map(float, origin.get('xyz', '0 0 0').split()))
    return t

root = ET.fromstring(xacro.process_file(str(ROOT/'urdf/fr3_kwr75b_d405.urdf.xacro'),
    mappings={'show_fasteners': 'true', 'ros2_control': 'false'}).toxml())
joints = {j.find('child').get('link'): j for j in root.findall('joint')}
def pose(link):
    if link == 'fr3_link8':
        return np.eye(4)
    joint = joints[link]
    return pose(joint.find('parent').get('link')) @ matrix(joint.find('origin'))

def check(label, a, b, count):
    assert len(a) == len(b) == count, (label, len(a), len(b))
    distances = np.linalg.norm(a[:, None, :2]-b[None, :, :2], axis=2)
    assert len(set(distances.argmin(axis=1))) == count
    error = distances.min(axis=1).max()
    assert error < 1e-6, (label, error)
    print(f'PASS {label}: {count} axes, max lateral error {error*1000:.6f} mm')

share = Path(get_package_share_directory('kunwei_ft_driver'))/'meshes'
adapter = pose('ft_sensor_mount')
body = pose('ft_sensor_body')
m6 = holes(share/'50-4-m6-adapter.stl', 3.3, 1)
m4 = holes(share/'50-4-m6-adapter.stl', 1.65, 3)
sensor_bottom = holes(share/'kwr75b.stl', 2.15, 4)
sensor_top = holes(share/'kwr75b.stl', 2.5, 28)
robot_pattern = np.array([[.025*np.cos(a), .025*np.sin(a), 0, 1]
                         for a in np.deg2rad([45, 135, 225, 315])])
platform_visual = root.find("link[@name='d405_platform']/visual")
platform = pose('d405_platform') @ matrix(platform_visual.find('origin'))
def mesh_path(visual):
    uri = visual.find('geometry/mesh').get('filename')
    package, path = uri.removeprefix('package://').split('/', 1)
    assert package == 'compliant_controllers_tools', uri
    return Path(get_package_share_directory(package)) / path

platform_path = mesh_path(platform_visual)
holder_path = mesh_path(root.find("link[@name='d405_holder']/visual"))
platform_m6 = holes(platform_path, 3.3, 1)
check('platform to robot ISO 50-4 M6 pattern', (platform@platform_m6.T).T, robot_pattern, 4)
platform_dowel = holes(platform_path, 3.1, 1)
check('platform dowel to robot flange dowel', (platform@platform_dowel.T).T,
      np.array([[.025, 0, 0, 1]]), 1)
holder_to_plate = np.linalg.inv(platform) @ pose('d405_holder')
holder_to_plate[:3, 3] *= 1000
holder_m4 = holes(holder_path, 2.25, -2, holder_to_plate)
platform_m4 = holes(platform_path, 2.25, 1)
selected = np.linalg.norm(holder_m4[:, None, :2]-platform_m4[None, :, :2], axis=2).argmin(axis=1)
check('fork to platform M4 pattern', holder_m4, platform_m4[selected], 4)
platform_bounds = trimesh.load(platform_path).bounds
assert np.allclose(platform_bounds[:, 2], [0, 3])
holder_mesh = trimesh.load(holder_path)
holder_mesh.apply_transform(holder_to_plate)
for center in holder_m4:
    lateral_distances = np.linalg.norm(holder_mesh.vertices[:, :2] - 1000*center[:2], axis=1)
    at_hole = np.isclose(lateral_distances, 2.25, atol=1e-4)
    assert np.isclose(holder_mesh.vertices[at_hole, 2].max(), 0, atol=1e-4)
check('adapter to specified robot ISO 50-4 M6 pattern', (adapter@m6.T).T, robot_pattern, 4)
check('adapter to sensor actual M4 mesh holes', (adapter@m4.T).T, (body@sensor_bottom.T).T, 6)
check('M4 screw visuals to sensor mesh holes',
      np.array([pose(f'sensor_adapter_M4_{i}')[:, 3] for i in range(1, 7)]),
      (body@sensor_bottom.T).T, 6)
# Two Hand bolts select opposite holes from the four top sensor holes.
hand_screws = np.array([pose(f'hand_mount_M6_{i}')[:, 3] for i in (1, 2)])
top = (body@sensor_top.T).T
selected = np.linalg.norm(hand_screws[:, None, :2]-top[None, :, :2], axis=2).argmin(axis=1)
check('Hand M6 screw visuals to sensor top mesh holes', hand_screws, top[selected], 2)
hand = pose('fr3_hand')
expected_hand = (hand@np.array([[.025, 0, 0, 1], [-.025, 0, 0, 1]]).T).T
check('Hand M6 axes to screw visuals', expected_hand, hand_screws, 2)
sensor = pose('ft_sensor')
assert np.allclose(adapter[:3, 3], [0, 0, .003])
assert np.allclose(sensor[:3, 3], [0, 0, .0405])
assert np.allclose(sensor[:3, :3], np.diag([-1, -1, 1]))
print('PASS adapter seated on platform and sensor frame at z 40.5 mm, yaw 180 degrees')
expected_z = .1364
assert np.allclose(pose('fr3_hand_tcp')[:3, 3], [0, 0, expected_z])
assert np.isclose(np.arctan2(pose('fr3_hand_tcp')[1, 0], pose('fr3_hand_tcp')[0, 0]), -np.pi/4)
print(f'PASS TCP: z {expected_z*1000:.1f} mm, yaw -45 degrees')
optical_in_tcp = np.linalg.inv(pose('fr3_hand_tcp')) @ pose('d405_preview_optical_frame')
camera_position = optical_in_tcp[:3, 3]
assert camera_position[0] > 0 and np.isclose(camera_position[1], 0)
camera_to_tcp = -camera_position / np.linalg.norm(camera_position)
assert optical_in_tcp[:3, 2] @ camera_to_tcp > np.cos(np.deg2rad(12))
print('PASS default camera on TCP +X side with optical axis aimed toward the fingers')
print('AXIAL LIMITATION: illustrative Hand M6 screws overrun the modelled 6 mm threaded depth by 2 mm.')
