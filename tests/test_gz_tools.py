"""Check the spawn description independently of the ROS arm description."""
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from compliant_controllers_gz.fr3_preview import preview_model
from compliant_controllers_tools.assembly import tool_xml
from compliant_controllers_tools.sim_tools import transforms


ARM = """<robot name="fr3">
  <link name="fr3_link7"/>
  <link name="fr3_link8"/>
  <joint name="flange" type="fixed">
    <parent link="fr3_link7"/><child link="fr3_link8"/>
    <origin xyz="0 0 0.107"/>
  </joint>
  <gazebo><plugin name="custom" filename="custom.so"/></gazebo>
</robot>"""


def test_gazebo_wrist(wrist_assembly):
    tools = tool_xml('fr3', 'fr3_link8', wrist_assembly)
    model = ET.fromstring(preview_model(ARM, tools))
    assert model.find("gazebo/plugin[@name='custom']") is not None
    assert len(model.findall('joint')) == 1
    wrist = model.find("link[@name='fr3_link7']")
    jaws = (('robotiq_85_base_link', 'left_xense', 'right_xense') if 'xense' in wrist_assembly
            else ('fr3_hand', 'fr3_leftfinger', 'fr3_rightfinger'))
    for name in ('ft_sensor_body', *jaws):
        mesh = wrist.find(f"visual[@name='preview_{name}_0']/geometry/mesh")
        assert mesh.get('filename').startswith('file:///')
    sensor = model.find("gazebo[@reference='fr3_link7']/sensor[@type='rgbd_camera']")
    assert sensor.findtext('topic') == '/fr3/d405'
    xyzrpy = np.fromstring(sensor.findtext('pose'), sep=' ')
    pose = transforms(ET.fromstring(tools))['d405_preview_optical_frame']
    np.testing.assert_allclose(xyzrpy[:3], pose[:3, 3] + [0, 0, .107])
    camera = Rotation.from_euler('xyz', xyzrpy[3:]).as_matrix()
    np.testing.assert_allclose(camera[:, 0], pose[:3, 2], atol=1e-10)
    np.testing.assert_allclose(camera[:, 2], -pose[:3, 1], atol=1e-10)


def test_no_camera_without_optical_frame():
    tools = '<robot name="tools"><link name="fr3_link8"/></robot>'
    assert ET.fromstring(preview_model(ARM, tools)).find('.//sensor') is None
