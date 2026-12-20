"""Exercise scene preparation using the MuJoCo model-generation environment."""

import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_path
import numpy as np
import pytest

from compliant_controllers_tools.assembly import tool_xml
from compliant_controllers_tools.sim_tools import transforms


@pytest.fixture
def tool_scene(tmp_path, wrist_assembly):
    pytest.importorskip('mujoco')
    from compliant_controllers_mujoco.tools import prepare

    scene = get_package_share_path('compliant_controllers_fr3') / 'model/scene.xml'
    if not scene.is_file():
        pytest.skip('Run the FR3 model generator before exercising its mesh assets')
    xml = tool_xml('fr3', 'fr3_link8', wrist_assembly)
    output = tmp_path / 'scene.xml'
    prepare(scene, output, xml)
    return scene, output, xml


def test_fr3_tool_scene(tool_scene, wrist_assembly):
    import mujoco

    scene, output, xml = tool_scene
    arm = mujoco.MjModel.from_xml_path(str(scene))
    model = mujoco.MjModel.from_xml_path(str(output))
    assert model.nq == model.nv == model.nu == arm.nq == 7
    assert model.nmesh > arm.nmesh
    np.testing.assert_allclose(model.body_mass.sum(), arm.body_mass.sum())
    jaws = ('robotiq_85_base_link', 'left_xense', 'right_xense') if 'xense' in wrist_assembly else ('fr3_hand',)
    for name in ('ft_sensor_body', *jaws, 'd405_camera_envelope'):
        assert model.body(name).geomnum[0] > 0

    data = mujoco.MjData(model)
    data.qpos[:] = [0, -np.pi / 4, 0, -3 * np.pi / 4, 0, np.pi / 2, np.pi / 4]
    mujoco.mj_forward(model, data)
    flange = data.body('fr3_link8')
    optical = transforms(ET.fromstring(xml))['d405_preview_optical_frame']
    camera = data.camera('d405')
    rotation = flange.xmat.reshape(3, 3)
    np.testing.assert_allclose(camera.xpos, flange.xpos + rotation @ optical[:3, 3], atol=1e-8)
    np.testing.assert_allclose(camera.xmat.reshape(3, 3),
                               rotation @ optical[:3, :3] @ np.diag([1, -1, -1]), atol=1e-8)

    if 'xense' in wrist_assembly:
        from compliant_controllers_mujoco.payload import fr3_payload

        tree = ET.parse(output)
        payload = fr3_payload('desk', wrist_assembly, 'fr3_link8')
        payload.add_to_mjcf(tree.getroot())
        tree.write(output)
        loaded = mujoco.MjModel.from_xml_path(str(output))
        np.testing.assert_allclose(loaded.body_mass.sum() - arm.body_mass.sum(), 1.4173)
        np.testing.assert_allclose(loaded.body('fr3_link8').ipos, payload.center)


@pytest.mark.skipif(os.getenv('MUJOCO_GL') != 'egl', reason='Set MUJOCO_GL=egl for offscreen rendering')
def test_fr3_rgbd_motion(tool_scene):
    from compliant_controllers_mujoco.camera import Camera

    camera = Camera(tool_scene[1])
    try:
        q = np.array([0, -np.pi / 4, 0, -3 * np.pi / 4, 0, np.pi / 2, np.pi / 4])
        rgb, depth = camera.render(q)
        q[5] += 0.65
        moved_rgb, moved_depth = camera.render(q)
        info = camera.info()
        assert info.header.frame_id == 'd405_preview_optical_frame'
        assert rgb.shape == (info.height, info.width, 3) and rgb.dtype == np.uint8
        assert depth.shape == (info.height, info.width) and depth.dtype == np.float32
        assert np.isfinite(depth).all() and 0 < depth.min() < 0.3
        assert np.mean(np.abs(moved_rgb.astype(float) - rgb)) > 1
        assert np.mean(np.abs(moved_depth - depth)) > 0.001
    finally:
        camera.renderer.close()
