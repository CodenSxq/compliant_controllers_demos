"""Evaluate installed launch conditions without starting any ROS processes."""
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_path
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.launch_description_sources import FrontendLaunchDescriptionSource
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
import pytest
import yaml


@pytest.mark.parametrize('setting,expected', [(None, False), ('true', True), ('false', False)])
def test_mujoco_rviz(monkeypatch, setting, expected):
    monkeypatch.delenv('SHOW_RVIZ', raising=False)
    if setting:
        monkeypatch.setenv('SHOW_RVIZ', setting)
    path = get_package_share_path('compliant_controllers_mujoco') / 'launch/include/simulate.xml'
    context = LaunchContext()
    actions = FrontendLaunchDescriptionSource(str(path)).get_launch_description(context).entities
    arg, = [a for a in actions if isinstance(a, DeclareLaunchArgument) and a.name == 'show_rviz']
    arg.execute(context)
    rviz, = [a for a in actions if isinstance(a, Node)
             and perform_substitutions(context, a.node_package) == 'rviz2']
    assert rviz.condition.evaluate(context) is expected


def test_robot_view(robot, parent):
    package = 'compliant_controllers_' + robot
    share = get_package_share_path(package)
    launch = ET.parse(share / 'launch/mujoco.launch.xml')
    include, = [i for i in launch.findall('include') if i.get('file').endswith('/simulate.xml')]
    assert include.find("arg[@name='robot_package']").get('value') == package
    view = yaml.safe_load((share / 'config/robot.rviz').read_text())['Visualization Manager']
    base = {'fr3': 'fr3_link0', 'lbr': 'lbr_link_0'}.get(robot, 'base_link')
    assert view['Global Options']['Fixed Frame'] == base
    assert parent in {d.get('Reference Frame') for d in view['Displays']}
