"""RealSense camera with an optional mount transform."""

from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    serial = arg('camera_serial_no').lstrip('_')
    name = arg('camera_name')
    driver = PathJoinSubstitution([FindPackageShare('realsense2_camera'), 'launch', 'rs_launch.py'])
    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(driver),
        launch_arguments={
            'device_type': arg('device_type'),
            'serial_no': '_' + serial if serial and serial != 'auto' else "''",
            'camera_name': name,
            'camera_namespace': arg('camera_namespace'),
            'publish_tf': 'true',
            'base_frame_id': 'link',
            'enable_color': 'true',
        }.items(),
    )
    actions = [GroupAction(scoped=True, forwarding=False, actions=[camera])]
    if arg('mount_frame'):
        actions.append(
            Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name=name + '_mount_tf',
                arguments=['--frame-id', arg('mount_frame'), '--child-frame-id', name + '_link'],
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=setup)])
