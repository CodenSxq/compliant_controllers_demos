"""Apply the Gazebo controller overrides after FZI has validated the tool model."""
import json

from launch import LaunchDescription
from launch.actions import OpaqueFunction, Shutdown
from launch_ros.actions import Node

from compliant_controllers_tools.assembly import identity


def setup(context):
    cfg = context.launch_configurations
    namespace = cfg['arm_namespace'].strip('/')
    manager = f'/{namespace}/controller_manager' if namespace else '/controller_manager'
    overrides = {}
    for name in ('friction_compensation_enabled', 'dithering_enabled', 'max_step_guard_enabled'):
        if cfg.get(name):
            overrides[name] = cfg[name].lower() in ('true', '1', 'yes')
    for name in ('impl_library', 'log_file'):
        if cfg.get(name):
            overrides[name] = cfg[name]
    _, _, tcp = identity(cfg['robot'], cfg['assembly'], cfg['tcp'], cfg['tool_parent'])
    if cfg.get('compliance_frame') and cfg['compliance_frame'] != tcp:
        raise ValueError('Select the mounted TCP with tcp, or leave compliance_frame empty')
    command = [
        '--manager', manager, '--robot', cfg['robot'], '--tools', cfg['assembly'],
        '--control-frame', cfg['tool_parent'], '--compliance-frame', tcp,
        '--controller', cfg['controller_name'], '--overrides', json.dumps(overrides),
    ]
    if cfg.get('gravity_compensation_enabled'):
        command.extend(['--gravity', cfg['gravity_compensation_enabled']])
    if cfg.get('start_controller', 'true').lower() in ('true', '1', 'yes'):
        command.append('--activate')
    return [Node(
        package='compliant_controllers_tools', executable='configure_tool_controller.py',
        arguments=command, output='screen',
        on_exit=lambda event, context: (
            [Shutdown(reason='Mounted controller startup failed')] if event.returncode else []
        ),
    )]


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=setup)])
