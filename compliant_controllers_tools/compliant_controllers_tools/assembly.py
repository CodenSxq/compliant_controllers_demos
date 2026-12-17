"""Assembly names, fixed TCPs and user-supplied tool descriptions."""

from functools import lru_cache
import os
from pathlib import Path
import xml.etree.ElementTree as ET


@lru_cache
def load_assemblies(package, filename='assemblies.yaml'):
    from ament_index_python.packages import get_package_share_directory
    import yaml

    share = Path(get_package_share_directory(package))
    config = share / 'config' / filename
    result = {}
    for name, spec in yaml.safe_load(config.read_text(encoding='utf-8')).items():
        tips = spec['tips']
        if not isinstance(tips, list) or not tips or not all(isinstance(t, str) and t for t in tips):
            raise ValueError(f'{config}: {name} needs a list of TCP frames')
        result[name] = (share / 'urdf' / spec['urdf'], tips)
    return result


def external_assemblies():
    package = os.getenv('TOOL_ASSEMBLY_PACKAGE')
    return load_assemblies(package) if package else {}


def workcell_assemblies(robot):
    """Existing workcell packages describe the entire arm, including the tools."""
    package = os.getenv(f'{robot.upper()}_ASSEMBLY_PACKAGE')
    return load_assemblies(package, f'{robot}_assemblies.yaml') if package else {}


def driver_parts(assembly):
    """Only the built-in drivers are started here. Standalone tools own their drivers."""
    return set() if assembly == 'bare' or assembly in external_assemblies() else set(assembly.split('_'))


def selection(value):
    parts = value.replace('_', ',').split(',')
    unknown = set(parts) - {'kwr75b', 'onrobot', 'robotiq', 'hand', 'd405'}
    if unknown or len(parts) != len(set(parts)):
        raise ValueError(f'Unknown or duplicate tools: {value}')
    if {'kwr75b', 'onrobot'} <= set(parts) or {'hand', 'robotiq'} <= set(parts):
        raise ValueError('Select at most one force sensor and one gripper')
    return set(parts)


def identity(robot, tools, tcp='auto', parent=None):
    name = tools.replace(',', '_')
    external = external_assemblies().get(name) or workcell_assemblies(robot).get(name)
    if external:
        tips = external[1]
    else:
        parts = selection(tools)
        frames = {
            'robotiq': 'robotiq_85_base_link', 'hand': robot + '_hand_tcp',
            'kwr75b': 'ft_sensor', 'onrobot': 'onrobot_tool_mount_link',
            'd405': 'd405_preview_optical_frame',
        }
        tips = [tip for part, tip in frames.items() if part in parts]
        if 'onrobot' in parts:
            tips.append('onrobot_fts_link')
            if robot == 'fr3' and 'robotiq' in parts:
                tips.append('franka_desk_ee_tcp')
    if tcp == 'auto':
        tcp = tips[0]
    if tcp not in tips and tcp != parent:
        raise ValueError(f'{tcp} is not a tip of {tools}')
    return name, tips, tcp


def _flange_subtree(model, parent):
    """Keep the branches below the flange and leave the simulator arm untouched."""
    tool = ET.Element('robot', name='end_effector')
    ET.SubElement(tool, 'link', name=parent)
    pending = [parent]
    seen = {parent}
    while pending:
        link = pending.pop()
        for joint in model.findall(f"joint/parent[@link='{link}']/.."):
            child = joint.find('child').get('link')
            if child in seen:
                raise ValueError(f'Duplicate tool link {child}')
            seen.add(child)
            pending.append(child)
            tool.extend([joint, model.find(f"link[@name='{child}']")])
    return ET.tostring(tool, encoding='unicode')


def tool_xml(robot, parent, assembly):
    from ament_index_python.packages import get_package_share_directory
    import xacro

    workcell = workcell_assemblies(robot).get(assembly)
    if workcell:
        model = xacro.process_file(str(workcell[0]), mappings={
            'tool_stack': assembly.replace('_', ','),
            'ros2_control': 'false', 'include_ros2_control': 'false',
        })
        return _flange_subtree(ET.fromstring(model.toxml()), parent)
    external = external_assemblies().get(assembly)
    if external:
        path = external[0]
    else:
        share = Path(get_package_share_directory('compliant_controllers_tools'))
        path = share / 'urdf/end_effector.urdf.xacro'
    return xacro.process_file(str(path), mappings={
        'parent': parent, 'robot': robot, 'tools': assembly.replace('_', ','),
    }).toxml()
