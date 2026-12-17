"""FR3 preset TCPs and the independent FZI planning catalog."""

from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import xacro
from compliant_controllers_tools.assembly import external_assemblies, tool_xml, workcell_assemblies
from compliant_controllers_tools.fzi import combine

FLANGE = 'fr3_link8'
HAND = 'fr3_hand_tcp'
FT = 'ft_sensor'
CAM = 'd405_preview_optical_frame'
RQ = 'robotiq_85_base_link'
HEX = ['onrobot_tool_mount_link', 'onrobot_fts_link']
TIPS = {
    'bare': [FLANGE],
    'hand': [HAND],
    'kwr75b': [FT],
    'kwr75b_hand': [HAND, FT],
    'hand_d405': [HAND, CAM],
    'kwr75b_hand_d405': [HAND, FT, CAM],
    'onrobot': HEX,
    'robotiq': [RQ],
    'onrobot_robotiq': [RQ, *HEX, 'franka_desk_ee_tcp'],
}
URDF = Path(get_package_share_directory('compliant_controllers_fr3')) / 'urdf'
FILES = {
    'bare': URDF / 'fr3_arm.urdf.xacro',
    'onrobot': URDF / 'fr3_onrobot_ft.urdf.xacro',
    'robotiq': URDF / 'fr3_robotiq_2f_85.urdf.xacro',
    'onrobot_robotiq': URDF / 'fr3_onrobot_ft_robotiq_2f_85.urdf.xacro',
}


for name, (path, tips) in workcell_assemblies('fr3').items():
    FILES[name] = path
    TIPS[name] = tips

for name, (_, tips) in external_assemblies().items():
    if name in TIPS or name == 'none':
        raise ValueError(f'Custom tool name {name} conflicts with an FR3 preset')
    FILES[name] = FILES['bare']
    TIPS[name] = tips


def description(assembly):
    path = FILES.get(assembly, URDF / 'fr3_tool_stack.urdf.xacro')
    return path, {
        'tool_stack': assembly.replace('_', ','),
        'ros2_control': 'false',
        'include_ros2_control': 'false',
    }


def render(assembly):
    path, mappings = description(assembly)
    xml = xacro.process_file(str(path), mappings=mappings).toxml()
    if assembly in external_assemblies():
        xml, _, _ = combine(xml, tool_xml('fr3', FLANGE, assembly), FLANGE)
    return ET.fromstring(xml)


def fixed(model, parent, child, xyz='0 0 0'):
    ET.SubElement(model, 'link', name=child)
    j = ET.SubElement(model, 'joint', name=child + '_mount_joint', type='fixed')
    ET.SubElement(j, 'parent', link=parent)
    ET.SubElement(j, 'child', link=child)
    ET.SubElement(j, 'origin', xyz=xyz)


def catalog():
    robot = render('bare')
    semantic = ET.Element('robot', name=robot.get('name'))
    arm = ET.SubElement(semantic, 'group', name='arm')
    ET.SubElement(arm, 'chain', base_link='fr3_link0', tip_link=FLANGE)
    params = {}
    tools = [(name, tips) for name, tips in TIPS.items() if name != 'bare']
    for index, (name, tips) in enumerate(tools):
        prefix = name + '__'
        adapter = prefix + 'adapter'
        dock = name + '_dock'
        fixed(robot, 'world', dock, f'{index * 0.3} 1 0')
        # FZI regenerates this attachment as an identity transform. Keep every
        # original mount joint (including parallel camera branches) below it.
        fixed(robot, dock, adapter)
        demo = render(name)
        params[name] = dict(root_link=adapter, tip_links=[prefix + tip for tip in tips])
        group = ET.SubElement(semantic, 'group', name=name + '_group')
        ET.SubElement(group, 'link', name=adapter)
        links = {FLANGE}
        pending = [FLANGE]
        while pending:
            parent = pending.pop()
            for joint in demo.findall('joint'):
                if joint.find('parent').get('link') != parent:
                    continue
                child = joint.find('child').get('link')
                assert child not in links
                links.add(child)
                pending.append(child)
                joint.set('name', prefix + joint.get('name'))
                joint.find('parent').set('link', adapter if parent == FLANGE else prefix + parent)
                joint.find('child').set('link', prefix + child)
                mimic = joint.find('mimic')
                if mimic is not None:
                    mimic.set('joint', prefix + mimic.get('joint'))
                robot.append(joint)
        for link in demo.findall('link'):
            if link.get('name') in links and link.get('name') != FLANGE:
                link.set('name', prefix + link.get('name'))
                robot.append(link)
                ET.SubElement(group, 'link', name=link.get('name'))
    params['tools'] = list(params)
    return robot, semantic, params


def public_model(kinematics):
    """Remove the private FZI attachment without changing any public frame."""
    model = ET.fromstring(kinematics)
    adapter = model.find("link[@name='tool_adapter']")
    if adapter is None:
        return model
    joint = model.find("joint/child[@link='tool_adapter']/..")
    if (joint is None or joint.get('type') != 'fixed'
            or joint.find('parent').get('link') != FLANGE):
        raise ValueError('Unexpected FZI attachment')
    origin = joint.find('origin')
    if origin is not None:
        for key in ('xyz', 'rpy'):
            if any(float(v) != 0 for v in origin.get(key, '0 0 0').split()):
                raise ValueError('FZI attachment must be an identity transform')
    for parent in model.findall("joint/parent[@link='tool_adapter']"):
        parent.set('link', FLANGE)
    model.remove(joint)
    model.remove(adapter)
    return model


def with_arm_interface(kinematics, driver):
    """Append only the Franka driver block to the resolved tool model."""
    model = public_model(kinematics)
    blocks = ET.fromstring(driver).findall('ros2_control')
    if model.find('ros2_control') is not None or len(blocks) != 1:
        raise ValueError('Expected a kinematic model and one FR3 hardware block')
    arm = blocks[0]
    if arm.findtext('hardware/plugin') != 'franka_hardware/FrankaHardwareInterface':
        raise ValueError('Unexpected hardware plugin in the FR3 arm description')
    joints = {joint.get('name') for joint in model.findall('joint')}
    if any(joint.get('name') not in joints for joint in arm.findall('joint')):
        raise ValueError('FR3 hardware joints do not match the mounted model')
    model.append(arm)
    return ET.tostring(model, encoding='unicode')
