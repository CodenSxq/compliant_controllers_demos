"""FR3 preset TCPs and the independent FZI planning catalog."""

from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import xacro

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
FILES = {
    'bare': 'fr3_arm',
    'onrobot': 'fr3_onrobot_ft',
    'robotiq': 'fr3_robotiq_2f_85',
    'onrobot_robotiq': 'fr3_onrobot_ft_robotiq_2f_85',
}


def description(assembly):
    share = Path(get_package_share_directory('fr3_tools'))
    path = share / 'urdf' / (FILES.get(assembly, 'fr3_tool_stack') + '.urdf.xacro')
    return path, {
        'tool_stack': assembly.replace('_', ','),
        'ros2_control': 'false',
        'include_ros2_control': 'false',
    }


def render(assembly):
    path, mappings = description(assembly)
    return ET.fromstring(xacro.process_file(str(path), mappings=mappings).toxml())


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
