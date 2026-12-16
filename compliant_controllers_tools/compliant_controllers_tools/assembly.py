"""Tool identities shared by the model provider and controller client."""


def selection(value):
    parts = value.split(',')
    unknown = set(parts) - {'kwr75b', 'onrobot', 'robotiq', 'hand', 'd405'}
    if unknown or len(parts) != len(set(parts)):
        raise ValueError(f'Unknown or duplicate demo tools: {value}')
    if {'kwr75b', 'onrobot'} <= set(parts) or {'hand', 'robotiq'} <= set(parts):
        raise ValueError('Select at most one force sensor and one gripper')
    return set(parts)


def identity(robot, tools, tcp='auto'):
    parts = selection(tools)
    frames = {
        'robotiq': 'robotiq_85_base_link', 'hand': robot + '_hand_tcp',
        'kwr75b': 'ft_sensor', 'onrobot': 'onrobot_tool_mount_link',
        'd405': 'd405_preview_optical_frame',
    }
    tips = [tip for part, tip in frames.items() if part in parts]
    if tcp == 'auto':
        tcp = tips[0]
    if tcp not in tips:
        raise ValueError(f'{tcp} is not a tip of {tools}')
    return '_'.join(sorted(parts)), tips, tcp
