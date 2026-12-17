import numpy as np
from scipy.spatial.transform import Rotation

FLANGE = 'fr3_link8'


def pose(model, tip):
    tree = {j.find('child').get('link'): j for j in model.findall('joint')}
    result = np.eye(4)
    while tip != FLANGE:
        joint = tree.pop(tip)
        assert joint.get('type') == 'fixed', tip
        origin = joint.find('origin')
        if origin is not None:
            transform = np.eye(4)
            transform[:3, 3] = np.fromstring(origin.get('xyz', '0 0 0'), sep=' ')
            angles = np.fromstring(origin.get('rpy', '0 0 0'), sep=' ')
            transform[:3, :3] = Rotation.from_euler('xyz', angles).as_matrix()
            result = transform @ result
        tip = joint.find('parent').get('link')
    return result
