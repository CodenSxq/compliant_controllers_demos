"""Read the same ordered home configuration during generation and launch."""

from dataclasses import dataclass, replace
import json
import math
import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory

FR3_HOME_TASKS = {
    'plate_kwr75b_hand_d405': 'q_home.task',
    'plate_kwr75b_robotiq_xense_d405': 'q_home_robotiq.task',
}


@dataclass(frozen=True)
class Profile:
    share: Path
    model: str
    hardware: str
    controller_file: str
    home: dict[str, float]
    controllers: tuple[str, ...] = ('cartesian_impedance_controller',)

    @classmethod
    def load(cls, package):
        share = Path(get_package_share_directory(package))
        settings = yaml.safe_load((share / 'config/mujoco.yaml').read_text())
        return cls(share=share, **settings)

    def with_assembly_home(self, assembly):
        task = FR3_HOME_TASKS.get(assembly.replace(',', '_'))
        if (self.model != 'fr3' or task is None
                or os.getenv('FR3_ASSEMBLY_PACKAGE') != 'rlcl_workcell'):
            return self

        path = Path(get_package_share_directory('rlcl_workcell')) / 'desk' / 'task' / task
        try:
            poses = json.loads(path.read_text(encoding='utf-8'))['parameter']['parameterized_poses']
            angles = poses[0]['pose_with_joint_angles']['joint_angles']
            if (not isinstance(angles, list) or len(angles) != 7
                    or not all(type(q) in (int, float) and math.isfinite(q) for q in angles)):
                raise ValueError('expected seven finite joint angles in radians')
        except (OSError, ValueError, KeyError, IndexError, TypeError, OverflowError) as exc:
            raise ValueError(f'Cannot load FR3 home from {path}: {exc}') from exc

        # Desk stores J1 through J7. Keep the controller joint order from the profile.
        by_name = {f'fr3_joint{i}': q for i, q in enumerate(angles, 1)}
        return replace(self, home={name: by_name[name] for name in self.home})
