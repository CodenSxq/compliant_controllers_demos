"""Read the same ordered home configuration during generation and launch."""

from dataclasses import dataclass
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory


@dataclass(frozen=True)
class Profile:
    share: Path
    model: str
    hardware: str
    controller_file: str
    home: dict[str, float]
    controllers: tuple[str, ...] = ('cartesian_impedance_controller',)
    world_child: str = ''

    @classmethod
    def load(cls, package):
        share = Path(get_package_share_directory(package))
        settings = yaml.safe_load((share / 'config/mujoco.yaml').read_text())
        return cls(share=share, **settings)
