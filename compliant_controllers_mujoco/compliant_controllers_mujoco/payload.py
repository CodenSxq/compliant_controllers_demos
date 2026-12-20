"""Use the FR3 workcell Desk profile as a single, flange-frame payload."""

from dataclasses import dataclass
import json
import math
import xml.etree.ElementTree as ET


DESK_PROFILES = {
    'plate_kwr75b_hand_d405': 'fr3_kwr75b_hand_d405.endeffector-profile.json',
    'plate_kwr75b_robotiq_xense_d405': 'fr3_kwr75b_robotiq_xense_d405.endeffector-profile.json',
}
FLANGE = 'fr3_link8'


@dataclass(frozen=True)
class Payload:
    mass: float
    center: tuple[float, float, float]
    inertia: tuple[float, float, float, float, float, float]

    @classmethod
    def from_desk(cls, path):
        try:
            inertial = json.loads(path.read_text(encoding='utf-8'))['inertial']
            mass = float(inertial['mass'])
            center = tuple(float(inertial['centerOfMass'][key]) for key in 'xyz')
            inertia = tuple(float(inertial['inertia'][key])
                            for key in ('x11', 'x12', 'x13', 'x22', 'x23', 'x33'))
            if mass <= 0 or not all(math.isfinite(x) for x in (mass, *center, *inertia)):
                raise ValueError('expected a positive mass and finite inertial parameters')
        except (OSError, KeyError, TypeError, ValueError) as exc:
            raise ValueError(f'Cannot load Desk payload from {path}: {exc}') from exc
        return cls(mass, center, inertia)

    def urdf_inertial(self):
        inertial = ET.Element('inertial')
        ET.SubElement(inertial, 'origin', xyz=' '.join(map(str, self.center)))
        ET.SubElement(inertial, 'mass', value=str(self.mass))
        ET.SubElement(inertial, 'inertia', dict(zip(
            ('ixx', 'ixy', 'ixz', 'iyy', 'iyz', 'izz'), map(str, self.inertia))))
        return inertial

    def add_to_mjcf(self, scene):
        flange = scene.find(f".//body[@name='{FLANGE}']")
        if flange is None or flange.find('inertial') is not None:
            raise ValueError(f'Desk payload requires a massless {FLANGE} in the base MJCF')
        xx, xy, xz, yy, yz, zz = self.inertia
        ET.SubElement(flange, 'inertial', pos=' '.join(map(str, self.center)),
                      mass=str(self.mass), fullinertia=' '.join(map(str, (xx, yy, zz, xy, xz, yz))))


def fr3_payload(mode, assembly, parent):
    if mode == 'bare':
        return None
    if mode != 'desk':
        raise ValueError('FR3_SIM_PAYLOAD must be bare or desk')
    profile = DESK_PROFILES.get(assembly.replace(',', '_'))
    if profile is None or parent != FLANGE:
        raise ValueError(f'Desk payload requires assembly in {list(DESK_PROFILES)} on {FLANGE}')

    from ament_index_python.packages import PackageNotFoundError, get_package_share_path

    try:
        share = get_package_share_path('rlcl_workcell')
    except PackageNotFoundError as exc:
        raise ValueError('Desk payload requires the installed rlcl_workcell package') from exc
    return Payload.from_desk(share / 'config' / profile)
