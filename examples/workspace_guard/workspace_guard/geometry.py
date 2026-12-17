"""Axis-aligned workspace bounds in the configured reference frame."""
import math


def check_box(box, measured_xyz, target_xyz, clearance_m, *, expected_side_m=None):
    if not math.isfinite(clearance_m) or clearance_m < 0:
        raise ValueError('Invalid workspace clearance')
    lo, hi = box['min_xyz_m'], box['max_xyz_m']
    for vector in (lo, hi, measured_xyz, target_xyz):
        if len(vector) != 3 or not all(math.isfinite(x) for x in vector):
            raise ValueError('Expected three finite coordinates')
    for a, b, current, goal in zip(lo, hi, measured_xyz, target_xyz):
        if expected_side_m is not None and not math.isclose(
            b - a, expected_side_m, rel_tol=0, abs_tol=1e-10
        ):
            raise ValueError(f'Expected {expected_side_m:g} m workspace side')
        if a + clearance_m >= b - clearance_m:
            raise ValueError('Invalid workspace bounds or clearance')
        if min(current, goal) < a + clearance_m or max(current, goal) > b - clearance_m:
            raise ValueError('TCP outside allowed workspace')
