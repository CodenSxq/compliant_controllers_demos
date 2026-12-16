import unittest

from workspace_guard.geometry import check_box


class WorkspaceGeometryTest(unittest.TestCase):
    box = {"min_xyz_m": [0.0, -1.0, 1.0], "max_xyz_m": [2.0, 1.0, 4.0]}

    def test_accepts_non_cube_including_clearance_boundary(self):
        check_box(self.box, [0.25, 0.0, 2.0], [1.0, 0.75, 3.75], 0.25)

    def test_checks_both_measured_and_target_points(self):
        inside = [1.0, 0.0, 2.0]
        outside = [0.2, 0.0, 2.0]
        for measured, target in ((inside, outside), (outside, inside)):
            with self.subTest(measured=measured, target=target):
                with self.assertRaisesRegex(ValueError, "outside"):
                    check_box(self.box, measured, target, 0.25)

    def test_rejects_nonfinite_position(self):
        with self.assertRaisesRegex(ValueError, "finite"):
            check_box(self.box, [1.0, 0.0, 2.0], [float("nan"), 0.0, 2.0], 0.0)

    def test_rejects_clearance_that_collapses_workspace(self):
        with self.assertRaisesRegex(ValueError, "bounds or clearance"):
            check_box(self.box, [1.0, 0.0, 2.0], [1.0, 0.0, 2.0], 1.0)
