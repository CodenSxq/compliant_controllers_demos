# Working on Workspace Guard

- Target ROS 2 Humble.
- Keep `workspace_guard/geometry.py` independent of ROS. It owns box geometry and clearance checks.
- Keep TF, timestamp, and optional Range checks in `workspace_guard/admission.py`. Read command poses through the `evaluate_pose(header, target_frame, pose)` adapter boundary.
- Keep robot-specific message translation and relay logic in `workspace_guard/cartesian_example.py`.
- Preserve rejection order and fail-closed behavior when refactoring admission. Treat changes to frames, timestamps, tolerances, and forwarding behavior as explicit behavior changes.
- Run geometry and admission tests with `colcon test --packages-select workspace_guard` from the workspace root. Run colcon from the workspace root. For example integration tests, use synthetic data and localhost-only DDS as documented in the example README.
