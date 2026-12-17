# TCP pivot

Preview the pivot and gains of a running Cartesian impedance controller.
For the FR3 Hand, specify the controller namespace and TCP.

```bash
ros2 run compliant_controllers_tools tcp_pivot.py --namespace /fr3 --frame fr3_hand_tcp
```

The namespace defaults to `/`. Omit `--frame` to use the active pivot.
A mismatched frame stops the command. Select the TCP at bringup.
`--send` holds the measured position with zero rotational stiffness and damping.
The gains persist. Use `--reset --send` to restore the configured initial gains
at the current pose.
