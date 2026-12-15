#!/bin/bash
set -e
source /opt/ros/"${ROS_DISTRO:-humble}"/setup.bash
source /controllers_ws/install/setup.bash

if [[ "${1:-}" == bringup ]]; then
  shift
  args=(
    "robot_ip:=${ROBOT_IP:?Set ROBOT_IP to the FCI address}"
    "load_gripper:=${LOAD_GRIPPER:-false}"
    "controller_name:=${CONTROLLER_NAME:-cartesian_impedance_controller}"
    "start_controller:=${START_CONTROLLER:-true}"
    "control_frame:=${CONTROL_FRAME:-fr3_link8}"
  )
  if [[ -n "${COMPLIANCE_FRAME:-}" ]]; then
    args+=("compliance_frame:=${COMPLIANCE_FRAME}")
  fi
  exec ros2 launch compliant_controllers_fr3 fr3_hardware.launch.xml "${args[@]}" "$@"
fi

exec "$@"
