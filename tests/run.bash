#!/usr/bin/env bash
# Source the built workspace first. Only render Compose files, never start services.
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
export PYTHONDONTWRITEBYTECODE=1 ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=196
unset ROS_DISCOVERY_SERVER TOOL_ASSEMBLY_PACKAGE FR3_ASSEMBLY_PACKAGE UR_ASSEMBLY_PACKAGE LBR_ASSEMBLY_PACKAGE FLEXIV_ASSEMBLY_PACKAGE
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
export ROS_HOME="$tmp/ros" ROS_LOG_DIR="$tmp/log"
python3 -m pytest -p no:cacheprovider -q "$here" "$here/../examples/workspace_guard/tests" "$@"
