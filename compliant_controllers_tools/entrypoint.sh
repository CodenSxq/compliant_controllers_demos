#!/bin/bash
set -e
source /opt/ros/humble/setup.bash
source /tools_ws/install/local_setup.bash
exec "$@"
