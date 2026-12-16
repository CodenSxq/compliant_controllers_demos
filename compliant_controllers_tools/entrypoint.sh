#!/bin/bash
set -e
source /opt/ros/humble/setup.bash
source /tools_ws/install/local_setup.bash
if [[ -f /extension/install/local_setup.bash ]]; then
    source /extension/install/local_setup.bash
fi
exec "$@"
