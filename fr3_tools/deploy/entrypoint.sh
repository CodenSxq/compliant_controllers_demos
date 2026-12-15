#!/bin/bash
set -e
source /controllers_ws/install/setup.bash
source /fr3_ws/install/local_setup.bash
export AMENT_PREFIX_PATH=/models:$AMENT_PREFIX_PATH
if [[ -f /extension/install/local_setup.bash ]]; then
    source /extension/install/local_setup.bash
fi
exec "$@"
