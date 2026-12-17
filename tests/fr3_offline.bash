#!/bin/bash
# Run from a sourced ROS workspace. No real hardware or Compose services are started.
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
out=$PWD/reports/fr3_migration
mkdir -p "$out/catalog"
touch "$out/COLCON_IGNORE"
export ROS_LOCALHOST_ONLY=1 ROS_HOME=$out/ros ROS_LOG_DIR=$out/ros/log
unset ROS_DISCOVERY_SERVER
export PYTHONDONTWRITEBYTECODE=1
ulimit -c 0
python3 -m pytest -p no:cacheprovider -q "$here"/test_fr3_*.py | tee "$out/deployment.log"
ROS_DOMAIN_ID=193 python3 -u "$here/check_fr3_catalog.py" "$out/catalog" | tee "$out/catalog.log"
ROS_DOMAIN_ID=192 python3 -u "$here/check_fr3_startup.py" | tee "$out/startup.log"
export ROS_DOMAIN_ID=191
python3 -u "$here/check_fr3_presets.py" | tee "$out/presets.log"
