#!/usr/bin/env bash
# Inspect the installed public launch files in a sourced workspace, without starting nodes.
set -euo pipefail
for pkg in compliant_controllers_{fr3,flexiv,lbr,ur,tools} spacemouse_teleop; do
  share=$(ros2 pkg prefix --share "$pkg")
  files=("$share"/launch/*.launch.xml)
  if [[ "$pkg" == compliant_controllers_fr3 ]]; then
    files+=("$share"/visualization/fr3_view.launch.xml)
  fi
  for file in "${files[@]}"; do
    ros2 launch "$file" --show-args >/dev/null
    echo "PASS $pkg ${file##*/}"
  done
done
