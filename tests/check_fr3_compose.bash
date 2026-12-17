#!/bin/bash
# Isolated integration test. Uses only prebuilt images and mock interfaces.
set -euo pipefail
export USER_UID="$(id -u)" USER_GID="$(id -g)"
here=$(cd "$(dirname "$0")" && pwd)
cd "$here/../compliant_controllers_fr3/deploy"
export ASSEMBLY=onrobot_robotiq TCP=auto COMPOSE_PROFILES=robotiq
stack=(docker compose -p "fr3-integration-$$" -f compose.yaml)
"${stack[@]}" config --format json | python3 -c '
import json, sys
services = json.load(sys.stdin)["services"]
assert set(services) == {"model", "robot", "robotiq"}
for service in services.values():
    assert service["network_mode"] in ("none", "service:model")
    assert not service.get("devices")
    assert "hardware:=real" not in service["command"]
'
cleanup() {
    if [[ $? != 0 ]]; then "${stack[@]}" logs --no-color; fi
    "${stack[@]}" down -t 5
}
trap cleanup EXIT
"${stack[@]}" up -d --no-build --pull never
"${stack[@]}" exec -T robot /fr3-entrypoint python3 - < "$here/fr3_inspect_stack.py"
