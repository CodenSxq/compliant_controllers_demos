#!/usr/bin/env bash
# Build the offline Robotiq 1.4.1 experiment without changing the standard image.
set -euo pipefail
cd "$(dirname "$0")/../.."
official="${ROBOTIQ_OFFICIAL_DEPS:-$HOME/.cache/fr3-robotiq-official-deps}"
dependencies="${ROBOTIQ_PARALLEL_DEPS:-$HOME/.cache/fr3-robotiq-speed-force-deps}"
check_checkout() {
    local source="$official/$1"
    if [[ $(git -C "$source" rev-parse HEAD) != "$2" || -n $(git -C "$source" status --porcelain) ]]; then
        echo "Expected a clean $source checkout at $2" >&2
        exit 1
    fi
}
check_checkout robotiq-ros 2aa9724d6f74a24595ae1eadd9eae0176d447966
check_checkout robotiq-sdk e9a54a19f9ddc7a8f47bf6691c571f4051455093
grep -Fxq cad5d406b5f70843a62b0a191344455d649ef3d9 "$dependencies/parallel_gripper_controller/.fr3-source"
docker build --network none --build-context "official=$official" --build-context "dependencies=$dependencies" \
    -f compliant_controllers_tools/Dockerfile.official --target robotiq-official \
    -t compliant-controllers:robotiq-official-m1 .
