#!/usr/bin/env bash
# Build the pinned ROS driver with the extracted Linux x86-64 SDK.
set -euo pipefail
if [[ $# != 1 ]]; then
    echo "Usage: $0 /path/to/extracted/xensesdk-0.2.0" >&2
    exit 2
fi
here=$(cd "$(dirname "$0")" && pwd)
sdk=$(realpath -e "$1")
driver=$(realpath -e "$here/../../xense_tac_driver")
revision=e113408785f08f27a5b1dcc973be347c3267bfa3
if [[ $(git -C "$driver" rev-parse HEAD) != "$revision" ]] ||
   [[ -n $(git -C "$driver" status --porcelain -- CMakeLists.txt package.xml src launch) ]]; then
    echo "Expected a clean xense_tac_driver checkout at $revision" >&2
    exit 1
fi
docker build --network none --build-context "xense_driver=$driver" --build-context "xense_sdk=$sdk" \
    -f "$here/Dockerfile" --target xense \
    --build-arg "BASE_IMAGE=${FRANKA_BASE_IMAGE:-compliant-controllers:humble-desktop-full}" \
    -t compliant-controllers:xense "$here/.."
