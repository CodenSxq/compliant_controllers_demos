#!/bin/bash
# Build the robot and FZI once, then only the accessory images requested.
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
deps=$(realpath "${1:?Usage: build.bash DEPENDENCIES [kunwei camera onrobot robotiq]...}")
shift
build_layer() {
    local name=$1 file=$2
    shift 2
    docker build --build-context "dependencies=$deps" --tag "compliant-controllers:fr3-$name" \
        --file "$here/Dockerfile.$file" "$@" "$here/../.."
}
build_layer robot robot --build-arg "FRANKA_IMAGE=${FRANKA_IMAGE:-compliant-controllers:fr3-real}"
build_layer fzi fzi
for name in "$@"; do
    case "$name" in
        kunwei|camera|robotiq|onrobot) docker build --build-context "dependencies=$deps" --tag "compliant-controllers:$name" \
            --file "$here/../../compliant_controllers_tools/Dockerfile" --target "$name" "$here/../.." ;;
        *) echo "Unknown accessory $name" >&2; exit 2 ;;
    esac
done
