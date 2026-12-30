#!/bin/bash
set -eo pipefail
source /opt/xensesdk/env/setup_xensesdk.sh
export LD_LIBRARY_PATH="/opt/tensorrt:$LD_LIBRARY_PATH"
umask 077

# The SDK enumerates host camera numbers via udev. Docker resolves the two
# serial-based paths at creation, even if Linux has renumbered the cameras.
if [[ -n ${XENSE_GROUPS:-} ]]; then
    [[ ${USER_UID:?} != 0 ]] || { echo "Use a non-root tools UID" >&2; exit 1; }
    for device in /dev/xense-{left,right}; do
        [[ -c "$device" ]] || { echo "Missing $device" >&2; exit 1; }
        read -r major minor < <(stat -c '%t %T' "$device")
        path=$(realpath -e "/sys/dev/char/$((16#$major)):$((16#$minor))")
        video=${path##*/}
        [[ $video =~ ^video[0-9]+$ ]] || { echo "Invalid capture device $device" >&2; exit 1; }
        ln -sfn "$device" "/dev/$video"
    done
    exec setpriv --reuid="$USER_UID" --regid="${USER_GID:?}" --groups="$XENSE_GROUPS" /tool-entrypoint "$@"
fi
exec /tool-entrypoint "$@"
