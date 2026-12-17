#!/bin/bash
# Select only the drivers present in the mounted assembly.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
export ASSEMBLY=${1:?Usage: hardware.bash ASSEMBLY [compose arguments]}; shift
ASSEMBLY=${ASSEMBLY//,/_}
unset COMPOSE_PROFILES
if [[ $ASSEMBLY == *onrobot* && -z ${ONROBOT_IP:-} ]]; then
    echo "Export ONROBOT_IP for the HEX sensor" >&2; exit 2
fi
case "$ASSEMBLY" in
    bare|kwr75b|hand|kwr75b_hand|hand_d405|kwr75b_hand_d405|onrobot|robotiq|onrobot_robotiq) ;;
    *) echo "Unknown FR3 assembly: $ASSEMBLY" >&2; exit 2 ;;
esac
export WRENCH_TARGET_FRAME=''
if [[ $ASSEMBLY == kwr75b_hand* ]]; then export WRENCH_TARGET_FRAME=fr3_hand_tcp; fi
if [[ ${TCP:-auto} != auto && $ASSEMBLY == kwr75b* ]]; then
    WRENCH_TARGET_FRAME=$TCP
    if [[ $TCP == ft_sensor ]]; then WRENCH_TARGET_FRAME=''; fi
fi
profiles=()
if [[ $ASSEMBLY != bare ]]; then
    IFS=_ read -ra tools <<<"$ASSEMBLY"
    for tool in "${tools[@]}"; do profiles+=(--profile "$tool"); done
fi
if [[ $# == 0 ]]; then set -- config; fi
exec "$here/../../compose.sh" -f "$here/compose.hardware.yaml" "${profiles[@]}" "$@"
