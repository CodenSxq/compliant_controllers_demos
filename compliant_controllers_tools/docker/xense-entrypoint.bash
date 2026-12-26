#!/usr/bin/env bash
set -e
source /opt/xensesdk/env/setup_xensesdk.sh
exec /tool-entrypoint "$@"
