#!/bin/sh
# Invoke from any demo directory. Compose reads the caller's IDs from the environment.
set -eu
USER_UID=$(id -u)
USER_GID=$(id -g)
export USER_UID USER_GID
exec docker compose "$@"
