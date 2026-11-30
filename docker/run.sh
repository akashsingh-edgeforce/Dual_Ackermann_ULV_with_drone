#!/usr/bin/env bash
# Allow the container to reach the host X server, then build + open a shell in the sim container.
set -e
cd "$(dirname "$0")"

# let local docker containers talk to the X server (GUI). Revoke later with: xhost -local:docker
xhost +local:docker >/dev/null 2>&1 || true

# build the image if needed and start an interactive shell
docker compose run --rm --service-ports sim bash
