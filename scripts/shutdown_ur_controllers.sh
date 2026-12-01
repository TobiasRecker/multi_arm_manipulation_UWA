#!/usr/bin/env bash
set -eo pipefail
scripts=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source "$scripts/control_env.bash"
exec /usr/bin/python3 "$scripts/shutdown_ur_controllers.py" "$@"
