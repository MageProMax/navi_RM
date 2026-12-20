#!/usr/bin/env bash
# Run from the ros2_env environment with the robot at this map's recorded start.
set -eo pipefail
WORKSPACE_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd)"
exec bash "$WORKSPACE_DIR/start_real_prior_nav.sh" 1 "$@"
