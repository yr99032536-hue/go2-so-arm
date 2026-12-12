#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
python_bin="${LEROBOT_PYTHON:-$HOME/miniconda3/envs/lerobot/bin/python}"
if [[ -z "${LEROBOT_PYTHON:-}" && ! -x "$python_bin" ]]; then
    python_bin=python3
fi

exec "$python_bin" "$SCRIPT_DIR/leader_teleop_bridge.py" \
    --leader-port "${LEADER_PORT_DEV:-/dev/ttyACM0}" \
    --leader-type so101_leader --leader-id teleop_leader_v1 \
    --action-port 5556 --fps 60 --alpha 1.0 "$@"
