#!/usr/bin/env bash
set -euo pipefail
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
set +u
# shellcheck disable=SC1091
source "$SCRIPT_DIR/env.sh"
set -u
exec MicroXRCEAgent serial --dev "$PX4_SERIAL_DEV" -b "$PX4_SERIAL_BAUD" -v 4s
