#!/usr/bin/env bash
# Wait for the board to boot, then read its console and STATUS.
#
# Usage: firmware/scripts/wait_boot.sh [tailnet-node-or-ip]
#
# With an argument, also wait until that node shows up as active in
# `tailscale status`. Without one, just give the board time to boot.
set -uo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
PORT="${ESPFLASH_PORT:-/dev/ttyACM0}"
NODE="${1:-}"

if [ -n "$NODE" ]; then
    for i in $(seq 1 120); do
        if tailscale status 2>/dev/null | grep -q "$NODE"; then
            echo "$(date +%T) node $NODE visible after $((i*5))s"
            break
        fi
        sleep 5
    done
fi

sleep 5
echo "=== console ==="
timeout 20 python3 "$ROOT/firmware/scripts/console.py" --read 10 2>&1 | tail -8
echo "=== STATUS ==="
timeout 20 python3 "$ROOT/firmware/scripts/console.py" STATUS 2>&1 \
    | tr '>' '\n' | grep -E "WiFi|GCS:|FC:|Transport|CPU" | tail -6
echo "=== probe ==="
timeout 40 python3 "$ROOT/firmware/scripts/tailnet_probe.py" --seconds 10 2>&1 | tail -6
