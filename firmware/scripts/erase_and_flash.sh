#!/usr/bin/env bash
# Wait for the board, erase the flash completely, write a fresh image, reset it
# and verify. Unattended: the USB CDC on this board drops off the bus now and
# then, so every step is retried.
set -uo pipefail
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT"
source ~/export-esp.sh >/dev/null 2>&1
IMG="$ROOT/firmware/target/xtensa-esp32s3-espidf/release/drnbridge-firmware"
PORT=/dev/ttyACM0

echo "$(date +%T) waiting for $PORT"
for _ in $(seq 1 120); do
    [ -e "$PORT" ] && break
    sleep 5
done
[ -e "$PORT" ] || { echo "$(date +%T) gave up waiting"; exit 1; }
echo "$(date +%T) device present"
sleep 2

# 1. Full erase. Try the ROM path first, then the stub.
erased=0
for attempt in 1 2 3; do
    echo "$(date +%T) erase attempt $attempt"
    python3 "$ROOT/firmware/scripts/usbreset.py" "$PORT" 2>&1 | tail -2
    if timeout 200 python3 -m esptool --chip esp32s3 -p "$PORT" -b 460800 \
        --before no-reset --after no-reset erase-flash 2>&1 | tail -3 | tee /dev/stderr | grep -q "Chip erase completed"; then
        erased=1; echo "$(date +%T) erase ok"; break
    fi
    if timeout 200 espflash erase-flash --before no-reset --port "$PORT" 2>&1 | grep -q "completed"; then
        erased=1; echo "$(date +%T) erase ok (espflash)"; break
    fi
    sleep 3
done
[ "$erased" = 1 ] || { echo "$(date +%T) erase failed"; exit 1; }

# 2. Fresh image: bootloader, partition table and app.
for attempt in 1 2 3; do
    echo "$(date +%T) flash attempt $attempt"
    python3 "$ROOT/firmware/scripts/usbreset.py" "$PORT" 2>&1 | tail -1
    if timeout 240 espflash flash --before no-reset --port "$PORT" \
        --partition-table "$ROOT/firmware/partitions.csv" --flash-size 4mb \
        --flash-mode dio --flash-freq 80mhz "$IMG" 2>&1 | tail -3 | tee /dev/stderr | grep -q "Flashing has completed"; then
        echo "$(date +%T) flash ok"; break
    fi
    sleep 3
done

# 3. Reset into the application.
python3 - <<'PY'
import serial, time
p = serial.Serial("/dev/ttyACM0", 115200, timeout=0.2, write_timeout=2)
p.dtr = False; time.sleep(0.3)
p.rts = True; time.sleep(0.25); p.rts = False
time.sleep(1); p.close()
PY
sleep 15

echo "=== console ==="
timeout 20 python3 "$ROOT/firmware/scripts/console.py" --read 10 2>&1 | tail -10
echo "=== STATUS ==="
timeout 20 python3 "$ROOT/firmware/scripts/console.py" STATUS 2>&1 | tr '>' '\n' | grep -E "WiFi|GCS:|FC:|Transport|CPU" | tail -6
echo "=== probe ==="
timeout 45 python3 "$ROOT/firmware/scripts/tailnet_probe.py" --seconds 12 2>&1 | tail -6
echo "$(date +%T) done"
