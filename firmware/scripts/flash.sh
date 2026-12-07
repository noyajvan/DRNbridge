#!/usr/bin/env bash
# Flash the bridge firmware over the board's USB-Serial/JTAG port.
#
# Why this wrapper exists: the USB-CDC on this board fails in ways that each
# report a different error, none of which names the real cause. On 2026-10-24 one
# failed write left the port unable to accept *any* data - every later attempt
# died somewhere else (`Timeout while running FlashMd5`, `Failed to connect`,
# `Write timeout`) until the cable was replugged, and about forty minutes went
# into treating those as four separate problems. A second run then died on
# `Device or resource busy` because an interrupted `espflash` was still holding
# the port, a third on `Failed to connect` because the running application was
# still spamming its boot log into the same port.
#
# So the order is: probe the port, reset the chip into the ROM bootloader with
# `usbreset.py` (which also drains whatever the application was printing), then
# flash with the stub and no further reset. Every step names its own failure.
#
# Usage: firmware/scripts/flash.sh [/dev/ttyACM0]
#        SKIP_PROBE=1 firmware/scripts/flash.sh   # skip the write probe

set -uo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
PORT="${1:-/dev/ttyACM0}"
IMG="$ROOT/firmware/target/xtensa-esp32s3-espidf/release/drnbridge-firmware"
TABLE="$ROOT/firmware/partitions.csv"

replug_hint() {
    echo
    echo "!! The board is not accepting data on $PORT."
    echo "!! Unplug the USB cable and plug it back in (or press RST), then rerun."
    echo "!! If that keeps happening, replace the cable: on 2026-10-24 a bad one caused"
    echo "!! exactly this, plus a vanishing tty and FlashEnd after a written image."
    echo "!! Do not erase the flash to work around this: erase takes NVS with it."
}

[ -e "$IMG" ] || { echo "no image at $IMG - run firmware/scripts/build.sh first"; exit 1; }
[ -e "$PORT" ] || { echo "$PORT is not present"; ls /dev/ttyACM* 2>/dev/null; replug_hint; exit 2; }

if [ "${SKIP_PROBE:-0}" != "1" ]; then
    probe_out="$(python3 "$ROOT/firmware/scripts/port_probe.py" "$PORT")"
    echo "port probe: $probe_out"
    case "$probe_out" in
        busy:*)
            # EBUSY means another process owns the port - replugging cannot help,
            # and an interrupted `espflash` can sit on it forever.
            echo "port is held by another process:"
            fuser -v "$PORT" 2>&1 | tail -3
            echo
            echo "!! Stop that process (usually a hung espflash from an interrupted run), then rerun."
            echo "!! Do not erase the flash to work around this."
            exit 4
            ;;
        ok|skipped:*)
            ;;
        *)
            echo "port: $probe_out - resetting the USB device"
            python3 "$ROOT/firmware/scripts/usbreset.py" "$PORT" 2>&1 | tail -2
            sleep 2
            probe_out="$(python3 "$ROOT/firmware/scripts/port_probe.py" "$PORT")"
            echo "port probe after reset: $probe_out"
            [ "$probe_out" = "ok" ] || { replug_hint; exit 2; }
            ;;
    esac
fi

# `--no-stub` ends with `FlashEnd ... Other (0x1)` on this board and can leave the
# chip in the ROM bootloader with the image unverified, so the exit code alone
# cannot be trusted. The stub is the reliable path; `--no-stub` is the fallback.
flash() {
    echo "flash: $1"
    shift
    local out rc
    out="$(espflash flash --port "$PORT" "$@" \
        --partition-table "$TABLE" --flash-size 4mb \
        --flash-mode dio --flash-freq 80mhz "$IMG" 2>&1)"
    rc=$?
    echo "$out" | tail -3
    if echo "$out" | grep -q "Flashing has completed"; then
        return 0
    fi
    if echo "$out" | grep -q "App/part. size"; then
        echo "note: written, but the run ended without 'Flashing has completed'"
        return 0
    fi
    return $rc
}

# A written image is not a running board: the chip can sit in the ROM bootloader
# and look dead from the host side. Reset and ask the console before reporting
# success.
wait_port() {
    local i
    for i in $(seq 1 30); do
        [ -e "$PORT" ] && return 0
        sleep 0.5
    done
    return 1
}

confirm_boot() {
    local attempt banner status
    for attempt in 1 2; do
        wait_port || { echo "!! $PORT did not come back after the reset"; return 1; }
        # espflash already reset the chip into the application; the console needs a
        # moment for Wi-Fi and the FC, and reading it early is not a failure.
        sleep 3
        banner="$(python3 "$ROOT/firmware/scripts/console.py" --port "$PORT" --read 6 2>&1)"
        if echo "$banner" | grep -q "DRNbridge ready"; then
            echo "boot: $(echo "$banner" | grep 'DRNbridge ready' | head -1 | tr -d '\r')"
            return 0
        fi
        # The banner may have gone out before the port was opened; a console that
        # answers proves the application, not the ROM bootloader, is running.
        # --settle: opening the port resets the chip, and a command sent during the
        # boot is answered with the help text, which reads like a dead board.
        status="$(python3 "$ROOT/firmware/scripts/console.py" --port "$PORT" --settle 6 STATUS 2>&1)"
        if echo "$status" | grep -q "Transport:"; then
            echo "boot: console answers ($(echo "$status" | grep -o 'Transport: [a-z]*'))"
            return 0
        fi
        [ "$attempt" = "1" ] && python3 "$ROOT/firmware/scripts/usbreset.py" "$PORT" >/dev/null 2>&1
    done
    echo "!! the image was written but the board does not answer on the console"
    echo "!! read the banner: boot:0x2x (DOWNLOAD) means the BOOT button is held or the image is bad"
    return 1
}

# The native USB-JTAG port does not answer the classic DTR/RTS reset, so the chip
# has to be put into the ROM bootloader from the host (firmware/README.md).
echo "resetting the chip into the ROM bootloader"
python3 "$ROOT/firmware/scripts/usbreset.py" "$PORT" 2>&1 | tail -2
sleep 2

if flash "ROM bootloader up, stub" --before no-reset; then
    confirm_boot
    exit $?
fi

echo "stub attempt failed; resetting again and retrying without the RAM stub"
python3 "$ROOT/firmware/scripts/usbreset.py" "$PORT" 2>&1 | tail -2
sleep 2
if flash "ROM bootloader up, no-stub" --before no-reset --no-stub; then
    confirm_boot
    exit $?
fi

replug_hint
exit 3
