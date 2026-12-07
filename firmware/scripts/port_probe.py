#!/usr/bin/env python3
"""Check that a serial port can actually accept bytes before flashing.

Prints one of:
    ok            port accepts an 8-byte write
    busy: <msg>   another process owns the port (EBUSY) - replugging will not help
    skipped: <..> pyserial is not installed
    fail: <msg>   anything else, i.e. the board is wedged

Exit code is 0 for ok/skipped, 1 otherwise, so shell callers can just check it.

The wedged case is real: on 2026-10-24 one failed write left the ESP32-S3's
USB-CDC refusing every byte, and espflash reported it as four different errors
depending on how far it got.
"""

import sys

PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"

try:
    import serial
except ImportError:
    print("skipped: pyserial not installed")
    sys.exit(0)

try:
    port = serial.Serial(PORT, 115200, timeout=0.3, write_timeout=2)
except Exception as exc:  # noqa: BLE001 - any open failure is a failure to report
    if "busy" in str(exc).lower() or getattr(exc, "errno", None) == 16:
        print(f"busy: {exc}")
    else:
        print(f"fail: {exc}")
    sys.exit(1)

try:
    port.write(b"\xc0" * 8)  # a lone SLIP END: harmless to any parser
    port.close()
except Exception as exc:  # noqa: BLE001
    print(f"fail: {exc}")
    sys.exit(1)

print("ok")
