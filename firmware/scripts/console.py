#!/usr/bin/env python3
"""Talk to the board's USB-Serial/JTAG console without pyserial.

The firmware polls the console character by character and answers a command with
plain lines, so a raw file descriptor is enough: `espflash monitor` needs a TTY
for its keyboard input, which a script or a CI job does not have.

Usage:
    scripts/console.py STATUS
    scripts/console.py --read 5            # just listen for 5 s
    scripts/console.py --port /dev/ttyACM0 NET=tailnet
"""

import argparse
import os
import select
import sys
import termios
import time


def configure(fd: int) -> None:
    attrs = termios.tcgetattr(fd)
    # 115200 8N1, raw, no echo: the same settings `espflash monitor` uses.
    attrs[0] = 0
    attrs[1] = 0
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    attrs[3] = 0
    attrs[4] = attrs[5] = termios.B115200
    termios.tcsetattr(fd, termios.TCSANOW, attrs)


def drain(fd: int, seconds: float) -> str:
    out = []
    deadline = time.monotonic() + seconds
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            break
        ready, _, _ = select.select([fd], [], [], remaining)
        if not ready:
            break
        data = os.read(fd, 4096)
        if not data:
            break
        out.append(data.decode("utf-8", "replace"))
    return "".join(out)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument("--read", type=float, default=0.0, help="just listen for N seconds")
    parser.add_argument("--after", type=float, default=2.5, help="listen time after a command")
    parser.add_argument(
        "--settle",
        type=float,
        default=0.0,
        help="wait this long after opening the port; opening it resets the chip, "
        "and a command sent during the boot is answered with the help text",
    )
    parser.add_argument("command", nargs="*", help="console command(s), sent in order")
    args = parser.parse_args()

    fd = os.open(args.port, os.O_RDWR | os.O_NOCTTY)
    try:
        configure(fd)
        if args.settle:
            # Drain the boot log while waiting, otherwise it arrives mixed into the
            # answer and looks like the answer.
            drain(fd, args.settle)
        if args.read:
            sys.stdout.write(drain(fd, args.read))
            return 0
        if not args.command:
            sys.stdout.write(drain(fd, args.after))
            return 0
        for command in args.command:
            os.write(fd, (command + "\n").encode())
            time.sleep(0.3)
            sys.stdout.write(drain(fd, args.after))
            sys.stdout.flush()
    finally:
        os.close(fd)
    return 0


if __name__ == "__main__":
    sys.exit(main())
