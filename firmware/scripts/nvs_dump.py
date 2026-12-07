#!/usr/bin/env python3
"""Capture a board's configuration before anything destructive happens to it.

`espflash erase-flash` takes NVS with it: Wi-Fi password, relay host, MAVLink
token, tailnet key, node name. None of it can be recovered from the host, and one
of the values - the tailnet auth key - may already be spent and impossible to
re-type. On 2026-10-24 an erase was run without this capture and the board had to
be re-provisioned from scratch, including a new auth key.

So this script is the "before" half of the erase procedure: it opens the console,
asks for `STATUS`, and writes what the firmware is willing to print into
`notes/controllers/`. Secrets stay masked by the firmware (`PASS set`, `token: set`,
`tailnet key: set`), so the file is safe to commit.

Usage:
    firmware/scripts/nvs_dump.py                       # -> notes/controllers/<mac>-<date>.md
    firmware/scripts/nvs_dump.py --note "before erase for 1.0.0"
    firmware/scripts/nvs_dump.py --stdout               # do not write a file
"""

import argparse
import datetime
import os
import re
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
CONSOLE = os.path.join(ROOT, "firmware", "scripts", "console.py")
OUT_DIR = os.path.join(ROOT, "notes", "controllers")


def ask(port: str, command: str, settle: float = 9.0) -> str:
    """Run one console command and return its raw answer.

    Opening the port resets the chip, so the command has to wait for the
    application to come back up; sent too early it is answered with the help text.
    """
    out = subprocess.run(
        [sys.executable, CONSOLE, "--port", port, "--settle", str(settle), command],
        capture_output=True,
        text=True,
        timeout=60,
    )
    return out.stdout.replace("\r", "")


def status_lines(raw: str) -> list[str]:
    """Keep the STATUS body, drop the log noise the console interleaves with it.

    The firmware answers in plain lines but log records (`I (123) tag: ...`) and
    the prompt land in the same stream, so the body is taken from `--- STATUS ---`
    to the `>` prompt and each known field is matched by name.
    """
    body = raw
    if "--- STATUS ---" in body:
        body = body.split("--- STATUS ---", 1)[1]
    body = body.split("\n>")[0]
    fields = (
        "State:",
        "WiFi:",
        "hasServer:",
        "EKF:",
        "FC:",
        "Temp:",
        "WiFi cfg:",
        "Relay:",
        "Tailnet:",
        "Transport:",
    )
    kept = []
    # Fields are printed one per line, but a log record can arrive mid-line, so
    # split on the field names themselves rather than on newlines.
    for chunk in re.split(r"(?=(?:%s))" % "|".join(re.escape(f) for f in fields), body):
        chunk = chunk.strip()
        if chunk.startswith(fields):
            # The console prompt `>` ends the body, and the periodic heartbeat
            # line (`s=7 h=1 a=0 ...`) can follow it on the same line.
            line = chunk.split("\n")[0]
            kept.append(re.split(r"\s*>", line)[0].strip())
    return kept


MAC_IN_STATUS = re.compile(r"MAC:\s*([0-9a-fA-F:]{17})")
MAC_STA = re.compile(r"sta \(([0-9a-fA-F:]{17})\)")


def mac_address(port: str, status_raw: str = "") -> str:
    """The chip's Wi-Fi MAC, from the best available source.

    `STATUS` prints it (firmware from 2026-10-24 on), which costs nothing extra.
    Older images only expose it in the boot log (`wifi:mode : sta (24:ec:...)`),
    and `espflash board-info` needs the chip in the ROM bootloader - it is not
    there while the application runs - so that is the last resort.
    """
    match = MAC_IN_STATUS.search(status_raw)
    if match:
        return match.group(1).lower()
    try:
        out = subprocess.run(
            [sys.executable, CONSOLE, "--port", port, "--read", "4"],
            capture_output=True,
            text=True,
            timeout=40,
        )
        match = MAC_STA.search(out.stdout)
        if match:
            return match.group(1).lower()
    except (OSError, subprocess.TimeoutExpired):
        pass
    try:
        out = subprocess.run(
            ["espflash", "board-info", "--port", port, "--before", "no-reset"],
            capture_output=True,
            text=True,
            timeout=40,
        )
    except (OSError, subprocess.TimeoutExpired):
        return ""
    match = re.search(r"MAC address:\s*([0-9a-fA-F:]{17})", out.stdout + out.stderr)
    return match.group(1).lower() if match else ""


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument("--note", default="", help="why the dump was taken")
    parser.add_argument("--stdout", action="store_true", help="print, do not write a file")
    args = parser.parse_args()

    raw, lines = ask(args.port, "STATUS"), []
    for attempt in range(3):
        lines = status_lines(raw)
        if lines:
            break
        time.sleep(4)
        raw = ask(args.port, "STATUS", settle=4.0)
    if not lines:
        print("no STATUS answer: is the board running and is the port free?")
        print(raw.strip()[:400])
        return 1

    mac = mac_address(args.port, raw) or "unknown-mac"
    stamp = datetime.date.today().isoformat()
    header = [
        f"# Configuration dump {stamp}",
        "",
        f"| | |",
        f"| --- | --- |",
        f"| MAC | `{mac}` |",
        f"| Port | `{args.port}` |",
        f"| Taken | {datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')} |",
        f"| Note | {args.note or 'routine capture'} |",
        "",
        "Secrets are printed by the firmware as `set` or `none`, never as values.",
        "The password, the relay token and the tailnet auth key are therefore **not**",
        "in this file: keep them wherever they already are, and mint a new key if the",
        "board is about to be erased.",
        "",
        "```text",
    ]
    text = "\n".join(header + lines + ["```", ""])

    if args.stdout:
        sys.stdout.write(text)
        return 0

    os.makedirs(OUT_DIR, exist_ok=True)
    path = os.path.join(OUT_DIR, f"{stamp}-{mac.replace(':', '')}.md")
    if os.path.exists(path):
        # Append rather than overwrite: a board can be dumped several times in a day
        # and the earlier capture is often the one that matters.
        with open(path, "a", encoding="utf-8") as handle:
            handle.write("\n" + text)
    else:
        with open(path, "w", encoding="utf-8") as handle:
            handle.write(text)
    print(path)
    return 0


if __name__ == "__main__":
    sys.exit(main())
