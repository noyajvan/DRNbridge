#!/usr/bin/env python3
"""Ground-station probe: prove the bridge carries MAVLink in both directions.

Binds the ground port (14550 by default), sends a GCS heartbeat and two
requests that no flight controller sends on its own (AUTOPILOT_VERSION and a
single-parameter read), then reports what came back. Either reply proves the
packet travelled ground -> board -> flight controller -> board -> ground, which
is the whole job of the bridge. Both are tried because ArduPilot builds differ:
some answer `MAV_CMD_REQUEST_MESSAGE`, older ones only answer the parameter
read.

    ./scripts/tailnet_probe.py --board <board-tailnet-ip> --seconds 20

It shares the ground port with Mission Planner (both sides set SO_REUSEADDR),
so on Linux the *newest* socket receives the datagrams: while this runs, Mission
Planner does not see the stream. Run it while the ground station is idle.
"""

from __future__ import annotations

import argparse
import socket
import sys
import time
from collections import Counter

try:
    from pymavlink.dialects.v20 import common as mavlink2
except ImportError:  # pragma: no cover - operator-facing message
    sys.exit("pymavlink is missing: pip install --user pymavlink")


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--board", required=True, help="board address (tailnet IP)")
    p.add_argument("--port", type=int, default=14551, help="board ground port")
    p.add_argument("--local-port", type=int, default=14550, help="port the board sends to")
    p.add_argument("--seconds", type=float, default=20.0, help="how long to observe")
    p.add_argument("--heartbeat-hz", type=float, default=1.0)
    return p.parse_args()


def main() -> int:
    args = parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", args.local_port))
    sock.settimeout(0.2)

    mav = mavlink2.MAVLink(
        sock, srcSystem=255, srcComponent=mavlink2.MAV_COMP_ID_MISSIONPLANNER
    )
    mav.robust_parsing = True
    dest = (args.board, args.port)

    def heartbeat() -> None:
        msg = mavlink2.MAVLink_heartbeat_message(
            mavlink2.MAV_TYPE_GCS, mavlink2.MAV_AUTOPILOT_INVALID, 0, 0, 0, 3
        )
        sock.sendto(msg.pack(mav), dest)

    def ask_for_version() -> None:
        msg = mav.command_long_encode(
            mav.target_system,
            mav.target_component,
            mavlink2.MAV_CMD_REQUEST_MESSAGE,
            0,
            mavlink2.MAVLINK_MSG_ID_AUTOPILOT_VERSION,
            0, 0, 0, 0, 0, 0,
        )
        sock.sendto(msg.pack(mav), dest)

    def ask_for_param() -> None:
        msg = mav.param_request_read_encode(
            mav.target_system, mav.target_component, b"SYSID_THISMAV", -1
        )
        sock.sendto(msg.pack(mav), dest)

    seen: Counter[str] = Counter()
    systems: Counter[tuple[int, int]] = Counter()
    unnamed = 0
    first_seen: dict[str, float] = {}
    start = time.monotonic()
    last_send = 0.0
    heard_fc = False
    round_trip = ""

    print(f"probe -> {args.board}:{args.port}, listening on {args.local_port}", flush=True)
    while (now := time.monotonic()) - start < args.seconds:
        if now - last_send >= 1.0 / max(args.heartbeat_hz, 0.1):
            last_send = now
            # The request goes out only once the flight controller's own system id
            # is known, otherwise it would be broadcast and any vehicle could answer.
            heartbeat()
            if heard_fc:
                ask_for_version()
                ask_for_param()
        try:
            data, _ = sock.recvfrom(4096)
        except socket.timeout:
            continue
        for msg in mav.parse_buffer(data) or []:
            name = msg.get_type()
            if name in ("BAD_DATA", "UNKNOWN") or name.startswith("UNKNOWN_"):
                # pymavlink has no name for some ArduPilot message ids and reports
                # those frames with an unparsed header (system 0), so their sender
                # cannot be trusted. The CRC already proved they arrived intact;
                # count them apart and keep them out of the sender tally.
                unnamed += 1
                continue
            seen[name] += 1
            first_seen.setdefault(name, round(now - start, 1))
            systems[(msg.get_srcSystem(), msg.get_srcComponent())] += 1
            if name == "HEARTBEAT" and not heard_fc and msg.get_srcSystem() != 255:
                mav.target_system = msg.get_srcSystem()
                mav.target_component = msg.get_srcComponent()
                heard_fc = True
                print(
                    f"  flight controller answered: system {mav.target_system} "
                    f"component {mav.target_component}",
                    flush=True,
                )
            if name == "AUTOPILOT_VERSION":
                round_trip = "AUTOPILOT_VERSION"
                print("  AUTOPILOT_VERSION arrived -> ground -> FC -> ground path works", flush=True)
            elif name == "PARAM_VALUE" and not round_trip:
                round_trip = "PARAM_VALUE"
                print(
                    f"  PARAM_VALUE {msg.param_id.strip(chr(0))}={msg.param_value} arrived"
                    " -> ground -> FC -> ground path works",
                    flush=True,
                )

    elapsed = time.monotonic() - start
    total = sum(seen.values())
    print(
        f"\n{total} named messages in {elapsed:.0f} s ({total / elapsed:.1f}/s), "
        f"{unnamed} frames whose id this pymavlink does not name"
    )
    print("senders:", ", ".join(f"{s}:{c}={n}" for (s, c), n in systems.most_common(5)))
    for name, n in seen.most_common(8):
        print(f"  {name:24} {n:6}  first at {first_seen[name]:5.1f} s")

    ok = bool(round_trip)
    print("\nverdict:", "two-way link" if ok else "one-way (no reply from the flight controller)")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
