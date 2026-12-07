"""Measure the MAVLink round-trip through the relay: a command to the flight
controller and its answer, which is the "control response" the operator feels.

Usage: python mavlink_rtt.py <host> <port> [samples]

Frames are built with pymavlink (correct field order and CRC), so a failure is
the link's, not the framing's. Measures PARAM_REQUEST_READ -> PARAM_VALUE for a
parameter the operator's GCS will not be requesting on its own.
"""
import socket
import sys
import time

from pymavlink.dialects.v20 import ardupilotmega as mavlink

PARAM = "SYSID_THISMAV"


def main():
    host, port = sys.argv[1], int(sys.argv[2])
    n = int(sys.argv[3]) if len(sys.argv) > 3 else 20
    s = socket.create_connection((host, port), 6)
    s.settimeout(1.0)
    enc = mavlink.MAVLink(None)          # for packing
    dec = mavlink.MAVLink(None)          # for parsing
    dec.robust_parsing = True

    def drain(until, match):
        """Read until match(msg) is true or the deadline; return match or None."""
        buf = b""
        while time.time() < until:
            try:
                chunk = s.recv(8192)
            except socket.timeout:
                continue
            if not chunk:
                return None
            buf += chunk
            msgs = dec.parse_buffer(buf)
            if msgs:
                buf = b""
            for m in msgs or []:
                if match(m):
                    return m
        return None

    fc_sys = fc_comp = None
    m = drain(time.time() + 3, lambda m: m.get_type() == "HEARTBEAT" and m.get_srcSystem() != 255)
    if m is not None:
        fc_sys, fc_comp = m.get_srcSystem(), m.get_srcComponent()
    print(f"fc={fc_sys}:{fc_comp}")

    results = []
    for i in range(n):
        seq_id = time.perf_counter()
        pkt = mavlink.MAVLink_param_request_read_message(
            fc_sys or 1, fc_comp or 1, PARAM.encode(), -1).pack(enc)
        start = time.perf_counter()
        s.sendall(pkt)
        got = drain(time.time() + 2.5,
                    lambda m: m.get_type() == "PARAM_VALUE"
                    and m.param_id.rstrip("\x00") == PARAM)
        if got is not None:
            results.append((time.perf_counter() - start) * 1000)
        del seq_id
        time.sleep(0.05)

    s.close()
    if not results:
        print(f"{host}:{port} no PARAM_VALUE responses")
        return
    results.sort()
    print(f"{host}:{port} n={len(results)} min={results[0]:.1f} "
          f"median={results[len(results)//2]:.1f} max={results[-1]:.1f} ms")
    print("samples_ms=" + ",".join(f"{r:.1f}" for r in results))


if __name__ == "__main__":
    main()
