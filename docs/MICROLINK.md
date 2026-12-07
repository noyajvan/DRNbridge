# Tailnet transport (microlink)

DRNbridge can reach the ground station in two ways:

| Transport | Path | Needs |
|---|---|---|
| `NET=tcp` (default) | Board -> TCP relay on the VPS -> ground station | A relay address, optionally a token |
| `NET=tailnet` | Board -> tailnet (microlink) -> ground station | A Tailscale auth key |

The tailnet transport makes the board itself a node in the operator's tailnet.
MAVLink travels as UDP datagrams between two `100.x` addresses. No relay process
and no publicly reachable port are involved in the telemetry path.

```text
NET=tcp                              NET=tailnet
FC --UART-- ESP --Wi-Fi-- 4G --> VPS   FC --UART-- ESP --Wi-Fi-- 4G --> tailnet
                                  |                                        |
                                  v                                        v
                                 GCS                                      GCS
```

## Firmware integration

| Part | Role |
|---|---|
| `firmware/components/dbridge_net/` | C shim over microlink. Owns the microlink instance, the UDP socket and a receive ring. |
| `firmware/src/tailnet.rs` | Safe Rust wrapper: start, stop, state, address, send, send to a learned peer, poll. |
| `firmware/src/platform.rs` | Starts microlink once Wi-Fi is up and dispatches transport reads and writes. |
| `crates/drnbridge-core/` | Stores `NetMode` in the configuration and treats the link as a byte transport. |

The transport comes from the ESP Component Registry as `fugo101/microlink`
version 3.2.0 and requires ESP-IDF 6.0.3. `firmware/scripts/build.sh` patches
the vendored copy for the home DERP region and to quiet its per-packet logging
before compiling.

## Configuration

Everything is stored in NVS. A transport change does not need a reflash.

| NVS key | Console command | Meaning |
|---|---|---|
| `net` | `NET=tcp` or `NET=tailnet` | Transport, default `tcp` |
| `tskey` | `TSKEY=tskey-auth-...` | Tailscale auth key, never echoed |
| `gcs_host` | `HOST=100.x.y.z` | Relay address in TCP mode; ground-station tailnet address in tailnet mode |
| `ts_name` | `NAME=unit-01` | Node name, lowercase letters, digits and `-`, up to 63 characters |

First-time setup over the USB console:

```text
NAME=unit-01
TSKEY=tskey-auth-...
HOST=100.x.y.z
NET=tailnet
SAVE
```

`SAVE` writes NVS and reboots the board.

`STATUS` then reports the node name, its tailnet address and the microlink
state, for example:

```text
Tailnet: unit-01 = 100.x.y.z (connected)
Transport: tailnet  tailnet key: set
```

State words are `idle`, `waiting for wifi`, `connecting`, `registering`,
`connected`, `reconnecting`, `error` and `auth failed`. Before the first address
is assigned the line has no address. A rejected key gets its own message instead
of a bare state number:

```text
Tailnet: unit-01 = 0.0.0.0 - auth failed, enter a new TSKEY=
```

## Ground station

The board listens on UDP port `14551` on its tailnet address. It sends telemetry
to the source of the last accepted ground-station datagram. Before any ground
station has spoken, it uses `HOST:14550` as the default peer.

Any source in `100.64.0.0/10` is accepted in tailnet mode, not just `HOST`. A
ground station is often a laptop or tablet that is its own tailnet node, and an
outdated `HOST` would otherwise fail silently. The exact source endpoint,
including an ephemeral port, is remembered and used for replies.

Mission Planner:

- Use `UDPCl`.
- Remote host: the board's tailnet address, as printed by `STATUS` or the boot
  log.
- Remote port: `14551`.
- Mission Planner sends its own heartbeat from an ephemeral port. The board
  learns that endpoint and replies to it.

QGroundControl:

- Add a UDP link with listening port `14550`.
- QGC sends a heartbeat first, so the board learns it and the link comes up.

A ground station that only listens and never sends will not receive telemetry.
The board has no other way to learn where to send it.

See [`TAILSCALE.md`](TAILSCALE.md) for the relay and tailnet access model, and
[`ARCHITECTURE.md`](ARCHITECTURE.md) for the forwarding path.

## Rollback

Set `NET=tcp` and `SAVE`. The TCP relay path uses the same `HOST` value, so put
the relay address back before rebooting if it was changed for tailnet mode.

To remove the node, delete it in the Tailscale admin console and clear `TSKEY=`
on the board.

## Notes

- **A single-use auth key registers once.** Use a reusable key for a board that
  is reflashed often, and a one-shot key for a unit handed to the field.
- **`HOST` must be the ground station in tailnet mode.** A relay address left in
  `HOST` makes the tailnet look connected while no telemetry reaches the ground
  station.
- **A rejected key retries forever.** `STATUS` says `auth failed`; enter a new
  `TSKEY=` and `SAVE`.
- **DERP region.** Upstream microlink pins a home DERP relay. The build script
  rewrites the region so the relay is on the same continent as the operator. If
  the link is unexpectedly slow, check that patch.
- **Node OS label.** microlink reports `esp32` as the node OS. A node first
  registered with a different OS label may receive no address. The build script
  has an option to change the reported label for such a node.
- **Symmetric NAT or carrier CGNAT.** Both ends behind CGNAT means traffic is
  relayed by DERP instead of taking a direct path. Opening `udp/41641` on the
  ground side can allow a direct path.
- **Telemetry only.** The tailnet path carries MAVLink. It does not carry video.
