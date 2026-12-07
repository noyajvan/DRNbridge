# Architecture

DRNbridge is split into a portable core and a firmware layer. The core owns the
MAVLink codec, the forwarding policy and all configuration logic. The firmware
owns every hardware side effect.

## Core and firmware split

| Layer | Path | Responsibility |
|---|---|---|
| Core | `crates/drnbridge-core/` | MAVLink 2 framing and checksums, streaming parser, transport policy, parameter cache, console parser, Wi-Fi setup state machine, configuration model. No sockets, UARTs or flash. |
| Hardware trait | `crates/drnbridge-core/src/io.rs` | `Io` trait through which all side effects pass. The host tests implement it with a mock. |
| Firmware | `firmware/` | ESP32-S3 entry point, UART driver, Wi-Fi station and setup AP, TCP socket, UDP socket, microlink wrapper, NVS, USB console. |
| C shim | `firmware/components/dbridge_net/` | Owns the microlink instance, its UDP socket and a receive ring. Exposed to Rust through `firmware/src/tailnet.rs`. |

The core is portable and has no hardware dependency, so the full forwarding path
can be driven by tests on a desktop. The firmware crate is not a workspace
member and is only built for `xtensa-esp32s3-espidf`.

## Message flow

### Flight controller to ground station

1. The UART driver reads bytes from the flight controller and passes them to
   the core.
2. The streaming parser finds MAVLink 2 frame boundaries and verifies the
   checksum for message types the core knows. Unknown message types are still
   forwarded, verbatim, because their `CRC_EXTRA` is not known.
3. Every `PARAM_VALUE` is recorded in the parameter cache by index.
4. The frame is written to the selected ground link:
   - `NET=tcp`: the open TCP relay socket, through a bounded transmit queue so a
     burst is not dropped when the socket is temporarily full.
   - TCP not connected: UDP fallback to the configured host, two copies, with a
     250 ms backoff after a send failure.
   - `NET=tailnet`: a microlink UDP datagram to the learned ground-station
     endpoint.

Known frames are re-emitted as MAVLink 2 with the source system and component
ids preserved. MAVLink 1 bytes from the flight controller are treated as noise
by the parser and are not converted.

### Ground station to flight controller

1. Bytes arrive from the TCP relay, the UDP fallback socket, or a tailnet
   datagram.
2. Bytes that are not at a MAVLink 2 start marker are passed to the flight
   controller unchanged. This covers serial noise and any non-MAVLink-2
   keep-alive traffic.
3. Complete MAVLink 2 frames are written to the flight controller UART byte for
   byte, with one exception: `PARAM_REQUEST_LIST` is handled by the parameter
   cache described below.
4. No flight command is added, removed or rewritten.

The bridge does not inject arm, mode, mission or calibration commands into
either direction.

The bridge may send its own `HEARTBEAT` to the flight controller, with a
`MAV_TYPE_ONBOARD_CONTROLLER` identity and no flight state. ArduPilot treats a
component that sends heartbeats as a ground link and keeps its telemetry streams
alive. That heartbeat is not forwarded to the ground station and carries no arm,
mode or mission command.

## Parameter download handling

A parameter download is the one place where a transparent byte forwarder is not
enough, and the reason is timing.

ArduPilot serves a whole-list request at its parameter stream rate. A full
ArduPilot list is about 1129 parameters and can take roughly two minutes. A
ground station waiting for that list often repeats `PARAM_REQUEST_LIST` when it
sees no progress. ArduPilot restarts its walk at index 0 on every repeat, so the
download can livelock forever. This is the familiar "Getting params" hang.

The bridge therefore keeps a cache:

- Every `PARAM_VALUE` from the flight controller is stored by index, together
  with its count, source ids, type and name.
- A walk is considered complete when the last index has been seen.
- The cache is ready to answer a list request once it is full, or at least 98
  percent full, or once the flight controller reached the end of the walk and at
  least 90 percent is cached. A real link loses the occasional frame.
- When a `PARAM_REQUEST_LIST` arrives and the cache is ready, the bridge replays
  the cached `PARAM_VALUE` frames itself and does not touch the flight
  controller. The replay is paced at one frame per 4 ms, up to eight frames per
  loop tick, packed up to eight frames per datagram on the datagram transports.
  A repeat request during a replay is dropped rather than restarting it.
- When the cache is not ready and a walk is already running, a list request is
  held back so it cannot restart the flight controller. It is forwarded, byte
  for byte with its original source ids, if the walk stalls for 45 seconds.
- Missing indices in an otherwise complete cache are requested from the flight
  controller with `PARAM_REQUEST_READ` by index.

The replay is not a flight command. It reproduces `PARAM_VALUE` frames that the
flight controller already sent, so the ground station sees the same parameter
list without waiting for a second walk. `PARAM_REQUEST_READ` is a parameter read
used only to repair holes in the cache. No arm, mode, mission or calibration
command is generated.

## Transport selection

`NET=` selects the transport. The configuration is stored in NVS and applied
after reboot.

| Mode | Path | Ports | Credentials |
|---|---|---|---|
| `NET=tcp` (default) | Outgoing TCP connection to the configured `HOST` | Remote `14553/tcp` | Optional `TOKEN=`, sent as a `DB <token>` line before telemetry |
| TCP unavailable | UDP fallback to the same `HOST` | Remote `14550/udp` | None |
| `NET=tailnet` | microlink joins the operator's tailnet; MAVLink travels as UDP datagrams | Board listens on `14551/udp`; default peer is `HOST:14550/udp` | `TSKEY=`, optional `NAME=` |

In TCP mode the firmware keeps the relay socket alive and reconnects every few
seconds after a failure. A link that goes down clears the transmit queue, so a
new socket does not start with stale telemetry.

In tailnet mode microlink owns its reconnect and control-plane state. The board
accepts a ground-station datagram from any address in `100.64.0.0/10`, remembers
the exact source endpoint, and sends telemetry back there. This matters because
Mission Planner and QGroundControl often send from an ephemeral port and keep
reading the same socket. `HOST` is the fallback peer before the ground station
has spoken. See [`MICROLINK.md`](MICROLINK.md) for setup details.

In both modes `HOST` is an IPv4 address. A host name is rejected by the console.

## Failure handling

- The TCP relay socket is non-blocking. A 64 KiB queue absorbs parameter-list
  bursts and other short-term backpressure. Bytes that do not fit are counted
  and logged, never silently confused with fresh telemetry.
- A failed TCP write drops the socket. The firmware reconnects and starts with an
  empty queue.
- Wi-Fi loss does not stop the core. It stops forwarding until the station has
  an address again.
- A Wi-Fi association without a DHCP address is detected and the radio is
  restarted.
- The USB console and the Wi-Fi setup page share one command parser. The setup
  page queues console command lines and feeds them through the same path.

## Testing boundary

`cargo test` at the repository root builds only `crates/drnbridge-core`. The
tests use a mock `Io`, so they exercise framing, forwarding, parameter replay,
configuration and the Wi-Fi setup state machine without hardware. Hardware
behaviour is verified by building and flashing the firmware on the fedora host.
