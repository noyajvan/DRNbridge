# DRNbridge

DRNbridge is a transparent **MAVLink 2 bridge** for the ESP32-S3, written in
Rust. It moves MAVLink frames between a flight controller's UART and a ground
station over Wi-Fi. The link to the ground station is a TCP relay, a UDP
fallback, or a tailnet (microlink).

The bridge does not fly the aircraft. It does not arm, disarm, change modes,
run missions, or inject flight commands. It forwards MAVLink 2 frames in both
directions. Parameter-list downloads are cached and replayed, which is the one
place where it does more than forward (see
[`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md)).

## Block diagram

```text
                    USB console (STATUS, SSID=, HOST=, SAVE, ...)
                              |
                              |
  flight controller  <--UART-->  ESP32-S3 bridge  <--Wi-Fi-->  TCP relay  --> GCS
     (MAVLink 2)              (drnbridge-core)        |          UDP fallback --> GCS
                                                     |
                                                     +------>  tailnet (microlink) --> GCS
```

Both directions use the same path. Frames from the flight controller are
forwarded to the ground station. Frames from the ground station are written to
the flight controller UART.

## Repository layout

| Path | What |
|---|---|
| `crates/drnbridge-core/` | Portable codec and bridge logic. No hardware access; all side effects go through the `Io` trait. Host-tested. |
| `firmware/` | ESP32-S3 firmware built with `esp-idf-svc`. UART, Wi-Fi, TCP/UDP, NVS, USB console, setup access point, tailnet glue. |
| `firmware/components/dbridge_net/` | C shim that owns the microlink instance, its UDP socket and an RX ring. |
| `firmware/scripts/` | Build, flash, console and link-probe tools. |
| `vps/` | Relay-side firewall script and round-trip probes. Telemetry only. |
| `docs/` | Architecture, project state, tailnet and Wi-Fi setup notes. |

The root `Cargo.toml` workspace contains `crates/*`. The firmware crate is
excluded on purpose: it targets `xtensa-esp32s3-espidf` and does not build on a
host toolchain.

## Quick start

Host tests, which are the acceptance gate:

```bash
cargo test
```

Firmware build and flash require ESP-IDF 6.0.3, the Xtensa Rust toolchain and
`espflash`:

```bash
cargo install espup espflash
espup install -t esp32s3
. "$HOME/export-esp.sh"

firmware/scripts/build.sh
cd firmware && cargo run --release
```

`firmware/scripts/build.sh` patches the vendored microlink component (DERP
region and log noise) before building. Set `ESPFLASH_PORT` if the board is not
on the default serial port. Firmware build and flash are done on the fedora
host.

## Console commands

The USB console accepts one command per line. Values that are secrets
(`PASS=`, `TOKEN=`, `TSKEY=`) are not echoed back.

| Command | Meaning |
|---|---|
| `STATUS` | Show transport, Wi-Fi and IP, relay or tailnet state, and counters. |
| `SSID=name` | Set the Wi-Fi SSID. An empty value clears it and turns Wi-Fi off. |
| `PASS=password` | Set the Wi-Fi password. An empty value clears it. |
| `HOST=1.2.3.4` | Relay address in `NET=tcp`; ground-station tailnet address in `NET=tailnet`. An empty value clears it. |
| `TOKEN=secret` | Relay handshake token. An empty value clears it. |
| `NET=tcp` or `NET=tailnet` | Select the transport. `tcp` is the default. |
| `TSKEY=tskey-auth-...` | Tailscale auth key for the tailnet transport. An empty value clears it. |
| `NAME=node` | Tailnet node name: lowercase letters, digits and `-`, up to 63 characters. An empty value restores the built-in default. |
| `BAUD=921600` | Flight-controller UART baud rate, 9600 to 921600. |
| `WIFI ON` / `WIFI OFF` | Enable or disable the radio. |
| `SAVE` | Write the configuration to NVS and reboot. |

`STATUS` never prints secret values. It reports whether a password, token or
tailnet key is set.

The Wi-Fi setup access point serves the same settings as a small web form at
`http://192.168.4.1/`. See [`docs/WIFI-SETUP.md`](docs/WIFI-SETUP.md).

## What was removed from jNDRN_1010

DRNbridge keeps the MAVLink codec, the streaming parser, the transport plumbing,
the parameter cache, the console and the Wi-Fi setup state machine. The
following are gone:

- the flight state machine and all arm, disarm, mode, calibration and mission
  logic;
- crash and hard-landing detection;
- relay triggering based on flight state;
- MAVLink commands injected by the bridge;
- the Android phone app and all video capture, streaming and recording code;
- the MediaMTX video hub and its services on the relay host.

The bridge is now a byte-forwarding link with configuration, not a flight
participant.

## Documentation

- [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md): core/firmware split, message
  flow, parameter-download handling, transport selection.
- [`docs/PROJECT-STATE.md`](docs/PROJECT-STATE.md): short living status.
- [`docs/MICROLINK.md`](docs/MICROLINK.md): tailnet transport.
- [`docs/WIFI-SETUP.md`](docs/WIFI-SETUP.md): setup access point and web form.
- [`docs/TAILSCALE.md`](docs/TAILSCALE.md): ground access over the VPS relay and
  the tailnet.
- [`vps/README.md`](vps/README.md): relay-side firewall and probes.

## What this is not

DRNbridge is not a ground control station and not a flight controller. It does
not arm the aircraft, does not switch flight modes, and does not decide where or
how to fly. It is a transparent MAVLink 2 link between a flight controller and
whatever ground station the operator runs.

## License

MIT. See [`LICENSE`](LICENSE).
