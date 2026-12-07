# DRNbridge firmware (ESP32-S3)

The hardware layer and `setup()`/`loop()` for DRNbridge. The MAVLink codec and
forwarding policy live in [`drnbridge-core`](../crates/drnbridge-core); this
crate only touches UART, Wi-Fi, sockets, NVS and the USB console. It contains no
flight logic.

## Prerequisites

- ESP-IDF 6.0.3 (microlink needs 6.x) with the Xtensa `esp32s3` target
- `espflash` for flashing
- Python 3 for the console and probe scripts

```bash
cargo install espup espflash
espup install -t esp32s3
source "$HOME/export-esp.sh"
```

`firmware/.cargo/config.toml` pins the target, the ESP-IDF version and the
`espflash` runner.

## Build

```bash
firmware/scripts/build.sh
```

The wrapper builds with `cargo +esp build --release` and patches the vendored
`fugo101/microlink` component (DERP region and log noise) before compiling.
Useful environment variables:

| Variable | Meaning |
|---|---|
| `EXPORT_ESP` | path to `export-esp.sh` (default `~/export-esp.sh`) |
| `ESP_IDF_TOOLS_INSTALL_DIR` | reuse an existing ESP-IDF install |
| `DRNBRIDGE_DERP_REGION` | home DERP region id (default 22, Warsaw) |
| `DRNBRIDGE_MICROLINK_OS` | `Hostinfo.OS` shown to the tailnet control plane |

The image lands at
`firmware/target/xtensa-esp32s3-espidf/release/drnbridge-firmware`.

## Flash

```bash
firmware/scripts/flash.sh /dev/ttyACM0
```

The wrapper probes the port, resets the board into the ROM bootloader with
`usbreset.py` and flashes with the stub. If the port is busy, close any monitor
holding it; if the board stops accepting data, replug the USB cable before
concluding anything about the board. `SKIP_PROBE=1` skips the write probe.

Manual equivalent:

```bash
cd firmware
ESPFLASH_PORT=/dev/ttyACM0 cargo run --release
```

## Wiring

| ESP32-S3 | Connects to |
|---|---|
| GPIO43 (TX) | flight-controller RX |
| GPIO44 (RX) | flight-controller TX |
| USB (native) | host, for flashing and the console |
| GPIO48 | on-board WS2812, unused |

UART baud rate is set in NVS (`BAUD=`, default 921600). The flight controller
port must speak MAVLink 2 (`SERIALx_PROTOCOL = 2` or `Auto`).

## Console

Over the native USB port:

```text
STATUS | SSID=name | PASS=pass | BAUD= | HOST=ip | TOKEN=secret |
NET=tcp|tailnet | TSKEY=tskey-auth-... | NAME= | WIFI OFF | WIFI ON | SAVE
```

`SAVE` writes NVS and reboots. `STATUS` never prints a password, token or
tailnet key.

The setup access point `DRNBRIDGE-SETUP` serves the same fields as a web form at
`http://192.168.4.1/` while the board is unprovisioned. See
[`docs/WIFI-SETUP.md`](../docs/WIFI-SETUP.md).

## Transports

- `NET=tcp` (default): outbound TCP to the VPS relay, with a UDP fallback.
- `NET=tailnet`: the board joins the operator's tailnet through microlink and
  exchanges MAVLink datagrams directly with the ground station.

The C shim in `components/dbridge_net/` owns the microlink instance, its UDP
socket and a receive ring; `src/tailnet.rs` is the safe Rust wrapper and
`src/platform.rs` selects the transport. See
[`docs/MICROLINK.md`](../docs/MICROLINK.md).
