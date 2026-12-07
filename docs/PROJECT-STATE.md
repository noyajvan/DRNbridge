# Project state

DRNbridge is a transparent MAVLink 2 bridge for the ESP32-S3. This file is a
short living status, not a changelog.

## Baseline

- Source forked from jNDRN_1010 commit `7d15b75`.
- The project is being converted in place: flight logic, the phone app and the
  video hub are removed, while the MAVLink codec, transport plumbing and
  configuration paths are kept.

## Acceptance gate

- Host tests are the acceptance gate: `cargo test` at the repository root.
- The firmware crate is excluded from the workspace, so the host gate does not
  build or test firmware code.

## Firmware

- Firmware build and flash are done on the fedora host.
- Toolchain: ESP-IDF 6.0.3, the Xtensa `esp32s3` Rust target, and `espflash`.
- `firmware/scripts/build.sh` builds the image and patches the vendored
  microlink component before compiling.

## What is recorded here

Only facts that stay true across commits: the fork point, the test gate and the
build host. Test counts, timings, link measurements and hardware results are not
invented or copied forward in this file.

## See also

- [`../README.md`](../README.md): overview, layout and quick start.
- [`ARCHITECTURE.md`](ARCHITECTURE.md): core/firmware split and message flow.
