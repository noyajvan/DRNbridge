//! Board-specific constants for the DRNbridge firmware.
//!
//! These mirror the original C++ project's `include/config.h`, with everything
//! flight-specific removed: the board is a transparent MAVLink bridge.

// The relay's address is deliberately *not* here. This repository is public, and
// the relay accepts any client, so a hard-coded address publishes an invitation to
// command the aircraft. It lives in NVS on the device instead: `HOST=<ip>` on the
// console, then `SAVE`. See `Config::gcs_host`.

/// Outgoing TCP relay port on the VPS (primary, reliable transport).
pub const GCS_PORT_TCP: u16 = 14_553;
/// UDP fallback port (drained by the VPS and by Mission Planner).
pub const GCS_PORT_UDP: u16 = 14_550;

/// Node name this board claims in the tailnet (`NET=tailnet`).
pub const TAILNET_DEVICE_NAME: &str = "drnbridge";

/// Credentials a board with nothing stored starts with, so it connects without
/// any setup step. They are only defaults: `SSID=`/`PASS=`/`SAVE` on the console
/// replace them.
pub const DEFAULT_SSID: &str = "LEO";
pub const DEFAULT_PASS: &str = "88888888";

/// SSID of the temporary setup access point (see `docs/WIFI-SETUP.md`). It is
/// open (no password) and only exists while the board is not connected.
pub const SETUP_AP_SSID: &str = "DRNBRIDGE-SETUP";

/// NVS namespace holding the configuration.
pub const NVS_NAMESPACE: &str = "dbridge";

/// Bytes held back when the relay socket cannot take them immediately.
///
/// A parameter download arrives as one long burst (ArduPilot sends a list of
/// 1129 parameters, about 42 KiB, on request) and that does not fit in a socket
/// send buffer. Queuing it here instead of dropping it is what makes Mission
/// Planner's "Getting params" finish.
pub const TCP_TX_QUEUE: usize = 64 * 1024;
// Flight-controller UART pins on the ESP32-S3-DevKitC-1: TX = GPIO43,
// RX = GPIO44. They are wired directly in `Platform::new`, because the HAL
// needs the concrete pin singletons rather than a number.
