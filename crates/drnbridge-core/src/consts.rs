//! All compile-time constants the transparent bridge needs.

// ---------------- Buffers / ports ----------------
pub const FC_RX_BUF: usize = 16_384;
pub const FC_TX_BUF: usize = 4_096;
pub const BRIDGE_BUF_SIZE: usize = 2_048;
pub const UDP_PORT: u16 = 14_550;
pub const TCP_PORT: u16 = 14_553;

// ---------------- Timeouts (ms) ----------------
pub const WIFI_TIMEOUT_MS: u32 = 60_000;

// ---------------- Status queue ----------------
pub const STATUS_QUEUE_SIZE: usize = 16;

// ---------------- MAVLink enums ----------------
pub const MAV_COMP_ID_AUTOPILOT1: u8 = 1;
pub const MAV_COMP_ID_ONBOARD_COMPUTER: u8 = 191;

pub const MAV_TYPE_ONBOARD_CONTROLLER: u8 = 18;
pub const MAV_AUTOPILOT_INVALID: u8 = 8;

/// Battery / status severity levels.
pub const MAV_SEVERITY_EMERGENCY: u8 = 0;
pub const MAV_SEVERITY_WARNING: u8 = 4;
pub const MAV_SEVERITY_INFO: u8 = 6;
