//! Safe wrappers around the `dbridge_net` C shim (microlink).
//!
//! The tailnet transport replaces the TCP relay to the VPS: the board becomes a
//! node in the operator's tailnet and exchanges MAVLink datagrams with the
//! ground station directly. No public port, no relay process, no token.
//!
//! Everything here is a thin `unsafe extern "C"` wrapper; the state machine,
//! the ring and the microlink instance live in `components/dbridge_net`.

use std::ffi::CString;
use std::os::raw::{c_char, c_int};

#[repr(C)]
struct NetConfig {
    auth_key: *const c_char,
    device_name: *const c_char,
    peer_ip: u32,
    peer_port: u16,
    local_port: u16,
}

extern "C" {
    fn dbridge_net_start(cfg: *const NetConfig) -> c_int;
    fn dbridge_net_stop();
    fn dbridge_net_connected() -> bool;
    fn dbridge_net_vpn_ip() -> u32;
    fn dbridge_net_state() -> c_int;
    fn dbridge_net_send(data: *const u8, len: usize) -> c_int;
    fn dbridge_net_send_to(data: *const u8, len: usize, ip: u32, port: u16) -> c_int;
    fn dbridge_net_poll(
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
        src_ip: *mut u32,
        src_port: *mut u16,
    ) -> c_int;
}

const ESP_OK: c_int = 0;

/// Parse `a.b.c.d` into host byte order without pulling in `std`'s parser
/// (which is available here, but this keeps the shim's byte order explicit).
pub fn parse_ipv4(text: &str) -> Option<u32> {
    let mut value = 0u32;
    let mut octets = 0;
    for part in text.trim().split('.') {
        let byte: u8 = part.parse().ok()?;
        value = (value << 8) | byte as u32;
        octets += 1;
    }
    if octets == 4 {
        Some(value)
    } else {
        None
    }
}

/// `100.64.0.1` from host byte order.
pub fn ip_to_string(ip: u32) -> String {
    format!(
        "{}.{}.{}.{}",
        (ip >> 24) & 0xFF,
        (ip >> 16) & 0xFF,
        (ip >> 8) & 0xFF,
        ip & 0xFF
    )
}

/// Name the microlink state the same way the console prints it.
///
/// The C API returns a bare integer, and `state 4` on a console tells nobody
/// anything unless they happen to have `microlink.h` open. The numbers are
/// `microlink_state_t`; -1 means `Net::start` has not run yet.
pub fn state_name(state: i32) -> &'static str {
    match state {
        0 => "idle",
        1 => "waiting for wifi",
        2 => "connecting",
        3 => "registering",
        4 => "connected",
        5 => "reconnecting",
        6 => "error",
        7 => "auth failed",
        _ => "not started",
    }
}

pub struct Net;

impl Net {
    /// Start microlink. Wi-Fi must already be connected.
    pub fn start(
        auth_key: &str,
        device_name: &str,
        peer_ip: &str,
        peer_port: u16,
        local_port: u16,
    ) -> anyhow::Result<()> {
        let peer_ip = parse_ipv4(peer_ip)
            .ok_or_else(|| anyhow::anyhow!("invalid tailnet peer address: {peer_ip}"))?;

        let auth = CString::new(auth_key)?;
        let name = CString::new(device_name)?;
        let cfg = NetConfig {
            auth_key: auth.as_ptr(),
            device_name: name.as_ptr(),
            peer_ip,
            peer_port,
            local_port,
        };

        let rc = unsafe { dbridge_net_start(&cfg) };
        if rc != ESP_OK {
            anyhow::bail!("dbridge_net_start failed: {rc}");
        }
        Ok(())
    }

    /// Tear microlink down. Not used yet: a lost link is recovered by microlink
    /// itself, and a config change reboots the board.
    #[allow(dead_code)]
    pub fn stop() {
        unsafe { dbridge_net_stop() }
    }

    pub fn connected() -> bool {
        unsafe { dbridge_net_connected() }
    }

    pub fn vpn_ip() -> u32 {
        unsafe { dbridge_net_vpn_ip() }
    }

    /// microlink state as an integer, `-1` before start.
    pub fn state() -> i32 {
        unsafe { dbridge_net_state() }
    }

    pub fn send(data: &[u8]) -> anyhow::Result<()> {
        let rc = unsafe { dbridge_net_send(data.as_ptr(), data.len()) };
        if rc != ESP_OK {
            anyhow::bail!("dbridge_net_send failed: {rc}");
        }
        Ok(())
    }

    /// Send to an explicit peer, learned from the last ground-station datagram.
    ///
    /// Mission Planner's `UDPCl` sends from an ephemeral port, so a reply to the
    /// configured peer port would land on a socket nobody reads. The bridge
    /// remembers where the ground station actually spoke from.
    pub fn send_to(data: &[u8], ip: u32, port: u16) -> anyhow::Result<()> {
        let rc = unsafe { dbridge_net_send_to(data.as_ptr(), data.len(), ip, port) };
        if rc != ESP_OK {
            anyhow::bail!("dbridge_net_send_to failed: {rc}");
        }
        Ok(())
    }

    /// Non-blocking receive. `None` means the ring is empty.
    pub fn poll(buf: &mut [u8]) -> Option<RxDatagram> {
        let mut len = 0usize;
        let mut src_ip = 0u32;
        let mut src_port = 0u16;
        let got = unsafe {
            dbridge_net_poll(
                buf.as_mut_ptr(),
                buf.len(),
                &mut len,
                &mut src_ip,
                &mut src_port,
            )
        };
        if got == 0 {
            return None;
        }
        Some(RxDatagram {
            len,
            src_ip,
            src_port,
        })
    }
}

/// One received datagram. The source is carried because the shim already has it:
/// the platform compares it with the configured ground station and, when it
/// matches, sends telemetry back to this exact endpoint (see `Net::send_to`).
pub struct RxDatagram {
    pub len: usize,
    pub src_ip: u32,
    pub src_port: u16,
}

impl RxDatagram {
    /// The datagram bytes inside the buffer it was polled into.
    #[allow(dead_code)]
    pub fn data<'a>(&self, buf: &'a [u8]) -> &'a [u8] {
        &buf[..self.len]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_dotted_quad() {
        assert_eq!(parse_ipv4("100.64.1.2"), Some(0x64400102));
        assert_eq!(parse_ipv4(" 0.0.0.0 "), Some(0));
        assert_eq!(parse_ipv4("100.64.1"), None);
        assert_eq!(parse_ipv4("100.64.1.256"), None);
        assert_eq!(parse_ipv4(""), None);
    }

    #[test]
    fn prints_back() {
        assert_eq!(ip_to_string(0x64400102), "100.64.1.2");
        assert_eq!(ip_to_string(0), "0.0.0.0");
    }

    #[test]
    fn states_read_as_words() {
        assert_eq!(state_name(4), "connected");
        assert_eq!(state_name(-1), "not started");
        assert_eq!(state_name(99), "not started");
    }
}
