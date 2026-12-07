//! Persistent configuration, ported from `config.cpp` (ESP32 `Preferences`/NVS).

use crate::consts;
use crate::io::Io;

/// How the bridge reaches the ground station.
///
/// `Tcp` is the original design: an outgoing TCP link to a relay that the
/// operator runs, which forwards the byte stream to the ground station. Every
/// packet of that stream is relayed by a third party and the relay needs a
/// public port.
///
/// `Tailnet` makes the board itself a node in the operator's tailnet
/// (microlink): MAVLink travels as UDP datagrams between two tailnet addresses,
/// with no relay process and no open port on the relay host.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum NetMode {
    #[default]
    Tcp,
    Tailnet,
}

impl NetMode {
    /// Value printed by `STATUS`.
    pub fn as_str(self) -> &'static str {
        match self {
            NetMode::Tcp => "tcp",
            NetMode::Tailnet => "tailnet",
        }
    }

    /// Parse the `NET=` console value. Aliases exist because operators reach for
    /// whichever name they already know.
    pub fn parse(text: &str) -> Option<Self> {
        match text.trim().to_ascii_lowercase().as_str() {
            "tcp" | "relay" | "vps" => Some(NetMode::Tcp),
            "tailnet" | "tailscale" | "ts" | "vpn" => Some(NetMode::Tailnet),
            _ => None,
        }
    }
}

/// Bridge configuration stored in the NVS namespace `dbridge`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Config {
    pub sta_ssid: String,
    pub sta_pass: String,
    pub baud: u32,
    /// MAVLink system id of the bridge itself.
    pub sys_id: u8,
    /// Relay endpoint (the VPS that forwards telemetry to the ground station), as
    /// an IPv4 address in text form. Empty means "not configured", and the bridge
    /// then stays off the network entirely.
    ///
    /// Deliberately *not* a compile-time constant: this repository is public, and a
    /// relay that accepts any client means publishing its address invites strangers
    /// to command the aircraft. The address belongs on the device, in NVS.
    pub gcs_host: String,
    /// Shared secret the relay expects from a drone before it accepts telemetry.
    /// Empty means the relay requires none. Also device configuration, for the same
    /// reason as `gcs_host`.
    pub relay_token: String,
    /// Transport used to reach the ground station.
    pub net: NetMode,
    /// Tailscale auth key (`tskey-auth-...`) for the `tailnet` transport.
    ///
    /// A secret, and a device one for the same reason as `gcs_host`. Also the
    /// reason the transport is off by default: without a key there is nothing to
    /// connect with, and the TCP relay keeps working untouched.
    pub ts_auth_key: String,
    /// Node name this board claims in the tailnet (`NAME=` on the console).
    ///
    /// Empty means "use the built-in default". It is per-device configuration
    /// because a fleet of identical boards would otherwise all register as the
    /// same node, and the control plane silently appends `-1`, `-2`... to the
    /// losers - which makes "which unit is this" unanswerable in the field.
    pub tailnet_name: String,
}

impl Default for Config {
    fn default() -> Self {
        // Mirrors `Config cfg = { "", "", 921600, 1 };`
        Config {
            sta_ssid: String::new(),
            sta_pass: String::new(),
            baud: 921_600,
            sys_id: 1,
            gcs_host: String::new(),
            relay_token: String::new(),
            net: NetMode::Tcp,
            ts_auth_key: String::new(),
            tailnet_name: String::new(),
        }
    }
}

impl Config {
    /// SSID as a fixed `[u8; 32]` buffer, matching the C++ `char[32]` field.
    pub fn ssid_bytes(&self) -> [u8; 32] {
        let mut out = [0u8; 32];
        let b = self.sta_ssid.as_bytes();
        let n = b.len().min(31);
        out[..n].copy_from_slice(&b[..n]);
        out
    }

    /// Password as a fixed `[u8; 64]` buffer.
    pub fn pass_bytes(&self) -> [u8; 64] {
        let mut out = [0u8; 64];
        let b = self.sta_pass.as_bytes();
        let n = b.len().min(63);
        out[..n].copy_from_slice(&b[..n]);
        out
    }

    pub fn has_ssid(&self) -> bool {
        !self.sta_ssid.is_empty()
    }

    /// Is a relay endpoint configured?
    pub fn has_relay(&self) -> bool {
        !self.gcs_host.is_empty()
    }

    /// Node name for the tailnet transport: the configured one, or `fallback`
    /// (the firmware's built-in default) when the operator never set one.
    pub fn tailnet_name_or<'a>(&'a self, fallback: &'a str) -> &'a str {
        if self.tailnet_name.is_empty() {
            fallback
        } else {
            &self.tailnet_name
        }
    }

    /// Tailscale accepts lowercase letters, digits and `-`; anything else is
    /// rewritten by the control plane behind the operator's back, which is how a
    /// node ends up named `unit-02-1`. Reject it at the console instead.
    pub fn is_valid_tailnet_name(name: &str) -> bool {
        !name.is_empty()
            && name.len() <= 63
            && name
                .bytes()
                .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'-')
            && !name.starts_with('-')
            && !name.ends_with('-')
    }

    /// Validate a baud rate, matching the C++ `BAUD=` command range check.
    pub fn is_valid_baud(b: u32) -> bool {
        (9_600..=921_600).contains(&b)
    }
}

/// Values loaded from NVS. The firmware maps this onto its `Preferences` API.
#[derive(Debug, Clone, Default)]
pub struct StoredConfig {
    pub ssid: Option<String>,
    pub pass: Option<String>,
    pub baud: Option<u32>,
    pub sys_id: Option<u8>,
    pub gcs_host: Option<String>,
    pub relay_token: Option<String>,
    pub net: Option<String>,
    pub ts_auth_key: Option<String>,
    pub tailnet_name: Option<String>,
}

impl Config {
    /// Apply values read from persistent storage, reproducing the defaults in
    /// `loadConfig()`. Note the original firmware hard-codes `sys_id = 1`
    /// after reading it, which we reproduce faithfully.
    pub fn apply_stored(&mut self, stored: StoredConfig) {
        if let Some(s) = stored.ssid {
            self.sta_ssid = s;
        }
        if let Some(p) = stored.pass {
            self.sta_pass = p;
        }
        if let Some(h) = stored.gcs_host {
            self.gcs_host = h;
        }
        if let Some(t) = stored.relay_token {
            self.relay_token = t;
        }
        if let Some(n) = stored.net.as_deref().and_then(NetMode::parse) {
            self.net = n;
        }
        if let Some(k) = stored.ts_auth_key {
            self.ts_auth_key = k;
        }
        if let Some(n) = stored.tailnet_name {
            self.tailnet_name = n;
        }
        self.baud = stored.baud.unwrap_or(921_600);
        // `cfg.sys_id = p.getUInt("sys_id", 1); cfg.sys_id = 1;`
        let _ = stored.sys_id;
        self.sys_id = 1;
    }
}

/// Convenience used by the terminal `SAVE` command.
pub fn persist(io: &mut dyn Io, cfg: &Config) {
    io.save_config(cfg);
}

/// Sanity-check the constants the config layer depends on.
#[allow(dead_code)]
const _: () = {
    assert!(consts::UDP_PORT != 0);
};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn net_mode_parses_aliases() {
        assert_eq!(NetMode::parse("tcp"), Some(NetMode::Tcp));
        assert_eq!(NetMode::parse("TCP"), Some(NetMode::Tcp));
        assert_eq!(NetMode::parse(" relay "), Some(NetMode::Tcp));
        assert_eq!(NetMode::parse("tailnet"), Some(NetMode::Tailnet));
        assert_eq!(NetMode::parse("Tailscale"), Some(NetMode::Tailnet));
        assert_eq!(NetMode::parse("vpn"), Some(NetMode::Tailnet));
        assert_eq!(NetMode::parse(""), None);
        assert_eq!(NetMode::parse("mesh"), None);
    }

    #[test]
    fn net_mode_round_trips_through_status_string() {
        assert_eq!(NetMode::parse(NetMode::Tcp.as_str()), Some(NetMode::Tcp));
        assert_eq!(
            NetMode::parse(NetMode::Tailnet.as_str()),
            Some(NetMode::Tailnet)
        );
    }

    #[test]
    fn transport_defaults_to_tcp() {
        // The relay path is what every board in the field is configured for. A
        // firmware update must not silently move a board off it.
        assert_eq!(Config::default().net, NetMode::Tcp);
        assert!(Config::default().ts_auth_key.is_empty());
    }

    #[test]
    fn stored_transport_and_key_are_applied() {
        let mut cfg = Config::default();
        cfg.apply_stored(StoredConfig {
            net: Some("tailnet".to_string()),
            ts_auth_key: Some("tskey-auth-k123-abc".to_string()),
            ..StoredConfig::default()
        });
        assert_eq!(cfg.net, NetMode::Tailnet);
        assert_eq!(cfg.ts_auth_key, "tskey-auth-k123-abc");
    }

    #[test]
    fn unknown_stored_transport_keeps_the_default() {
        let mut cfg = Config::default();
        cfg.apply_stored(StoredConfig {
            net: Some("carrier-pigeon".to_string()),
            ..StoredConfig::default()
        });
        assert_eq!(cfg.net, NetMode::Tcp);
    }
}
