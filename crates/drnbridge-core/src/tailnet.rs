//! Tailscale address space, and who counts as an acceptable ground station.
//!
//! On `NET=tailnet` the board sends telemetry to whichever ground station spoke
//! to it last (`platform::learn_gcs_endpoint`). Pinning that to the single
//! configured `HOST` address is too narrow for how this link is used: the
//! operator flies from a Windows laptop, a phone or a tablet at different times,
//! each of which is its own tailnet node with its own address, and a wrong
//! `HOST` fails silently - the board ignores the ground station and the console
//! still says the tailnet is connected.
//!
//! Tailscale hands out addresses from the CGNAT range, so membership of that
//! range is what makes a datagram plausible: nothing outside the tailnet can
//! reach the board's tunnel address in the first place.

use std::net::Ipv4Addr;

/// True for `100.64.0.0/10`, where Tailscale nodes live.
///
/// The real check is stricter (`100.64.0.0/10` is CGNAT shared by several
/// products), but the only traffic that arrives here at all has already crossed
/// the WireGuard tunnel, and every tunnel peer is a tailnet node.
pub fn is_tailnet_ip(ip: Ipv4Addr) -> bool {
    let [first, second, ..] = ip.octets();
    first == 100 && (64..=127).contains(&second)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tailnet_addresses_are_recognised() {
        for addr in [
            "100.94.105.59",
            "100.87.152.108",
            "100.64.0.1",
            "100.127.255.254",
        ] {
            assert!(
                is_tailnet_ip(addr.parse().unwrap()),
                "{addr} is a tailnet node"
            );
        }
        for addr in ["100.63.255.255", "100.128.0.1", "192.168.0.146", "8.8.8.8"] {
            assert!(
                !is_tailnet_ip(addr.parse().unwrap()),
                "{addr} is not a tailnet node"
            );
        }
    }
}
