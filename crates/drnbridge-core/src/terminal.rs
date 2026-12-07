//! USB-console command handling.
//!
//! The firmware polls the USB serial port and feeds one character at a time into
//! [`Bridge::terminal_char`]. The command set is configuration only: the bridge
//! has no flight commands.
//!
//! ```text
//! CMD: STATUS | SSID=name | PASS=pass | BAUD= | HOST=ip | TOKEN=secret |
//!      NET=tcp|tailnet | TSKEY=tskey-auth-... | NAME=node |
//!      WIFI OFF | WIFI ON | SAVE
//! ```

use crate::bridge::Bridge;
use crate::config;
use crate::io::Io;

fn ieq(a: &str, b: &str) -> bool {
    a.eq_ignore_ascii_case(b)
}

/// Command prefixes whose *value* must never be echoed or logged.
const SECRET_PREFIXES: [&str; 3] = ["PASS=", "TOKEN=", "TSKEY="];

/// True when `buf` is a secret command whose value is being typed.
fn typing_secret_value(buf: &str) -> bool {
    let line = buf.trim_start();
    SECRET_PREFIXES.iter().any(|prefix| {
        line.len() >= prefix.len() && line[..prefix.len()].eq_ignore_ascii_case(prefix)
    })
}

impl Bridge {
    /// Feed one byte from the USB console.
    pub fn terminal_char(&mut self, io: &mut dyn Io, c: char) {
        if c == '\n' || c == '\r' {
            io.log("");
            if !self.input_buffer.is_empty() {
                let cmd = self.input_buffer.trim().to_string();
                self.run_command(io, &cmd);
                self.input_buffer.clear();
            }
            io.log("> ");
        } else {
            if !typing_secret_value(&self.input_buffer) {
                io.log(&c.to_string());
            }
            self.input_buffer.push(c);
        }
    }

    /// Execute one already-parsed console command.
    pub fn run_command(&mut self, io: &mut dyn Io, cmd: &str) {
        if ieq(cmd, "STATUS") {
            self.print_status(io);
        } else if let Some(v) = cmd.strip_prefix("SSID=") {
            let val = v.trim();
            if val.is_empty() {
                self.cfg.sta_ssid.clear();
                self.cfg.sta_pass.clear();
                io.log(">> SSID cleared, WiFi OFF");
            } else {
                self.cfg.sta_ssid = val.to_string();
                io.log(&format!(">> SSID = {}", self.cfg.sta_ssid));
            }
        } else if let Some(v) = cmd.strip_prefix("PASS=") {
            self.cfg.sta_pass = v.to_string();
            io.log(if self.cfg.sta_pass.is_empty() {
                ">> PASS cleared"
            } else {
                ">> PASS set"
            });
        } else if let Some(v) = cmd.strip_prefix("BAUD=") {
            let b: u32 = v.trim().parse().unwrap_or(0);
            if crate::Config::is_valid_baud(b) {
                self.cfg.baud = b;
                io.log(&format!(">> BAUD = {}", self.cfg.baud));
            } else {
                io.log(">> Invalid baud");
            }
        } else if let Some(v) = cmd.strip_prefix("HOST=") {
            let val = v.trim();
            if val.is_empty() {
                self.cfg.gcs_host.clear();
                io.set_relay_host("");
                io.log(">> Relay address cleared, relay off");
            } else if val.parse::<std::net::Ipv4Addr>().is_ok() {
                self.cfg.gcs_host = val.to_string();
                io.set_relay_host(val);
                io.log(&format!(">> Relay host = {}", self.cfg.gcs_host));
            } else {
                io.log(">> Invalid address, expected HOST=1.2.3.4");
            }
        } else if let Some(v) = cmd.strip_prefix("TOKEN=") {
            let val = v.trim();
            self.cfg.relay_token = val.to_string();
            io.set_relay_token(val);
            io.log(if val.is_empty() {
                ">> Relay token cleared"
            } else {
                ">> Relay token set"
            });
        } else if let Some(v) = cmd.strip_prefix("NET=") {
            let val = v.trim();
            match crate::NetMode::parse(val) {
                Some(mode) => {
                    self.cfg.net = mode;
                    io.set_net_mode(mode);
                    io.log(&format!(
                        ">> Transport = {} (SAVE to persist)",
                        mode.as_str()
                    ));
                    if mode == crate::NetMode::Tailnet && self.cfg.ts_auth_key.is_empty() {
                        io.log(">> No auth key yet: TSKEY=tskey-auth-... then SAVE");
                    }
                }
                None => io.log(">> Unknown transport, expected NET=tcp or NET=tailnet"),
            }
        } else if let Some(v) = cmd.strip_prefix("NAME=") {
            let val = v.trim().to_ascii_lowercase();
            if val.is_empty() {
                self.cfg.tailnet_name.clear();
                io.set_tailnet_name("");
                io.log(">> Tailnet name cleared (built-in default)");
            } else if crate::Config::is_valid_tailnet_name(&val) {
                self.cfg.tailnet_name = val.clone();
                io.set_tailnet_name(&val);
                io.log(&format!(">> Tailnet name = {val} (SAVE to persist)"));
            } else {
                io.log(">> Bad tailnet name: lowercase letters, digits and '-', max 63");
            }
        } else if let Some(v) = cmd.strip_prefix("TSKEY=") {
            let val = v.trim();
            self.cfg.ts_auth_key = val.to_string();
            io.set_ts_key(val);
            let msg = if val.is_empty() {
                ">> Tailnet key cleared".to_string()
            } else if val.starts_with("tskey-auth-") {
                ">> Tailnet key set".to_string()
            } else {
                format!(
                    ">> Tailnet key set, but it does not start with tskey-auth- ({} chars)",
                    val.len()
                )
            };
            io.log(&msg);
        } else if ieq(cmd, "WIFI OFF") {
            self.wifi_deactivate(io);
            io.log(">> WiFi OFF");
        } else if ieq(cmd, "WIFI ON") {
            self.wifi_activate(io);
            io.log(">> WiFi ON");
        } else if ieq(cmd, "SAVE") {
            config::persist(io, &self.cfg);
            io.log(">> Saved. Rebooting...");
            io.restart();
        } else {
            io.log(
                "CMD: STATUS | SSID=name | PASS=pass | BAUD= | HOST=ip | TOKEN=secret | \
                 NET=tcp|tailnet | TSKEY=tskey-auth-... | NAME= | \
                 WIFI OFF | WIFI ON | SAVE",
            );
        }
    }

    pub(crate) fn print_status(&self, io: &mut dyn Io) {
        io.log("--- STATUS ---");
        io.log(&format!(
            "WiFi: {}  IP: {}{}",
            if io.wifi_connected() { "OK" } else { "NO" },
            io.local_ip(),
            match io.sta_mac() {
                Some(mac) => format!("  MAC: {mac}"),
                None => String::new(),
            }
        ));
        io.log(&format!(
            "GCS: {}  FC: {} bytes  {} msgs",
            if self.has_server { "linked" } else { "idle" },
            self.fc_bytes,
            self.fc_msgs
        ));
        io.log(&format!(
            "Temp: {:.1} C  CPU: {} MHz  RSSI: {} dBm  TX: {} dBm",
            io.temperature_c(),
            io.cpu_mhz(),
            io.rssi_dbm(),
            io.tx_power_dbm()
        ));
        io.log(&format!(
            "WiFi cfg: {} / {}",
            self.cfg.sta_ssid,
            if self.cfg.sta_pass.is_empty() {
                "no pass"
            } else {
                "pass set"
            }
        ));
        io.log(&format!(
            "Relay: {}  token: {}",
            if self.cfg.has_relay() {
                self.cfg.gcs_host.clone()
            } else {
                "not set - HOST=<ip> then SAVE".to_string()
            },
            if self.cfg.relay_token.is_empty() {
                "none"
            } else {
                "set"
            }
        ));
        if let Some(report) = io.tailnet_report() {
            io.log(&format!("Tailnet: {report}"));
        }
        io.log(&format!(
            "Transport: {}  tailnet key: {}",
            self.cfg.net.as_str(),
            if self.cfg.ts_auth_key.is_empty() {
                "none"
            } else {
                "set"
            }
        ));
    }
}
