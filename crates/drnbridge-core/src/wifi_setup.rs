//! Wi-Fi setup (APSTA) state machine.
//!
//! Pure logic for the behaviour in `docs/WIFI-SETUP.md`, so it can be tested on
//! a desktop. The firmware (`firmware/src/platform.rs`) drives it with the real
//! clock, the STA connection state and HTTP-request activity.
//!
//! ```text
//! BOOT ─► Apsta ──(STA connected)──► StaOnly
//!           │                            (a lost link stays in StaOnly)
//!           └──(60 s no activity)──► Off   (no auto-retry)
//! ```

/// No config-page activity for this long turns the radio off (spec §APSTA).
pub const SETUP_IDLE_MS: u32 = 60_000;

/// The radio role the firmware should be in.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WifiMode {
    /// AP + STA: not connected. The AP is up with the config page and STA keeps
    /// trying to join the configured network.
    Apsta,
    /// STA only: connected (or previously connected) to the configured network.
    StaOnly,
    /// Radio off (setup timed out; only `WIFI ON` or a reset revives it).
    Off,
}

/// Edge-triggered action returned by [`WifiSetup::update`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WifiAction {
    None,
    /// Bring the AP + config server up.
    StartAp,
    /// Take the AP + config server down.
    StopAp,
    /// Turn the radio off.
    RadioOff,
    /// Turn the radio back on (STA, and the AP if never connected).
    RadioOn,
}

/// The setup state machine.
#[derive(Debug, Clone)]
pub struct WifiSetup {
    mode: WifiMode,
    /// True once the STA has connected; after that we never reopen the AP.
    connected_once: bool,
    /// Time of the last config-page request (wrapping ms clock).
    last_activity_ms: u32,
}

impl WifiSetup {
    /// Boot: always start in [`WifiMode::Apsta`] until the STA connects.
    pub fn new(now_ms: u32) -> Self {
        Self {
            mode: WifiMode::Apsta,
            connected_once: false,
            last_activity_ms: now_ms,
        }
    }

    pub fn mode(&self) -> WifiMode {
        self.mode
    }

    /// True while the AP + config server should be up.
    pub fn ap_up(&self) -> bool {
        self.mode == WifiMode::Apsta
    }

    /// Call from the HTTP handler on every request: keeps the AP alive.
    pub fn note_activity(&mut self, now_ms: u32) {
        if self.mode == WifiMode::Apsta {
            self.last_activity_ms = now_ms;
        }
    }

    /// Tick the machine. `sta_connected` = the STA has an IP.
    pub fn update(&mut self, now_ms: u32, sta_connected: bool) -> WifiAction {
        match self.mode {
            WifiMode::Apsta => {
                if sta_connected {
                    self.mode = WifiMode::StaOnly;
                    self.connected_once = true;
                    WifiAction::StopAp
                } else if now_ms.wrapping_sub(self.last_activity_ms) >= SETUP_IDLE_MS {
                    self.mode = WifiMode::Off;
                    WifiAction::RadioOff
                } else {
                    WifiAction::None
                }
            }
            // A lost link keeps us here; the firmware just reconnects the STA.
            WifiMode::StaOnly => WifiAction::None,
            WifiMode::Off => WifiAction::None,
        }
    }

    /// Console `WIFI ON`. Returns the action to perform.
    pub fn radio_on(&mut self, now_ms: u32) -> WifiAction {
        self.last_activity_ms = now_ms;
        if self.connected_once {
            self.mode = WifiMode::StaOnly;
        } else {
            self.mode = WifiMode::Apsta;
        }
        WifiAction::RadioOn
    }

    /// Console `WIFI OFF`.
    pub fn radio_off(&mut self) {
        self.mode = WifiMode::Off;
    }
}

/// Parse an `application/x-www-form-urlencoded` body into `(key, value)` pairs,
/// with `+` and `%XX` decoding. Pure, so the firmware's config page and the
/// host tests share one implementation.
pub fn parse_form(body: &str) -> Vec<(String, String)> {
    let mut out = Vec::new();
    for pair in body.split('&') {
        if pair.is_empty() {
            continue;
        }
        if let Some((k, v)) = pair.split_once('=') {
            out.push((url_decode(k), url_decode(v)));
        }
    }
    out
}

/// Map a setup form body to the console command lines the bridge already accepts
/// (`SSID=`, `PASS=`, `HOST=`, `TOKEN=`, `BAUD=`) followed by `SAVE`.
pub fn setup_form_commands(body: &str) -> Vec<String> {
    let mut out = Vec::new();
    for (k, v) in parse_form(body) {
        let line = match k.as_str() {
            "ssid" => format!("SSID={v}"),
            "pass" => format!("PASS={v}"),
            "host" => format!("HOST={v}"),
            "token" => format!("TOKEN={v}"),
            "baud" => format!("BAUD={v}"),
            _ => continue,
        };
        out.push(line);
    }
    out.push("SAVE".to_string());
    out
}

fn url_decode(s: &str) -> String {
    let bytes = s.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        match bytes[i] {
            b'+' => {
                out.push(b' ');
                i += 1;
            }
            b'%' if i + 2 < bytes.len() => {
                let hex = |b: u8| (b as char).to_digit(16).map(|d| d as u8);
                if let (Some(h), Some(l)) = (hex(bytes[i + 1]), hex(bytes[i + 2])) {
                    out.push(h * 16 + l);
                    i += 3;
                } else {
                    out.push(bytes[i]);
                    i += 1;
                }
            }
            b => {
                out.push(b);
                i += 1;
            }
        }
    }
    String::from_utf8_lossy(&out).into_owned()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn boot_is_apsta_with_ap_up() {
        let s = WifiSetup::new(0);
        assert_eq!(s.mode(), WifiMode::Apsta);
        assert!(s.ap_up());
    }

    #[test]
    fn sta_connect_stops_the_ap() {
        let mut s = WifiSetup::new(0);
        assert_eq!(s.update(1_000, true), WifiAction::StopAp);
        assert_eq!(s.mode(), WifiMode::StaOnly);
        assert!(!s.ap_up());
    }

    #[test]
    fn idle_60s_turns_the_radio_off() {
        let mut s = WifiSetup::new(0);
        assert_eq!(s.update(59_000, false), WifiAction::None);
        assert_eq!(s.update(60_000, false), WifiAction::RadioOff);
        assert_eq!(s.mode(), WifiMode::Off);
    }

    #[test]
    fn activity_holds_the_ap() {
        let mut s = WifiSetup::new(0);
        s.note_activity(50_000);
        assert_eq!(s.update(100_000, false), WifiAction::None); // 50 s since activity
        assert_eq!(s.mode(), WifiMode::Apsta);
        assert_eq!(s.update(110_000, false), WifiAction::RadioOff); // 60 s since activity
    }

    #[test]
    fn lost_link_after_connect_does_not_reopen_ap() {
        let mut s = WifiSetup::new(0);
        s.update(1_000, true); // -> StaOnly
                               // link lost; a long time passes
        assert_eq!(s.update(500_000, false), WifiAction::None);
        assert_eq!(s.mode(), WifiMode::StaOnly);
        assert!(!s.ap_up());
    }

    #[test]
    fn wifi_on_after_off_reopens_ap_if_never_connected() {
        let mut s = WifiSetup::new(0);
        s.update(60_000, false); // -> Off
        assert_eq!(s.mode(), WifiMode::Off);
        assert_eq!(s.radio_on(70_000), WifiAction::RadioOn);
        assert_eq!(s.mode(), WifiMode::Apsta);
    }

    #[test]
    fn wifi_on_after_off_goes_sta_if_connected_before() {
        let mut s = WifiSetup::new(0);
        s.update(1_000, true); // -> StaOnly (connected_once)
        s.radio_off();
        assert_eq!(s.mode(), WifiMode::Off);
        s.radio_on(10_000);
        assert_eq!(s.mode(), WifiMode::StaOnly);
    }

    #[test]
    fn clock_wrap_is_handled() {
        let mut s = WifiSetup::new(u32::MAX - 10_000);
        // ~5 s later, past the wrap
        assert_eq!(s.update(5_000, false), WifiAction::None);
    }

    #[test]
    fn form_parses_and_decodes() {
        assert_eq!(
            parse_form("ssid=LEO&pass=a%20b&host=1.2.3.4"),
            vec![
                ("ssid".to_string(), "LEO".to_string()),
                ("pass".to_string(), "a b".to_string()),
                ("host".to_string(), "1.2.3.4".to_string()),
            ]
        );
        // '+' is a space; '%41' -> 'A'; a bare pair without '=' is dropped.
        assert_eq!(
            parse_form("ssid=My+Net&p=%41&junk"),
            vec![
                ("ssid".to_string(), "My Net".to_string()),
                ("p".to_string(), "A".to_string()),
            ]
        );
    }

    #[test]
    fn form_maps_to_console_commands_and_appends_save() {
        let cmds = setup_form_commands("ssid=LEO&pass=s3cr3t&host=1.2.3.4&token=abc&baud=921600");
        assert_eq!(
            cmds,
            vec![
                "SSID=LEO",
                "PASS=s3cr3t",
                "HOST=1.2.3.4",
                "TOKEN=abc",
                "BAUD=921600",
                "SAVE",
            ]
        );
    }

    #[test]
    fn form_ignores_unknown_fields_and_always_saves() {
        let cmds = setup_form_commands("nope=1&ssid=X");
        assert_eq!(cmds, vec!["SSID=X", "SAVE"]);
        // Empty body still ends with SAVE (a plain "save what is there").
        assert_eq!(setup_form_commands(""), vec!["SAVE"]);
    }
}
