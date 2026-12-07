//! DRNbridge firmware entry point.
//!
//! This is the Rust equivalent of `firmware/src/main_DrnBrdg.cpp`: a very
//! small `setup()` + `loop()` that owns a [`Platform`] (the hardware layer)
//! and a [`drnbridge_core::Bridge`] (the tested MAVLink bridge logic).
//!
//! ```text
//!   ESP32-S3 ──UART0──▶ flight controller (ArduPilot)
//!        │
//!        ├── Wi-Fi STA ──▶ phone hotspot ──▶ 4G ──▶ VPS ──▶ Mission Planner
//!        └── USB Serial/JTAG console (STATUS / SSID= / PASS= / ...)
//! ```

mod consts;
mod platform;
mod setup;
mod tailnet;

use esp_idf_hal::delay::FreeRtos;
use esp_idf_hal::peripherals::Peripherals;
use esp_idf_svc::eventloop::EspSystemEventLoop;
use esp_idf_svc::nvs::EspDefaultNvsPartition;

use drnbridge_core::{Bridge, Config, Io};
use platform::Platform;

fn main() -> anyhow::Result<()> {
    // Patch the ESP-IDF `std` shims (required before any std I/O).
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();

    // microlink prints every wire packet at INFO ("WG UDP TX: 96 bytes -> ...").
    // At the ~100 packets/s of flight-controller telemetry that floods the USB
    // console, buries our own lines and costs UART time. Its warnings and errors
    // are what an operator needs, so only those stay.
    // microlink logs at the level that suits a debug build: one INFO line per
    // received STUN/DISCO packet, and even its periodic "HEARTBEAT: loop=..."
    // status goes out at WARN. Only its errors are worth an operator's attention.
    // `ml_coord` is deliberately left at INFO: it speaks once per registration,
    // and that is where a rejected auth key or a half-open TLS handshake shows up.
    // Everything below it logs per packet.
    let quiet: [(&str, esp_idf_svc::sys::esp_log_level_t); 7] = [
        ("ml_stun", esp_idf_svc::sys::esp_log_level_t_ESP_LOG_WARN),
        ("ml_disco", esp_idf_svc::sys::esp_log_level_t_ESP_LOG_WARN),
        ("ml_net", esp_idf_svc::sys::esp_log_level_t_ESP_LOG_WARN),
        ("ml_net_io", esp_idf_svc::sys::esp_log_level_t_ESP_LOG_WARN),
        ("ml_udp", esp_idf_svc::sys::esp_log_level_t_ESP_LOG_WARN),
        ("ml_derp", esp_idf_svc::sys::esp_log_level_t_ESP_LOG_ERROR),
        ("ml_wg_mgr", esp_idf_svc::sys::esp_log_level_t_ESP_LOG_ERROR),
    ];
    for (tag, level) in quiet {
        let Ok(tag) = std::ffi::CString::new(tag) else {
            continue;
        };
        unsafe {
            esp_idf_svc::sys::esp_log_level_set(tag.as_ptr(), level);
        }
    }

    let peripherals = Peripherals::take()?;
    let sys_loop = EspSystemEventLoop::take()?;
    let nvs_partition = EspDefaultNvsPartition::take()?;

    let mut platform = Platform::new(peripherals, sys_loop, nvs_partition)?;

    // `loadConfig()`: NVS values, with the same defaults as the original firmware.
    // Built-in credentials: a board with nothing stored (or with an explicitly
    // cleared SSID) starts with these, so there is never a mandatory setup step
    // and the board is never left without a network.
    let mut cfg = Config::default();
    cfg.apply_stored(platform.load_stored_config());
    if !cfg.has_ssid() {
        cfg.sta_ssid = consts::DEFAULT_SSID.to_string();
        cfg.sta_pass = consts::DEFAULT_PASS.to_string();
        log::info!(
            "using built-in credentials: ssid='{}' (change with SSID=/PASS=/SAVE)",
            cfg.sta_ssid
        );
    }

    // The relay address is configuration, not source: this repository is public and
    // the relay accepts any client, so the address belongs on the device.
    platform.set_relay_host(&cfg.gcs_host);
    platform.set_relay_token(&cfg.relay_token);
    platform.set_net_mode(cfg.net);
    platform.set_ts_key(&cfg.ts_auth_key);
    platform.set_tailnet_name(&cfg.tailnet_name);
    if !cfg.has_relay() {
        log::warn!("relay address not stored: use HOST=<ip>, then SAVE");
    }

    let mut bridge = Bridge::new(cfg);
    bridge.boot(&mut platform);

    log::info!(
        "DRNbridge ready (transport={}, relay={})",
        bridge.cfg.net.as_str(),
        if bridge.cfg.has_relay() {
            format!("{}:{}", bridge.cfg.gcs_host, consts::GCS_PORT_TCP)
        } else {
            "not configured".to_string()
        }
    );

    loop {
        // 1. USB console commands (handleTerminalConfig).
        platform.pump_console(&mut bridge);
        // 2. Keep the TCP relay link alive (tcpLinkService).
        platform.service_tcp();
        // 2b. Keep the tailnet link alive (microlink, NET=tailnet).
        platform.service_tailnet();
        // 3. Mission Planner -> FC (bridgeWiFiToFC).
        platform.pump_gcs(&mut bridge);
        // 4. FC -> Mission Planner (bridgeFCtoWiFi).
        platform.pump_fc(&mut bridge);
        // 5. Heartbeats and timeout watchdogs (loop()).
        bridge.tick(&mut platform);
        // 5b. Wi-Fi setup (AP + config page) state machine.
        platform.pump_setup(&mut bridge);

        FreeRtos::delay_ms(1);
    }
}
