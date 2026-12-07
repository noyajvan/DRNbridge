//! Wi-Fi setup access point + config web page (see `docs/WIFI-SETUP.md`).
//!
//! Serves a single form on `http://192.168.4.1/`. Submitting it queues the same
//! command lines the USB console accepts (`SSID=`, `PASS=`, `HOST=`, `TOKEN=`,
//! `BAUD=`, then `SAVE`); the main loop feeds them into
//! `Bridge::terminal_char`, so the web path and the console path share one
//! implementation. Every request bumps `activity` (ms), which the setup state
//! machine uses for its 60 s idle timeout.

use core::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Arc, Mutex};

use embedded_svc::http::Headers;
use esp_idf_svc::http::server::{Configuration as HttpConfig, EspHttpServer};
use esp_idf_svc::http::Method;
use esp_idf_svc::io::{Read as _, Write as _};

fn now_ms() -> u32 {
    (unsafe { esp_idf_svc::sys::esp_timer_get_time() } as u64 / 1000) as u32
}

const PAGE: &str = r#"<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>DRNbridge setup</title>
<style>body{font-family:sans-serif;margin:1.5em;max-width:32em}
label{display:block;margin:.6em 0 .2em}input{width:100%;padding:.4em;font-size:1em}
button{margin-top:1em;padding:.6em 1.2em;font-size:1em}</style></head><body>
<h2>DRNbridge setup</h2>
<form method="post" action="/save">
<label>SSID <input name="ssid" value="{SSID}"></label>
<label>Password <input name="pass" type="password" value="{PASS}"></label>
<label>Relay host (IPv4) <input name="host" value="{HOST}"></label>
<label>Relay token <input name="token" value="{TOKEN}"></label>
<label>Baud <input name="baud" value="{BAUD}"></label>
<button type="submit">Save &amp; reboot</button>
</form></body></html>"#;

/// The AP + config page. Dropped (`stop`) takes the server down.
pub struct SetupServer {
    server: Option<EspHttpServer<'static>>,
    activity: Arc<AtomicU32>,
    cmds: Arc<Mutex<Vec<String>>>,
}

impl SetupServer {
    pub fn new() -> Self {
        Self {
            server: None,
            activity: Arc::new(AtomicU32::new(0)),
            cmds: Arc::new(Mutex::new(Vec::new())),
        }
    }

    /// Last config-page request time (ms since boot); 0 before the first one.
    pub fn activity_ms(&self) -> u32 {
        self.activity.load(Ordering::Relaxed)
    }

    /// Take the queued command lines (drained by the main loop).
    pub fn take_cmds(&self) -> Vec<String> {
        std::mem::take(&mut *self.cmds.lock().unwrap())
    }

    /// Start the config server (idempotent).
    pub fn start(&mut self, ssid: &str, pass: &str, host: &str, token: &str, baud: u32) {
        if self.server.is_some() {
            return;
        }
        let cfg = HttpConfig::default();
        let server = match EspHttpServer::new(&cfg) {
            Ok(s) => s,
            Err(e) => {
                log::warn!("setup: http server start failed: {e:?}");
                return;
            }
        };
        let mut server = server;

        let page = PAGE
            .replace("{SSID}", &html_escape(ssid))
            .replace("{PASS}", &html_escape(pass))
            .replace("{HOST}", &html_escape(host))
            .replace("{TOKEN}", &html_escape(token))
            .replace("{BAUD}", &baud.to_string());
        let page: &'static str = Box::leak(page.into_boxed_str());

        let act = self.activity.clone();
        let _ = server.fn_handler::<anyhow::Error, _>("/", Method::Get, move |req| {
            act.store(now_ms(), Ordering::Relaxed);
            req.into_ok_response()?.write_all(page.as_bytes())?;
            Ok(())
        });

        let act = self.activity.clone();
        let cmds = self.cmds.clone();
        let _ = server.fn_handler::<anyhow::Error, _>("/save", Method::Post, move |mut req| {
            act.store(now_ms(), Ordering::Relaxed);
            let len = req.content_len().unwrap_or(0) as usize;
            if len > 1024 {
                req.into_status_response(413)?.write_all(b"too big")?;
                return Ok(());
            }
            let mut buf = vec![0u8; len];
            req.read_exact(&mut buf)?;
            let form = String::from_utf8_lossy(&buf);
            let out = drnbridge_core::wifi_setup::setup_form_commands(&form);
            cmds.lock().unwrap().extend(out);

            req.into_ok_response()?
                .write_all(b"<html><body>Saved. Rebooting...</body></html>")?;
            Ok(())
        });

        self.server = Some(server);
        log::info!("setup: config page up at http://192.168.4.1/");
    }

    /// Stop the config server (drops it, freeing the handlers).
    pub fn stop(&mut self) {
        if self.server.take().is_some() {
            log::info!("setup: config page down");
        }
    }
}

impl Default for SetupServer {
    fn default() -> Self {
        Self::new()
    }
}

fn html_escape(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
}
