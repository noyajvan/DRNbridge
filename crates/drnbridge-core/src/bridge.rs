//! The MAVLink bridge.
//!
//! DRNbridge only moves MAVLink 2 frames between the flight-controller UART and
//! the ground-station link. It never arms, never changes a mode, never starts a
//! calibration and never decides that a mission has ended: those decisions
//! belong to the autopilot and the ground station.
//!
//! The one thing the bridge does beyond byte forwarding is look at
//! `PARAM_VALUE` frames. A whole-list request is served by ArduPilot at the
//! `PARAMS` stream rate, so a 4G or DERP link takes minutes and Mission Planner
//! re-asks, which restarts the walk. Once the list has passed through, the
//! bridge caches it and answers the next request locally. Everything else is
//! forwarded unchanged.
//!
//! Every side effect goes through [`Io`], so the whole bridge is testable on a
//! host.

use crate::consts::*;
use crate::io::Io;
use crate::mavlink::frame::STX_V2;
use crate::mavlink::{self, Frame, Parser};
use crate::messages::{self, Heartbeat, Statustext};
use crate::queues::TextRing;
use crate::Config;

/// How long a parameter walk may go without progress before it counts as stalled.
///
/// While a walk is progressing, `PARAM_REQUEST_LIST` from the ground station is held
/// back (see [`Bridge::feed_gcs_bytes`]); after this long with no new parameter, the
/// held request is replayed so a dead download can always be restarted.
///
/// Deliberately long. The flight controller pauses mid-walk - measured gaps of
/// 15-20 s between parameters around indices 320-420 and again near 1000 - and a
/// short window turns every such pause into a restart at index 0.
const PARAM_WALK_STALL_MS: u32 = 45_000;
/// Upper bound for the cached parameter list (ArduPilot reports ~1129).
const PARAM_CACHE_LIMIT: usize = 4096;
/// One cached `PARAM_VALUE` every 4 ms (~250/s, about 9 KiB/s of frames).
const PARAM_REPLAY_INTERVAL_MS: u32 = 4;
/// Frames a single `tick` may replay.
const PARAM_REPLAY_BURST_MAX: u32 = 8;
/// Frames per datagram while replaying.
///
/// microlink charges ~20 ms per datagram on the DERP path, so packing several
/// frames into one datagram is what makes the replay fast. MAVLink parsers find
/// frame boundaries in the byte stream, so several frames in one datagram are
/// legal; pymavlink reads them all. Set back to 1 if a ground station ever drops
/// frames from a packed datagram.
const PARAM_REPLAY_FRAMES_PER_DATAGRAM: usize = 8;
/// `CRC_EXTRA` of `PARAM_VALUE` from the MAVLink common dialect.
const PARAM_VALUE_CRC_EXTRA: u8 = 220;
/// `PARAM_REQUEST_READ` (MAVLink common id 20) and its `CRC_EXTRA`.
const PARAM_REQUEST_READ_MSGID: u32 = 20;
const PARAM_REQUEST_READ_CRC_EXTRA: u8 = 214;

/// One cached `PARAM_VALUE`, small enough that 1129 of them fit on the heap.
#[derive(Debug, Clone, Copy, PartialEq)]
struct CachedParam {
    value: f32,
    count: u16,
    index: u16,
    /// Source identity of the flight controller, kept so the replay is
    /// indistinguishable from the FC's own frames.
    sysid: u8,
    compid: u8,
    typ: u8,
    id: [u8; 16],
}

/// Parameter-walk and transport state that is not configuration.
#[derive(Debug, Clone)]
struct MavStatics {
    /// Last time a UDP send failed; the next send backs off for 250 ms.
    last_fwd_fail_ms: u32,
    /// When the station became associated without an address (0 = not in that state).
    no_ip_since_ms: u32,

    // --- parameter download tracking (see `feed_gcs_bytes`) ---
    walk_max_index: u16,
    walk_count: u16,
    walk_progress_ms: u32,
    /// A `PARAM_REQUEST_LIST` held back while a walk was running, kept exactly as
    /// the ground station sent it so it can be replayed with the same sysid/compid.
    held_list_request: Option<Vec<u8>>,
    /// Bytes of the ground station's stream not yet handed to the flight controller.
    gcs_pending: Vec<u8>,
    walk_held: u32,
    walk_forwarded: u32,

    // --- parameter cache ---
    param_cache: Vec<Option<CachedParam>>,
    param_cache_count: u16,
    /// Set once a walk reached the last index, sticky across restarts.
    walk_reached_end: bool,
    param_replay_next: u16,
    param_replay_active: bool,
    param_replay_last_ms: u32,
    param_cache_hits: u32,
}

impl Default for MavStatics {
    fn default() -> Self {
        MavStatics {
            last_fwd_fail_ms: 0,
            no_ip_since_ms: 0,
            walk_max_index: 0,
            walk_count: 0,
            walk_progress_ms: 0,
            held_list_request: None,
            gcs_pending: Vec::new(),
            walk_held: 0,
            walk_forwarded: 0,
            param_cache: Vec::new(),
            param_cache_count: 0,
            walk_reached_end: false,
            param_replay_next: 0,
            param_replay_active: false,
            param_replay_last_ms: 0,
            param_cache_hits: 0,
        }
    }
}

/// The whole bridge state.
#[derive(Debug, Clone)]
pub struct Bridge {
    pub cfg: Config,

    // --- Wi-Fi / transport ---
    pub has_wifi: bool,
    pub has_server: bool,
    pub wifi_on: bool,
    /// True while the Wi-Fi setup AP (APSTA) is active.
    pub wifi_setup: bool,
    pub wifi_activating: bool,
    pub wifi_try_start: u32,
    pub sta_was_connected: bool,
    pub last_sta_status: i32,
    /// Start of the "never found an access point" countdown.
    wifi_timeout_chk_ms: u32,
    wifi_last_retry_ms: u32,
    wifi_last_ok_ms: u32,
    wifi_restart_timer: u32,

    // --- MAVLink ---
    pub parser: Parser,
    pub tx_seq: u8,
    pub fc_sys_id: u8,

    // --- clocks / counters ---
    pub start_time: u32,
    pub last_wifi_hb: u32,
    pub last_serial_log: u32,
    pub last_server_pkt_ms: u32,
    pub fc_bytes: u32,
    pub fc_msgs: u32,

    // --- queues / console ---
    pub status_queue: TextRing<STATUS_QUEUE_SIZE>,
    pub input_buffer: String,

    mav: MavStatics,
}

impl Bridge {
    /// Fresh bridge with the stored configuration applied.
    pub fn new(cfg: Config) -> Self {
        Bridge {
            cfg,
            has_wifi: false,
            has_server: false,
            wifi_on: false,
            wifi_setup: true,
            wifi_activating: false,
            wifi_try_start: 0,
            sta_was_connected: false,
            last_sta_status: -1,
            wifi_timeout_chk_ms: 0,
            wifi_last_retry_ms: 0,
            wifi_last_ok_ms: 0,
            wifi_restart_timer: 0,
            parser: Parser::new(),
            tx_seq: 0,
            fc_sys_id: 1,
            start_time: 0,
            last_wifi_hb: 0,
            last_serial_log: 0,
            last_server_pkt_ms: 0,
            fc_bytes: 0,
            fc_msgs: 0,
            status_queue: TextRing::new(),
            input_buffer: String::new(),
            mav: MavStatics::default(),
        }
    }

    /// Startup: log the banner, queue a status line and bring Wi-Fi up.
    pub fn boot(&mut self, io: &mut dyn Io) {
        self.start_time = io.now_ms();
        io.log("\n=== DRNbridge MAVLink 2 bridge ===");
        io.log("> ");
        self.queue_statustext("DRNbridge ready");
        if self.cfg.has_ssid() {
            self.wifi_activate(io);
        }
    }

    // ---------------------------------------------------------------------
    // Outgoing MAVLink helpers
    // ---------------------------------------------------------------------

    /// Frame + sequence a payload as MAVLink 2 from the bridge's own system id.
    fn encode(&mut self, msgid: u32, payload: Vec<u8>) -> Vec<u8> {
        let extra = messages::defs::find(msgid).map(|d| d.crc_extra());
        let seq = self.tx_seq;
        self.tx_seq = self.tx_seq.wrapping_add(1);
        mavlink::encode_v2(
            seq,
            self.cfg.sys_id,
            MAV_COMP_ID_ONBOARD_COMPUTER,
            msgid,
            &payload,
            extra,
        )
    }

    /// Forward traffic towards the GCS (TCP first, then UDP).
    pub fn forward_to_wifi(&mut self, io: &mut dyn Io, data: &[u8]) {
        if !self.wifi_on || !io.wifi_connected() {
            return;
        }
        if io.tcp_connected() {
            if !io.tcp_send(data) {
                // The platform closes a dead socket; stop believing it is up.
                self.has_server = false;
            }
            return;
        }
        // UDP fallback: two copies, with a 250 ms backoff after a failure.
        let now = io.now_ms();
        if self.mav.last_fwd_fail_ms != 0 && now.wrapping_sub(self.mav.last_fwd_fail_ms) < 250 {
            return;
        }
        if !io.udp_send(data) {
            self.mav.last_fwd_fail_ms = now;
        }
        if !io.udp_send(data) {
            self.mav.last_fwd_fail_ms = now;
        }
    }

    /// `sendToBoth`: FC UART and the radio link.
    pub fn send_to_both(&mut self, io: &mut dyn Io, data: &[u8]) {
        io.fc_write(data);
        self.forward_to_wifi(io, data);
    }

    /// Encode + send to the FC only.
    fn send_fc(&mut self, io: &mut dyn Io, msgid: u32, payload: Vec<u8>) {
        let bytes = self.encode(msgid, payload);
        io.fc_write(&bytes);
    }

    /// Like `send_fc`, for messages the crate has no schema entry for.
    fn send_fc_extra(&mut self, io: &mut dyn Io, msgid: u32, payload: Vec<u8>, extra: u8) {
        let seq = self.tx_seq;
        self.tx_seq = self.tx_seq.wrapping_add(1);
        let bytes = mavlink::encode_v2(
            seq,
            self.cfg.sys_id,
            MAV_COMP_ID_ONBOARD_COMPUTER,
            msgid,
            &payload,
            Some(extra),
        );
        io.fc_write(&bytes);
    }

    /// `STATUSTEXT` to the FC only.
    pub fn send_statustext(&mut self, io: &mut dyn Io, text: &str) {
        let st = Statustext {
            severity: MAV_SEVERITY_INFO,
            text: text.to_string(),
        };
        self.send_fc(io, messages::id::STATUSTEXT, st.payload());
    }

    /// `STATUSTEXT` to the GCS link only.
    pub fn send_statustext_udp(&mut self, io: &mut dyn Io, text: &str) {
        if !self.wifi_on || !io.wifi_connected() {
            return;
        }
        let st = Statustext {
            severity: MAV_SEVERITY_INFO,
            text: text.to_string(),
        };
        let bytes = self.encode(messages::id::STATUSTEXT, st.payload());
        self.forward_to_wifi(io, &bytes);
    }

    /// Queue a `STATUSTEXT` for the 500 ms heartbeat drain.
    pub fn queue_statustext(&mut self, text: &str) {
        self.status_queue.push(text);
    }

    /// Drain up to 5 queued lines.
    pub fn send_queued_statustext(&mut self, io: &mut dyn Io) {
        for _ in 0..5 {
            let Some(text) = self.status_queue.pop() else {
                break;
            };
            let st = Statustext {
                severity: MAV_SEVERITY_INFO,
                text,
            };
            let bytes = self.encode(messages::id::STATUSTEXT, st.payload());
            self.send_to_both(io, &bytes);
        }
    }

    /// `HEARTBEAT` to the FC only.
    ///
    /// ArduPilot treats a component that sends heartbeats as a GCS; sending one
    /// also keeps its GCS failsafe satisfied. It is deliberately *not* forwarded
    /// to the ground station: Mission Planner would latch onto system 1,
    /// component 191 as the vehicle and address parameter requests there, which
    /// never answers `PARAM_VALUE`.
    pub fn send_heartbeat(&mut self, io: &mut dyn Io) {
        let hb = Heartbeat {
            custom_mode: 0,
            typ: MAV_TYPE_ONBOARD_CONTROLLER,
            autopilot: MAV_AUTOPILOT_INVALID,
            base_mode: 0,
            system_status: 0,
            mavlink_version: 3,
        };
        let bytes = self.encode(messages::id::HEARTBEAT, hb.payload());
        io.fc_write(&bytes);
    }

    // ---------------------------------------------------------------------
    // Wi-Fi control
    // ---------------------------------------------------------------------

    pub fn wifi_activate(&mut self, io: &mut dyn Io) {
        if self.wifi_on || !self.cfg.has_ssid() {
            return;
        }
        self.wifi_on = true;
        self.has_wifi = false;
        self.has_server = false;
        io.wifi_activate(&self.cfg);
        self.wifi_activating = true;
        self.wifi_try_start = io.now_ms();
        // Start the "no access point" give-up countdown fresh for every
        // activation, so each attempt gets a full minute.
        self.wifi_timeout_chk_ms = self.wifi_try_start;
    }

    pub fn wifi_deactivate(&mut self, io: &mut dyn Io) {
        if !self.wifi_on {
            return;
        }
        self.wifi_on = false;
        self.wifi_activating = false;
        self.sta_was_connected = false;
        self.has_wifi = false;
        self.has_server = false;
        io.wifi_deactivate();
        self.queue_statustext("WiFi OFF");
    }

    pub fn wifi_retry_connect(&mut self, io: &mut dyn Io) {
        if !self.wifi_on || !self.cfg.has_ssid() {
            return;
        }
        io.wifi_retry_connect();
    }

    pub fn wifi_full_restart(&mut self, io: &mut dyn Io) {
        if !self.wifi_on {
            return;
        }
        self.queue_statustext("WiFi restart");
        io.wifi_full_restart(&self.cfg);
        self.wifi_activating = true;
        self.wifi_try_start = io.now_ms();
    }

    // ---------------------------------------------------------------------
    // Inbound data
    // ---------------------------------------------------------------------

    /// Feed bytes read from the flight controller: verify, forward, cache params.
    pub fn feed_fc_bytes(&mut self, io: &mut dyn Io, data: &[u8]) {
        let mut frames: Vec<Frame> = Vec::new();
        self.parser.push_slice(data, &mut frames);
        self.fc_bytes = self.fc_bytes.wrapping_add(data.len() as u32);
        for frame in frames {
            self.fc_msgs = self.fc_msgs.wrapping_add(1);
            if frame.msgid == mavlink::frame::PARAM_VALUE_MSGID {
                if let Some((count, index)) = mavlink::frame::param_value_index(&frame.raw) {
                    self.note_param_progress(io.now_ms(), count, index);
                }
                self.cache_param(&frame);
            }
            // Known messages are re-encoded as MAVLink 2, unknown ones go through
            // verbatim because their CRC_EXTRA cannot be recomputed.
            let bytes = frame.relay_bytes();
            self.forward_to_wifi(io, &bytes);
        }
    }

    /// Feed bytes received from the GCS (TCP or UDP).
    ///
    /// Everything reaches the flight controller exactly as it arrived, byte for
    /// byte, with one exception: `PARAM_REQUEST_LIST` while a parameter walk is
    /// already running. ArduPilot restarts its walk on every such request, and
    /// Mission Planner re-sends the request while its dialog sees no progress.
    /// A request that arrives mid-walk is held, and replayed unchanged (same
    /// sysid/compid, so the FC keeps answering the real ground station) if the
    /// walk stalls.
    pub fn feed_gcs_bytes(&mut self, io: &mut dyn Io, data: &[u8]) {
        let now = io.now_ms();
        self.last_server_pkt_ms = now;
        self.has_server = true;

        self.mav.gcs_pending.extend_from_slice(data);
        loop {
            if self.mav.gcs_pending.is_empty() {
                break;
            }
            if self.mav.gcs_pending[0] != STX_V2 {
                // Not a MAVLink 2 frame boundary: pass everything up to the next
                // marker straight through (relay keep-alives, serial noise).
                let upto = self
                    .mav
                    .gcs_pending
                    .iter()
                    .position(|&b| b == STX_V2)
                    .unwrap_or(self.mav.gcs_pending.len());
                let passthrough = self.mav.gcs_pending[..upto].to_vec();
                io.fc_write(&passthrough);
                self.mav.gcs_pending.drain(..upto);
                continue;
            }
            // MAVLink 2 header: FD, len, incompat, compat, seq, sysid, compid, msgid[3].
            const HEADER: usize = 10;
            if self.mav.gcs_pending.len() < HEADER {
                break; // wait for the rest
            }
            let total = HEADER + self.mav.gcs_pending[1] as usize + 2;
            if self.mav.gcs_pending.len() < total {
                break; // wait for the rest
            }
            let msgid = (self.mav.gcs_pending[7] as u32)
                | ((self.mav.gcs_pending[8] as u32) << 8)
                | ((self.mav.gcs_pending[9] as u32) << 16);
            let frame_bytes = self.mav.gcs_pending[..total].to_vec();
            if msgid == mavlink::frame::PARAM_REQUEST_LIST_MSGID && self.param_cache_ready() {
                // Answer from memory instead of restarting a two-minute walk.
                if !self.mav.param_replay_active {
                    self.mav.param_replay_active = true;
                    self.mav.param_replay_next = 0;
                    self.mav.param_replay_last_ms = now.wrapping_sub(PARAM_REPLAY_INTERVAL_MS);
                    self.mav.param_cache_hits = self.mav.param_cache_hits.wrapping_add(1);
                }
                self.mav.gcs_pending.drain(..total);
                continue;
            }
            if msgid == mavlink::frame::PARAM_REQUEST_LIST_MSGID
                && !self.accept_list_request(now, &frame_bytes)
            {
                self.mav.gcs_pending.drain(..total);
                continue;
            }
            io.fc_write(&frame_bytes);
            self.mav.gcs_pending.drain(..total);
        }
        // A frame that never completes must not pile up for ever.
        if self.mav.gcs_pending.len() > 512 {
            let rest = std::mem::take(&mut self.mav.gcs_pending);
            io.fc_write(&rest);
        }
    }

    /// Record progress of the parameter download the flight controller is serving.
    fn note_param_progress(&mut self, now: u32, count: u16, index: u16) {
        // Pseudo-parameters (index 0xFFFF) are not list entries. Counting one as
        // the walk's high-water mark ends the walk on paper and lets every list
        // request through, which restarts the FC at index 0.
        if count == 0 || index >= count {
            return;
        }
        let walk = &mut self.mav;
        walk.walk_count = count;
        if index + 1 >= count {
            walk.walk_reached_end = true;
        }
        if index < walk.walk_max_index {
            walk.walk_max_index = index;
        } else if index > walk.walk_max_index {
            walk.walk_max_index = index;
        }
        walk.walk_progress_ms = now;
    }

    /// Record one `PARAM_VALUE` for the cache.
    fn cache_param(&mut self, frame: &Frame) {
        let Some((count, index)) = mavlink::frame::param_value_index(&frame.raw) else {
            return;
        };
        if count == 0 || index >= count || count as usize > PARAM_CACHE_LIMIT {
            return;
        }
        let payload = &frame.payload;
        if payload.len() < 4 {
            return;
        }
        let mut id = [0u8; 16];
        let name = payload.get(8..).unwrap_or(&[]);
        let n = name.len().min(id.len());
        id[..n].copy_from_slice(&name[..n]);
        let entry = CachedParam {
            value: f32::from_le_bytes([payload[0], payload[1], payload[2], payload[3]]),
            count,
            index,
            sysid: frame.sysid,
            compid: frame.compid,
            typ: payload.get(24).copied().unwrap_or(0),
            id,
        };
        if self.mav.param_cache.len() < count as usize {
            self.mav.param_cache.resize(count as usize, None);
        }
        self.mav.param_cache[index as usize] = Some(entry);
        self.mav.param_cache_count = count;
    }

    /// True when the cache can answer a list request.
    ///
    /// A complete list is ideal, but a real link loses the odd frame: the
    /// measured walk delivers 1125 of 1129 indices. Once the FC reached the end
    /// and at least nine tenths is cached, replay it and fetch the holes one by
    /// one. At 98% full the cache is as complete as this link ever gets.
    fn param_cache_ready(&self) -> bool {
        let count = self.mav.param_cache_count as usize;
        if count == 0 {
            return false;
        }
        let cached = self.mav.param_cache.iter().take(count).flatten().count();
        if cached >= count {
            return true;
        }
        if cached * 100 >= count * 98 {
            return true;
        }
        self.mav.walk_reached_end && cached * 10 >= count * 9
    }

    /// Replay the cached list to the ground station, paced so a slow link is not
    /// flooded with 1129 datagrams at once.
    fn service_param_replay(&mut self, io: &mut dyn Io, now: u32) {
        if !self.mav.param_replay_active {
            return;
        }
        let elapsed = now.wrapping_sub(self.mav.param_replay_last_ms);
        if elapsed < PARAM_REPLAY_INTERVAL_MS {
            return;
        }
        self.mav.param_replay_last_ms = now;
        let mut budget = (elapsed / PARAM_REPLAY_INTERVAL_MS).min(PARAM_REPLAY_BURST_MAX);
        let mut batch: Vec<u8> = Vec::with_capacity(PARAM_REPLAY_FRAMES_PER_DATAGRAM * 48);
        let mut frames = 0;
        while budget > 0 {
            budget -= 1;
            let before = batch.len();
            if !self.replay_next_into(&mut batch, io) {
                break;
            }
            if batch.len() > before {
                frames += 1;
            }
            if frames >= PARAM_REPLAY_FRAMES_PER_DATAGRAM {
                self.forward_to_wifi(io, &batch);
                batch.clear();
                frames = 0;
            }
        }
        if !batch.is_empty() {
            self.forward_to_wifi(io, &batch);
        }
    }

    /// Append the next cached parameter to `batch`; `false` when the replay has
    /// finished. Holes in the cache are requested from the FC instead.
    fn replay_next_into(&mut self, batch: &mut Vec<u8>, io: &mut dyn Io) -> bool {
        let index = self.mav.param_replay_next;
        let count = self.mav.param_cache_count;
        if index >= count {
            self.mav.param_replay_active = false;
            return false;
        }
        self.mav.param_replay_next = index.wrapping_add(1);
        let Some(Some(p)) = self.mav.param_cache.get(index as usize).copied() else {
            self.send_param_request_read(io, index);
            return true;
        };
        let mut payload = Vec::with_capacity(25);
        payload.extend_from_slice(&p.value.to_le_bytes());
        payload.extend_from_slice(&p.count.to_le_bytes());
        payload.extend_from_slice(&p.index.to_le_bytes());
        payload.extend_from_slice(&p.id);
        payload.push(p.typ);
        let seq = self.tx_seq;
        self.tx_seq = self.tx_seq.wrapping_add(1);
        let bytes = mavlink::encode_v2(
            seq,
            p.sysid,
            p.compid,
            mavlink::frame::PARAM_VALUE_MSGID,
            &payload,
            Some(PARAM_VALUE_CRC_EXTRA),
        );
        batch.extend_from_slice(&bytes);
        true
    }

    /// `PARAM_REQUEST_READ` by index, with an empty name (ArduPilot honours the
    /// index when the name is empty).
    fn send_param_request_read(&mut self, io: &mut dyn Io, index: u16) {
        let mut payload = Vec::with_capacity(20);
        payload.extend_from_slice(&index.to_le_bytes());
        payload.push(self.fc_sys_id);
        payload.push(MAV_COMP_ID_AUTOPILOT1);
        payload.extend_from_slice(&[0u8; 16]);
        self.send_fc_extra(
            io,
            PARAM_REQUEST_READ_MSGID,
            payload,
            PARAM_REQUEST_READ_CRC_EXTRA,
        );
    }

    /// Is the flight controller part-way through a parameter walk, and still moving?
    fn param_walk_running(&self, now: u32) -> bool {
        let walk = &self.mav;
        walk.walk_count > 0
            && walk.walk_max_index + 1 < walk.walk_count
            && now.wrapping_sub(walk.walk_progress_ms) < PARAM_WALK_STALL_MS
    }

    /// Decide whether a `PARAM_REQUEST_LIST` from the ground station goes to the FC.
    /// Returns false when it was held instead.
    fn accept_list_request(&mut self, now: u32, raw: &[u8]) -> bool {
        if self.param_walk_running(now) {
            self.mav.held_list_request = Some(raw.to_vec());
            self.mav.walk_held = self.mav.walk_held.wrapping_add(1);
            false
        } else {
            self.mav.held_list_request = None;
            self.mav.walk_forwarded = self.mav.walk_forwarded.wrapping_add(1);
            true
        }
    }

    // ---------------------------------------------------------------------
    // Main loop
    // ---------------------------------------------------------------------

    /// One iteration of the main loop: transport watchdogs, heartbeat, replay.
    pub fn tick(&mut self, io: &mut dyn Io) {
        let now = io.now_ms();

        // Associated but without an address is a dead end the Wi-Fi driver does
        // not report: after a reconnect DHCP can fail while the station still
        // looks connected, and every relay connection then fails.
        let ip = io.local_ip();
        let no_address = ip.is_empty() || ip == "0.0.0.0";
        if self.wifi_on && io.wifi_connected() && no_address {
            if self.mav.no_ip_since_ms == 0 {
                self.mav.no_ip_since_ms = now;
            } else if now.wrapping_sub(self.mav.no_ip_since_ms) >= 10_000 {
                self.mav.no_ip_since_ms = 0;
                self.queue_statustext("WiFi up without an address, restarting");
                let cfg = self.cfg.clone();
                io.wifi_full_restart(&cfg);
            }
        } else {
            self.mav.no_ip_since_ms = 0;
        }

        // A download that stopped moving can always be restarted: replay the
        // list request that was held back, byte for byte.
        if self.mav.held_list_request.is_some() {
            let finished =
                self.mav.walk_count > 0 && self.mav.walk_max_index + 1 >= self.mav.walk_count;
            let stalled = self.mav.walk_progress_ms == 0
                || now.wrapping_sub(self.mav.walk_progress_ms) >= PARAM_WALK_STALL_MS;
            if finished || stalled {
                if let Some(raw) = self.mav.held_list_request.take() {
                    if !finished {
                        io.fc_write(&raw);
                        self.mav.walk_forwarded = self.mav.walk_forwarded.wrapping_add(1);
                    }
                }
            }
        }

        self.service_param_replay(io, now);

        if now.wrapping_sub(self.last_wifi_hb) >= 500 {
            self.send_heartbeat(io);
            self.send_queued_statustext(io);
            self.last_wifi_hb = now;
        }

        let st_connected = io.wifi_connected();
        let st_dead = io.wifi_radio_dead();
        let st: i32 = if st_connected {
            3
        } else if st_dead {
            255
        } else {
            6
        };

        // Wi-Fi just came up.
        if self.wifi_activating && st_connected {
            self.wifi_activating = false;
            self.sta_was_connected = true;
            self.has_wifi = true;
            let ssid = self.cfg.sta_ssid.clone();
            self.queue_statustext(&format!("WiFi: {}", ssid));
            self.send_statustext_udp(io, "DRNbridge ready");
        }

        // Retry while still activating. While the Wi-Fi setup machine owns the
        // radio, it must not be touched here.
        if self.wifi_activating && !st_connected && !self.wifi_setup {
            if now.wrapping_sub(self.wifi_try_start) > 60_000 {
                self.queue_statustext("WiFi full restart");
                self.wifi_full_restart(io);
                self.wifi_last_retry_ms = 0;
            } else if now.wrapping_sub(self.wifi_last_retry_ms) > 30_000 {
                self.wifi_last_retry_ms = now;
                self.queue_statustext("WiFi retry");
                self.wifi_retry_connect(io);
            }
        }

        // Never connected since power-on: after a minute of trying, switch the
        // radio off rather than transmit into nothing forever.
        if !self.sta_was_connected
            && self.wifi_on
            && !self.wifi_setup
            && now.wrapping_sub(self.wifi_timeout_chk_ms) > WIFI_TIMEOUT_MS
        {
            self.wifi_timeout_chk_ms = now;
            self.queue_statustext("WiFi: no AP in 60s, radio off");
            io.log("[WIFI] no AP within 60s of power-on, turning the radio off");
            self.wifi_deactivate(io);
        }

        // Wi-Fi watchdog.
        if self.wifi_on {
            if st_connected {
                self.wifi_last_ok_ms = now;
                self.wifi_restart_timer = 0;
            } else if st_dead {
                if self.wifi_restart_timer == 0 {
                    self.wifi_restart_timer = now;
                }
                if now.wrapping_sub(self.wifi_restart_timer) > 5_000 {
                    self.queue_statustext("WiFi radio dead, restarting");
                    self.wifi_full_restart(io);
                    self.wifi_restart_timer = 0;
                }
            } else if self.sta_was_connected {
                if self.wifi_last_ok_ms != 0 && now.wrapping_sub(self.wifi_last_ok_ms) > 30_000 {
                    self.queue_statustext("WiFi stuck, full restart");
                    self.wifi_full_restart(io);
                    self.wifi_last_ok_ms = 0;
                } else if self.wifi_last_ok_ms != 0
                    && now.wrapping_sub(self.wifi_last_ok_ms) > 10_000
                {
                    if self.wifi_restart_timer == 0 {
                        self.wifi_restart_timer = now;
                    }
                    if now.wrapping_sub(self.wifi_restart_timer) > 5_000 {
                        io.wifi_retry_connect();
                        self.wifi_restart_timer = now;
                    }
                }
            }
        }

        if st != self.last_sta_status && self.wifi_on {
            self.last_sta_status = st;
            if st == 3 {
                self.sta_was_connected = true;
                self.has_wifi = true;
            } else {
                self.has_wifi = false;
            }
        }

        if self.has_server
            && !io.tcp_connected()
            && now.wrapping_sub(self.last_server_pkt_ms) > 30_000
        {
            self.has_server = false;
        }

        if now.wrapping_sub(self.last_serial_log) >= 10_000 {
            io.log(&format!(
                "w={} srv={} fc={}/{} params={}/{}",
                st,
                self.has_server as u8,
                self.fc_bytes,
                self.fc_msgs,
                self.mav.param_cache.iter().flatten().count(),
                self.mav.param_cache_count
            ));
            self.last_serial_log = now;
        }
    }

    /// True if the last STATUS_TEXT queue contains `needle` (tests).
    #[cfg(test)]
    pub fn status_queue_contains(&self, needle: &str) -> bool {
        self.status_queue.contains(needle)
    }
}

impl Default for Bridge {
    fn default() -> Self {
        Bridge::new(Config::default())
    }
}
