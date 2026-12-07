//! # drnbridge-core
//!
//! Portable, host-testable core of **DRNbridge**, a transparent MAVLink 2
//! bridge for ArduPilot.
//!
//! The crate contains no hardware access at all. Every side effect is routed
//! through the [`io::Io`] trait, so the codec, the parameter cache and the
//! transport watchdogs can be exercised on a desktop with `cargo test`.
//!
//! It deliberately contains **no flight logic**: no arming, no mode changes, no
//! calibration, no mission tracking, no crash detection, no relay commands. The
//! bridge moves frames; the autopilot and the ground station decide.
//!
//! ## Layout
//! * [`mavlink`]  - dependency-free MAVLink 2 codec (CRC-16/X.25 + CRC_EXTRA)
//! * [`messages`] - typed pack/unpack for the messages the bridge itself speaks
//! * [`bridge`]   - the [`bridge::Bridge`] object: forwarding, params, watchdogs
//! * [`queues`]   - the outgoing STATUS_TEXT ring buffer
//! * [`config`]   - persistent configuration model
//! * [`terminal`] - USB serial command parser
//! * [`wifi_setup`] - the AP + config page state machine
//! * [`io`]       - the hardware abstraction trait

pub mod bridge;
pub mod config;
pub mod consts;
pub mod io;
pub mod mavlink;
pub mod messages;
pub mod queues;
pub mod tailnet;
pub mod terminal;
pub mod wifi_setup;

pub use bridge::Bridge;
pub use config::{Config, NetMode};
pub use consts::MAV_COMP_ID_ONBOARD_COMPUTER;
pub use io::Io;
