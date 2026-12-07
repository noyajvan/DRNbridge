//! End-to-end tests for the transparent bridge: transport forwarding, GCS
//! pass-through and the parameter-list cache.

use drnbridge_core::io::MockIo;
use drnbridge_core::mavlink::{encode_v2, Frame, Parser, Writer};
use drnbridge_core::messages::{defs, Heartbeat};
use drnbridge_core::{Bridge, Config};

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

/// A bridge with Wi-Fi and the TCP relay up. Nothing is booted, so no watchdog
/// fires until a test advances the clock.
fn bridge() -> (Bridge, MockIo) {
    let mut b = Bridge::new(Config::default());
    b.wifi_on = true;

    let mut io = MockIo::new();
    io.now = 1_000;
    io.connected = true;
    io.tcp = true;
    io.ip = "10.0.0.2".into();
    (b, io)
}

fn frame(msgid: u32, payload: &[u8]) -> Vec<u8> {
    let extra = defs::find(msgid).map(|d| d.crc_extra());
    encode_v2(0, 1, 1, msgid, payload, extra)
}

fn fc_heartbeat() -> Vec<u8> {
    let hb = Heartbeat {
        custom_mode: 0,
        typ: 3,
        autopilot: 3,
        base_mode: 0,
        system_status: 4,
        mavlink_version: 3,
    };
    frame(defs::HEARTBEAT.id, &hb.payload())
}

fn parse_all(bytes: &[u8]) -> Vec<Frame> {
    let mut parser = Parser::new();
    let mut frames = Vec::new();
    parser.push_slice(bytes, &mut frames);
    frames
}

/// `PARAM_VALUE` wire layout: value(f32), count(u16), index(u16), name[16], type(u8).
fn param_value_payload(value: f32, count: u16, index: u16, name: &str) -> Vec<u8> {
    let mut w = Writer::new();
    w.f32(value);
    w.u16(count);
    w.u16(index);
    w.char_array(name, 16);
    w.u8(9);
    w.into_vec()
}

// ---------------------------------------------------------------------------
// Transport
// ---------------------------------------------------------------------------

#[test]
fn fc_frame_is_forwarded_to_tcp_when_connected() {
    let (mut b, mut io) = bridge();
    let hb = fc_heartbeat();
    b.feed_fc_bytes(&mut io, &hb);

    assert_eq!(
        io.tcp_out, hb,
        "the frame must reach the TCP link unchanged"
    );
    assert!(io.udp_out.is_empty(), "no UDP copy when TCP is up");
}

#[test]
fn fc_frame_is_sent_twice_over_udp_without_tcp() {
    let (mut b, mut io) = bridge();
    io.tcp = false;

    let hb = fc_heartbeat();
    b.feed_fc_bytes(&mut io, &hb);

    let mut expected = hb.clone();
    expected.extend_from_slice(&hb);
    assert_eq!(
        io.udp_out, expected,
        "UDP drops packets, so send two copies"
    );
    assert_eq!(io.net_sends, 2);
}

#[test]
fn gcs_bytes_reach_the_fc_byte_for_byte() {
    let (mut b, mut io) = bridge();
    let request = frame(21, &[1, 1]);
    b.feed_gcs_bytes(&mut io, &request);

    assert_eq!(io.fc_out, request);
    assert!(b.has_server, "a GCS packet marks the server as present");
}

#[test]
fn non_mavlink_prefix_is_passed_through_before_the_first_frame() {
    let (mut b, mut io) = bridge();
    let request = frame(21, &[1, 1]);

    let mut stream = vec![0x00, 0x11, 0x22, 0xFF];
    stream.extend_from_slice(&request);
    b.feed_gcs_bytes(&mut io, &stream);

    assert_eq!(
        io.fc_out, stream,
        "serial noise must reach the FC exactly as received"
    );
}

// ---------------------------------------------------------------------------
// Heartbeat / no commands
// ---------------------------------------------------------------------------

#[test]
fn tick_emits_heartbeats_and_never_flight_commands() {
    let (mut b, mut io) = bridge();

    io.now = 100;
    b.tick(&mut io);
    assert!(io.take_fc().is_empty(), "no heartbeat before 500 ms");

    io.now = 600;
    b.tick(&mut io);
    io.now = 1_100;
    b.tick(&mut io);

    let frames = parse_all(&io.take_fc());
    assert_eq!(frames.len(), 2, "one heartbeat per 500 ms");
    for f in &frames {
        assert_eq!(f.msgid, defs::HEARTBEAT.id, "only HEARTBEAT goes to the FC");
    }
    assert!(
        frames.iter().all(|f| f.msgid != defs::COMMAND_LONG.id),
        "the bridge must never arm, set a mode or toggle a relay"
    );
}

// ---------------------------------------------------------------------------
// Parameter list requests
// ---------------------------------------------------------------------------

#[test]
fn param_list_request_is_forwarded_when_no_walk_is_running() {
    let (mut b, mut io) = bridge();
    let request = frame(21, &[1, 1]);
    b.feed_gcs_bytes(&mut io, &request);

    assert_eq!(io.fc_out, request);
}

#[test]
fn param_list_request_is_held_while_a_walk_is_running() {
    let (mut b, mut io) = bridge();
    b.feed_fc_bytes(
        &mut io,
        &frame(22, &param_value_payload(1.0, 1129, 40, "IN_PROGRESS")),
    );

    b.feed_gcs_bytes(&mut io, &frame(21, &[1, 1]));
    assert!(
        io.fc_out.is_empty(),
        "a list request mid-walk would restart the download"
    );
}

#[test]
fn a_complete_param_list_is_answered_from_cache() {
    let (mut b, mut io) = bridge();
    b.feed_fc_bytes(
        &mut io,
        &frame(22, &param_value_payload(1.5, 2, 0, "PARAM_A")),
    );
    b.feed_fc_bytes(
        &mut io,
        &frame(22, &param_value_payload(2.5, 2, 1, "PARAM_B")),
    );
    io.take_fc();
    io.take_net();

    b.feed_gcs_bytes(&mut io, &frame(21, &[1, 1]));
    assert!(
        io.take_fc().is_empty(),
        "a cached list must not restart the walk on the flight controller"
    );

    for _ in 0..3 {
        io.now += 4;
        b.tick(&mut io);
    }

    let frames = parse_all(&io.take_net());
    let params: Vec<_> = frames.iter().filter(|f| f.msgid == 22).collect();
    assert_eq!(params.len(), 2, "both cached parameters must be replayed");
    assert_eq!(
        params[0].payload[0..4],
        [0, 0, 0xc0, 0x3f],
        "value 1.5 must survive the round trip"
    );
    assert_eq!(
        String::from_utf8_lossy(&params[0].payload[8..24]).trim_end_matches('\0'),
        "PARAM_A"
    );
    assert_eq!(
        String::from_utf8_lossy(&params[1].payload[8..24]).trim_end_matches('\0'),
        "PARAM_B"
    );
}
