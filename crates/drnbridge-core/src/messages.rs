//! Typed MAVLink message definitions plus pack/unpack helpers for the messages
//! the transparent bridge itself speaks.
//!
//! All field orders below are the **wire order** produced by `mavgen`'s
//! "sort fields by decreasing primitive size, stably" rule. The corresponding
//! schemas live in [`defs`] and are the single source of truth for CRC_EXTRA.

use crate::mavlink::frame::{Reader, Writer};

/// Message id constants.
pub mod id {
    pub const HEARTBEAT: u32 = 0;
    pub const STATUSTEXT: u32 = 253;
}

/// Message schemas (field layouts used for CRC_EXTRA computation).
///
/// The whole common-dialect set the bridge may see is kept: [`defs::find`] feeds
/// the parser's CRC verification and `Frame::relay_bytes`, even though only
/// `HEARTBEAT` and `STATUSTEXT` are ever built here.
pub mod defs {
    use crate::mavlink::schema::{array, ext, scalar, MsgDef, Ty::*};

    pub const HEARTBEAT: MsgDef = MsgDef {
        id: 0,
        name: "HEARTBEAT",
        fields: &[
            scalar("type", U8),
            scalar("autopilot", U8),
            scalar("base_mode", U8),
            scalar("custom_mode", U32),
            scalar("system_status", U8),
            scalar("mavlink_version", U8),
        ],
    };

    pub const SYS_STATUS: MsgDef = MsgDef {
        id: 1,
        name: "SYS_STATUS",
        fields: &[
            scalar("onboard_control_sensors_present", U32),
            scalar("onboard_control_sensors_enabled", U32),
            scalar("onboard_control_sensors_health", U32),
            scalar("load", U16),
            scalar("voltage_battery", U16),
            scalar("current_battery", I16),
            scalar("battery_remaining", I8),
            scalar("drop_rate_comm", U16),
            scalar("errors_comm", U16),
            scalar("errors_count1", U16),
            scalar("errors_count2", U16),
            scalar("errors_count3", U16),
            scalar("errors_count4", U16),
            ext("onboard_control_sensors_present_extended", U32),
            ext("onboard_control_sensors_enabled_extended", U32),
            ext("onboard_control_sensors_health_extended", U32),
        ],
    };

    pub const GPS_RAW_INT: MsgDef = MsgDef {
        id: 24,
        name: "GPS_RAW_INT",
        fields: &[
            scalar("time_usec", U64),
            scalar("fix_type", U8),
            scalar("lat", I32),
            scalar("lon", I32),
            scalar("alt", I32),
            scalar("eph", U16),
            scalar("epv", U16),
            scalar("vel", U16),
            scalar("cog", U16),
            scalar("satellites_visible", U8),
            ext("alt_ellipsoid", I32),
            ext("h_acc", U32),
            ext("v_acc", U32),
            ext("vel_acc", U32),
            ext("hdg_acc", U32),
            ext("yaw", U16),
        ],
    };

    pub const RAW_IMU: MsgDef = MsgDef {
        id: 27,
        name: "RAW_IMU",
        fields: &[
            scalar("time_usec", U64),
            scalar("xacc", I16),
            scalar("yacc", I16),
            scalar("zacc", I16),
            scalar("xgyro", I16),
            scalar("ygyro", I16),
            scalar("zgyro", I16),
            scalar("xmag", I16),
            scalar("ymag", I16),
            scalar("zmag", I16),
            ext("id", U8),
            ext("temperature", I16),
        ],
    };

    pub const ATTITUDE: MsgDef = MsgDef {
        id: 30,
        name: "ATTITUDE",
        fields: &[
            scalar("time_boot_ms", U32),
            scalar("roll", F32),
            scalar("pitch", F32),
            scalar("yaw", F32),
            scalar("rollspeed", F32),
            scalar("pitchspeed", F32),
            scalar("yawspeed", F32),
        ],
    };

    pub const MISSION_REQUEST_LIST: MsgDef = MsgDef {
        id: 43,
        name: "MISSION_REQUEST_LIST",
        fields: &[
            scalar("target_system", U8),
            scalar("target_component", U8),
            ext("mission_type", U8),
        ],
    };

    pub const MISSION_COUNT: MsgDef = MsgDef {
        id: 44,
        name: "MISSION_COUNT",
        fields: &[
            scalar("target_system", U8),
            scalar("target_component", U8),
            scalar("count", U16),
            ext("mission_type", U8),
        ],
    };

    pub const MISSION_ACK: MsgDef = MsgDef {
        id: 47,
        name: "MISSION_ACK",
        fields: &[
            scalar("target_system", U8),
            scalar("target_component", U8),
            scalar("type", U8),
            ext("mission_type", U8),
            ext("opaque_id", U32),
        ],
    };

    pub const MISSION_ITEM_INT: MsgDef = MsgDef {
        id: 73,
        name: "MISSION_ITEM_INT",
        fields: &[
            scalar("target_system", U8),
            scalar("target_component", U8),
            scalar("seq", U16),
            scalar("frame", U8),
            scalar("command", U16),
            scalar("current", U8),
            scalar("autocontinue", U8),
            scalar("param1", F32),
            scalar("param2", F32),
            scalar("param3", F32),
            scalar("param4", F32),
            scalar("x", I32),
            scalar("y", I32),
            scalar("z", F32),
            ext("mission_type", U8),
        ],
    };

    pub const VFR_HUD: MsgDef = MsgDef {
        id: 74,
        name: "VFR_HUD",
        fields: &[
            scalar("airspeed", F32),
            scalar("groundspeed", F32),
            scalar("heading", I16),
            scalar("throttle", U16),
            scalar("alt", F32),
            scalar("climb", F32),
        ],
    };

    pub const COMMAND_LONG: MsgDef = MsgDef {
        id: 76,
        name: "COMMAND_LONG",
        fields: &[
            scalar("target_system", U8),
            scalar("target_component", U8),
            scalar("command", U16),
            scalar("confirmation", U8),
            scalar("param1", F32),
            scalar("param2", F32),
            scalar("param3", F32),
            scalar("param4", F32),
            scalar("param5", F32),
            scalar("param6", F32),
            scalar("param7", F32),
        ],
    };

    pub const MAG_CAL_PROGRESS: MsgDef = MsgDef {
        id: 191,
        name: "MAG_CAL_PROGRESS",
        fields: &[
            scalar("compass_id", U8),
            scalar("cal_mask", U8),
            scalar("cal_status", U8),
            scalar("attempt", U8),
            scalar("completion_pct", U8),
            array("completion_mask", U8, 10),
            scalar("direction_x", F32),
            scalar("direction_y", F32),
            scalar("direction_z", F32),
        ],
    };

    pub const MAG_CAL_REPORT: MsgDef = MsgDef {
        id: 192,
        name: "MAG_CAL_REPORT",
        fields: &[
            scalar("compass_id", U8),
            scalar("cal_mask", U8),
            scalar("cal_status", U8),
            scalar("autosaved", U8),
            scalar("fitness", F32),
            scalar("ofs_x", F32),
            scalar("ofs_y", F32),
            scalar("ofs_z", F32),
            scalar("diag_x", F32),
            scalar("diag_y", F32),
            scalar("diag_z", F32),
            scalar("offdiag_x", F32),
            scalar("offdiag_y", F32),
            scalar("offdiag_z", F32),
            ext("orientation_confidence", F32),
            ext("old_orientation", U8),
            ext("new_orientation", U8),
            ext("scale_factor", F32),
        ],
    };

    pub const EKF_STATUS_REPORT: MsgDef = MsgDef {
        id: 193,
        name: "EKF_STATUS_REPORT",
        fields: &[
            scalar("flags", U16),
            scalar("velocity_variance", F32),
            scalar("pos_horiz_variance", F32),
            scalar("pos_vert_variance", F32),
            scalar("compass_variance", F32),
            scalar("terrain_alt_variance", F32),
            ext("airspeed_variance", F32),
        ],
    };

    pub const EXTENDED_SYS_STATE: MsgDef = MsgDef {
        id: 245,
        name: "EXTENDED_SYS_STATE",
        fields: &[scalar("vtol_state", U8), scalar("landed_state", U8)],
    };

    pub const STATUSTEXT: MsgDef = MsgDef {
        id: 253,
        name: "STATUSTEXT",
        fields: &[
            scalar("severity", U8),
            array("text", Char, 50),
            ext("id", U16),
            ext("chunk_seq", U8),
        ],
    };

    /// Every schema the parser may need CRC_EXTRA for.
    pub const ALL: &[&MsgDef] = &[
        &HEARTBEAT,
        &SYS_STATUS,
        &GPS_RAW_INT,
        &RAW_IMU,
        &ATTITUDE,
        &MISSION_REQUEST_LIST,
        &MISSION_COUNT,
        &MISSION_ACK,
        &MISSION_ITEM_INT,
        &VFR_HUD,
        &COMMAND_LONG,
        &MAG_CAL_PROGRESS,
        &MAG_CAL_REPORT,
        &EKF_STATUS_REPORT,
        &EXTENDED_SYS_STATE,
        &STATUSTEXT,
    ];

    /// Look up a schema by message id.
    pub fn find(msgid: u32) -> Option<&'static MsgDef> {
        ALL.iter().copied().find(|d| d.id == msgid)
    }
}

// ---------------------------------------------------------------------------
// Typed message structs
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Heartbeat {
    pub custom_mode: u32,
    pub typ: u8,
    pub autopilot: u8,
    pub base_mode: u8,
    pub system_status: u8,
    pub mavlink_version: u8,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Statustext {
    pub severity: u8,
    pub text: String,
}

// ---------------------------------------------------------------------------
// Decoders
// ---------------------------------------------------------------------------

impl Heartbeat {
    pub fn decode(p: &[u8]) -> Self {
        let mut r = Reader::new(p);
        Heartbeat {
            custom_mode: r.u32(),
            typ: r.u8(),
            autopilot: r.u8(),
            base_mode: r.u8(),
            system_status: r.u8(),
            mavlink_version: r.u8(),
        }
    }
    /// Build a MAVLink payload (wire order) - used by `send_heartbeat`.
    pub fn payload(&self) -> Vec<u8> {
        let mut w = Writer::new();
        w.u32(self.custom_mode);
        w.u8(self.typ);
        w.u8(self.autopilot);
        w.u8(self.base_mode);
        w.u8(self.system_status);
        w.u8(self.mavlink_version);
        w.into_vec()
    }
}

impl Statustext {
    pub fn decode(p: &[u8]) -> Self {
        let mut r = Reader::new(p);
        let severity = r.u8();
        let text = r.char_array(50);
        Statustext { severity, text }
    }
    pub fn payload(&self) -> Vec<u8> {
        let mut w = Writer::new();
        w.u8(self.severity);
        w.char_array(&self.text, 50);
        w.into_vec()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::consts::{MAV_AUTOPILOT_INVALID, MAV_SEVERITY_INFO, MAV_TYPE_ONBOARD_CONTROLLER};

    #[test]
    fn heartbeat_pack_decode_roundtrip() {
        let hb = Heartbeat {
            custom_mode: 3,
            typ: MAV_TYPE_ONBOARD_CONTROLLER,
            autopilot: MAV_AUTOPILOT_INVALID,
            base_mode: 0,
            system_status: 0,
            mavlink_version: 0,
        };
        let p = hb.payload();
        assert_eq!(p.len(), defs::HEARTBEAT.base_len());
        assert_eq!(Heartbeat::decode(&p), hb);
    }

    #[test]
    fn statustext_payload_and_decode() {
        let st = Statustext {
            severity: MAV_SEVERITY_INFO,
            text: "Bridge Ready".to_string(),
        };
        let p = st.payload();
        assert_eq!(p.len(), 51);
        let back = Statustext::decode(&p);
        assert_eq!(back.severity, MAV_SEVERITY_INFO);
        assert_eq!(back.text, "Bridge Ready");
    }

    #[test]
    fn heartbeat_schema_crc_extra() {
        assert_eq!(defs::HEARTBEAT.crc_extra(), 50);
    }

    #[test]
    fn statustext_schema_crc_extra() {
        assert_eq!(defs::STATUSTEXT.crc_extra(), 83);
    }
}
