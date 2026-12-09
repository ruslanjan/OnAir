// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Drone Remote ID messages (ASTM F3411-22a, ASD-STAN EN 4709-002 "Open Drone ID"): decoding, encoding (the test signal) and
// the BLE / Wi-Fi carriers (port of `core/src/rid/rid_proto.cpp`). Every message is 25 bytes. BLE legacy advertising carries
// one message as service data (UUID 0xFFFA, application code 0x0D, a counter); a Wi-Fi beacon carries a message pack in a
// vendor specific element (OUI FA:0B:BC, type 0x0D, a counter).

use super::*;

/// The service data AD structure (31 bytes) of one message.
pub fn ble_service_data(counter: u8, m: &Message) -> Vec<u8> {
    let mut v = vec![
        (4 + 1 + MSG_SIZE) as u8,
        0x16,
        BLE_UUID as u8,
        (BLE_UUID >> 8) as u8,
        APP_CODE,
        counter,
    ];
    v.extend_from_slice(&encode_message(m));
    v
}

/// The vendor specific element of a message pack.
pub fn beacon_element(counter: u8, msgs: &[Message]) -> Vec<u8> {
    let pack = encode_pack(msgs);
    let mut v = vec![
        221,
        (5 + pack.len()) as u8,
        OUI[0],
        OUI[1],
        OUI[2],
        APP_CODE,
        counter,
    ];
    v.extend(pack);
    v
}

pub fn msg_type_name(t: u8) -> &'static str {
    match t {
        0 => "Basic ID",
        1 => "Location",
        2 => "Authentication",
        3 => "Self-ID",
        4 => "System",
        5 => "Operator ID",
        PACK => "Message pack",
        _ => "reserved",
    }
}

pub fn ua_type_name(t: u8) -> &'static str {
    const N: [&str; 16] = [
        "not declared",
        "aeroplane",
        "multirotor / helicopter",
        "gyroplane",
        "hybrid lift (VTOL)",
        "ornithopter",
        "glider",
        "kite",
        "free balloon",
        "captive balloon",
        "airship",
        "parachute",
        "rocket",
        "tethered powered",
        "ground obstacle",
        "other",
    ];
    N.get(t as usize).copied().unwrap_or("?")
}

pub fn id_type_name(t: u8) -> &'static str {
    [
        "none",
        "serial number",
        "CAA registration",
        "UTM UUID",
        "session ID",
    ]
    .get(t as usize)
    .copied()
    .unwrap_or("reserved")
}

pub fn status_name(s: u8) -> &'static str {
    [
        "undeclared",
        "on the ground",
        "airborne",
        "emergency",
        "RID failure",
    ]
    .get(s as usize)
    .copied()
    .unwrap_or("reserved")
}

pub fn op_loc_type_name(t: u8) -> &'static str {
    ["take-off", "live GNSS", "fixed"]
        .get(t as usize)
        .copied()
        .unwrap_or("reserved")
}

pub fn auth_type_name(t: u8) -> &'static str {
    const N: [&str; 8] = [
        "none",
        "UAS ID signature",
        "operator ID signature",
        "message set signature",
        "network remote ID",
        "specific",
        "reserved",
        "reserved",
    ];
    match N.get(t as usize) {
        Some(s) => s,
        None if t >= 10 => "private",
        None => "reserved",
    }
}

pub fn category_name(c: u8) -> &'static str {
    ["undefined", "open", "specific", "certified"]
        .get(c as usize)
        .copied()
        .unwrap_or("reserved")
}

pub fn class_name(c: u8) -> String {
    if (1..=7).contains(&c) {
        format!("C{}", c - 1)
    } else {
        "-".into()
    }
}

/// One line for the message log.
pub fn summary(m: &Message) -> String {
    match m.typ {
        BASIC_ID => format!(
            "Basic ID: {} {}, {}",
            id_type_name(m.id_type),
            m.id,
            ua_type_name(m.ua_type)
        ),
        LOCATION if m.pos_valid => format!(
            "Location: {:.6} {:.6}, {:.0} m geo, height {:.0} m, {:.1} m/s, {}, {}",
            m.lat,
            m.lon,
            m.alt_geo,
            m.height,
            m.speed.max(0.0),
            if m.direction < 0.0 {
                "track unknown".to_string()
            } else {
                format!("{:.0} deg", m.direction)
            },
            status_name(m.status)
        ),
        LOCATION => format!("Location: no position, {}", status_name(m.status)),
        AUTH => format!(
            "Authentication: {}, page {}",
            auth_type_name(m.auth_type),
            m.page
        ),
        SELF_ID => format!("Self-ID: {}", m.text),
        SYSTEM if m.op_valid => format!(
            "System: operator {:.6} {:.6} ({}), {} {}",
            m.op_lat,
            m.op_lon,
            op_loc_type_name(m.op_loc_type),
            category_name(m.category),
            class_name(m.ua_class)
        ),
        SYSTEM => "System: no operator position".into(),
        OPERATOR_ID => format!("Operator ID: {}", m.text),
        t => msg_type_name(t).into(),
    }
}
