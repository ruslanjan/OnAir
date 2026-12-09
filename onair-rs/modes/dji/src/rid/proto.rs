// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Drone Remote ID messages (ASTM F3411-22a, ASD-STAN EN 4709-002 "Open Drone ID"): decoding, encoding (the test signal) and
//! the BLE / Wi-Fi carriers (port of `core/src/rid/rid_proto.cpp`). Every message is 25 bytes. BLE legacy advertising carries
//! one message as service data (UUID 0xFFFA, application code 0x0D, a counter); a Wi-Fi beacon carries a message pack in a
//! vendor specific element (OUI FA:0B:BC, type 0x0D, a counter).

pub const MSG_SIZE: usize = 25;
pub const BLE_UUID: u16 = 0xFFFA;
pub const APP_CODE: u8 = 0x0D;
pub const OUI: [u8; 3] = [0xFA, 0x0B, 0xBC];

pub const BASIC_ID: u8 = 0;
pub const LOCATION: u8 = 1;
pub const AUTH: u8 = 2;
pub const SELF_ID: u8 = 3;
pub const SYSTEM: u8 = 4;
pub const OPERATOR_ID: u8 = 5;
pub const PACK: u8 = 0xF;

/// One message. Unknown values are kept as the spec marks them: speed < 0, direction < 0, an altitude <= -1000,
/// timestamp < 0.
#[derive(Clone, Debug, PartialEq)]
pub struct Message {
    pub typ: u8,
    pub version: u8,
    // Basic ID
    pub id_type: u8,
    pub ua_type: u8,
    pub id: String,
    // Location / vector
    pub status: u8,
    pub height_type: u8,
    pub pos_valid: bool,
    pub lat: f64,
    pub lon: f64,
    pub alt_baro: f64,
    pub alt_geo: f64,
    pub height: f64,
    pub speed: f64,
    pub vspeed: Option<f64>,
    pub direction: f64,
    pub horiz_acc: u8,
    pub vert_acc: u8,
    pub baro_acc: u8,
    pub speed_acc: u8,
    pub timestamp: i32,
    pub ts_acc: u8,
    // Authentication
    pub auth_type: u8,
    pub page: u8,
    pub last_page: u8,
    pub auth_length: u8,
    pub auth_time: u32,
    pub auth_data: Vec<u8>,
    // Self-ID, Operator ID
    pub desc_type: u8,
    pub text: String,
    // System
    pub op_loc_type: u8,
    pub class_type: u8,
    pub op_valid: bool,
    pub op_lat: f64,
    pub op_lon: f64,
    pub op_alt: f64,
    pub area_count: u16,
    pub area_radius: u32,
    pub area_ceiling: f64,
    pub area_floor: f64,
    pub category: u8,
    pub ua_class: u8,
    pub sys_time: u32,
    pub op_id_type: u8,
}

impl Default for Message {
    fn default() -> Self {
        Message {
            typ: 0,
            version: 2,
            id_type: 0,
            ua_type: 0,
            id: String::new(),
            status: 0,
            height_type: 0,
            pos_valid: false,
            lat: 0.0,
            lon: 0.0,
            alt_baro: -1000.0,
            alt_geo: -1000.0,
            height: -1000.0,
            speed: -1.0,
            vspeed: None,
            direction: -1.0,
            horiz_acc: 0,
            vert_acc: 0,
            baro_acc: 0,
            speed_acc: 0,
            timestamp: -1,
            ts_acc: 0,
            auth_type: 0,
            page: 0,
            last_page: 0,
            auth_length: 0,
            auth_time: 0,
            auth_data: Vec::new(),
            desc_type: 0,
            text: String::new(),
            op_loc_type: 0,
            class_type: 0,
            op_valid: false,
            op_lat: 0.0,
            op_lon: 0.0,
            op_alt: -1000.0,
            area_count: 1,
            area_radius: 0,
            area_ceiling: -1000.0,
            area_floor: -1000.0,
            category: 0,
            ua_class: 0,
            sys_time: 0,
            op_id_type: 0,
        }
    }
}

fn get16(p: &[u8]) -> u16 {
    u16::from_le_bytes([p[0], p[1]])
}
fn get32(p: &[u8]) -> u32 {
    u32::from_le_bytes([p[0], p[1], p[2], p[3]])
}
fn alt_dec(v: u16) -> f64 {
    f64::from(v) * 0.5 - 1000.0
}
fn alt_enc(a: f64) -> u16 {
    if a.is_nan() || a <= -1000.0 {
        return 0;
    }
    ((a + 1000.0) / 0.5).round().clamp(0.0, 65535.0) as u16
}
fn deg_enc(d: f64) -> u32 {
    (d * 1e7).round() as i32 as u32
}
/// A null-padded ASCII field, printable characters only.
fn text(p: &[u8]) -> String {
    let s: String = p
        .iter()
        .take_while(|&&c| c != 0)
        .map(|&c| {
            if (32..127).contains(&c) {
                c as char
            } else {
                '?'
            }
        })
        .collect();
    s.trim_end_matches(' ').to_string()
}
fn put_text(p: &mut [u8], s: &str) {
    for (i, v) in p.iter_mut().enumerate() {
        *v = s.as_bytes().get(i).copied().unwrap_or(0);
    }
}

/// 25 bytes to a message; None for an unknown type.
pub fn decode_message(m: &[u8]) -> Option<Message> {
    if m.len() < MSG_SIZE {
        return None;
    }
    let mut o = Message {
        typ: m[0] >> 4,
        version: m[0] & 15,
        ..Message::default()
    };
    match o.typ {
        BASIC_ID => {
            o.id_type = m[1] >> 4;
            o.ua_type = m[1] & 15;
            if o.id_type == 3 {
                for i in 0..16 {
                    o.id += &format!("{:02x}", m[2 + i]);
                    if matches!(i, 3 | 5 | 7 | 9) {
                        o.id.push('-');
                    }
                }
            } else {
                o.id = text(&m[2..22]);
            }
        }
        LOCATION => {
            o.status = m[1] >> 4;
            o.height_type = (m[1] >> 2) & 1;
            let (ew, mult) = ((m[1] >> 1) & 1 != 0, m[1] & 1 != 0);
            let dir = u32::from(m[2]) + if ew { 180 } else { 0 };
            o.direction = if dir <= 360 {
                f64::from(dir % 360)
            } else {
                -1.0
            };
            o.speed = if !mult {
                f64::from(m[3]) * 0.25
            } else if m[3] == 255 {
                -1.0
            } else {
                f64::from(m[3]) * 0.75 + 255.0 * 0.25
            };
            let vs = m[4] as i8;
            o.vspeed = (vs != 126).then_some(f64::from(vs) * 0.5);
            let (la, lo) = (get32(&m[5..]) as i32, get32(&m[9..]) as i32);
            o.lat = f64::from(la) * 1e-7;
            o.lon = f64::from(lo) * 1e-7;
            o.pos_valid = (la != 0 || lo != 0) && o.lat.abs() <= 90.0 && o.lon.abs() <= 180.0;
            o.alt_baro = alt_dec(get16(&m[13..]));
            o.alt_geo = alt_dec(get16(&m[15..]));
            o.height = alt_dec(get16(&m[17..]));
            o.horiz_acc = m[19] & 15;
            o.vert_acc = m[19] >> 4;
            o.speed_acc = m[20] & 15;
            o.baro_acc = m[20] >> 4;
            let ts = get16(&m[21..]);
            o.timestamp = if ts == 0xFFFF || ts > 36000 {
                -1
            } else {
                i32::from(ts)
            };
            o.ts_acc = m[23] & 15;
        }
        AUTH => {
            o.auth_type = m[1] >> 4;
            o.page = m[1] & 15;
            if o.page == 0 {
                o.last_page = m[2] & 15;
                o.auth_length = m[3];
                o.auth_time = get32(&m[4..]);
                o.auth_data = m[8..25].to_vec();
            } else {
                o.auth_data = m[2..25].to_vec();
            }
        }
        SELF_ID => {
            o.desc_type = m[1];
            o.text = text(&m[2..25]);
        }
        SYSTEM => {
            o.op_loc_type = m[1] & 3;
            o.class_type = (m[1] >> 2) & 7;
            let (la, lo) = (get32(&m[2..]) as i32, get32(&m[6..]) as i32);
            o.op_lat = f64::from(la) * 1e-7;
            o.op_lon = f64::from(lo) * 1e-7;
            o.op_valid = (la != 0 || lo != 0) && o.op_lat.abs() <= 90.0 && o.op_lon.abs() <= 180.0;
            o.area_count = get16(&m[10..]);
            o.area_radius = u32::from(m[12]) * 10;
            o.area_ceiling = alt_dec(get16(&m[13..]));
            o.area_floor = alt_dec(get16(&m[15..]));
            o.category = m[17] >> 4;
            o.ua_class = m[17] & 15;
            o.op_alt = alt_dec(get16(&m[18..]));
            o.sys_time = get32(&m[20..]);
        }
        OPERATOR_ID => {
            o.op_id_type = m[1];
            o.text = text(&m[2..22]);
        }
        _ => return None,
    }
    Some(o)
}

/// A message or a message pack: the messages appended to `out`; returns how many, None when malformed.
pub fn decode_block(p: &[u8], out: &mut Vec<Message>) -> Option<usize> {
    if p.len() < MSG_SIZE {
        return None;
    }
    if p[0] >> 4 != PACK {
        out.push(decode_message(p)?);
        return Some(1);
    }
    if p[1] as usize != MSG_SIZE {
        return None;
    }
    let cnt = p[2] as usize;
    if !(1..=10).contains(&cnt) || p.len() < 3 + cnt * MSG_SIZE {
        return None;
    }
    let mut got = 0;
    for i in 0..cnt {
        let q = &p[3 + i * MSG_SIZE..3 + (i + 1) * MSG_SIZE];
        if q[0] >> 4 == PACK {
            continue;
        }
        if let Some(m) = decode_message(q) {
            out.push(m);
            got += 1;
        }
    }
    Some(got)
}

pub fn encode_message(m: &Message) -> [u8; MSG_SIZE] {
    let mut o = [0u8; MSG_SIZE];
    o[0] = (m.typ & 15) << 4 | (m.version & 15);
    match m.typ {
        BASIC_ID => {
            o[1] = (m.id_type & 15) << 4 | (m.ua_type & 15);
            put_text(&mut o[2..22], &m.id);
        }
        LOCATION => {
            let dir = if m.direction < 0.0 {
                361
            } else {
                m.direction.round() as u32 % 360
            };
            let ew = (180..361).contains(&dir);
            let (mult, sp) = if m.speed < 0.0 {
                (1, 255)
            } else if m.speed <= 255.0 * 0.25 {
                (0, (m.speed / 0.25).round() as u8)
            } else {
                (
                    1,
                    ((m.speed - 255.0 * 0.25) / 0.75).round().min(254.0) as u8,
                )
            };
            o[1] = (m.status & 15) << 4 | (m.height_type & 1) << 2 | if ew { 2 } else { 0 } | mult;
            o[2] = (if ew { dir - 180 } else { dir }).min(255) as u8;
            o[3] = sp;
            o[4] = match m.vspeed {
                Some(v) => (v.clamp(-62.0, 62.0) / 0.5) as i8 as u8,
                None => 126,
            };
            o[5..9].copy_from_slice(&(if m.pos_valid { deg_enc(m.lat) } else { 0 }).to_le_bytes());
            o[9..13].copy_from_slice(&(if m.pos_valid { deg_enc(m.lon) } else { 0 }).to_le_bytes());
            o[13..15].copy_from_slice(&alt_enc(m.alt_baro).to_le_bytes());
            o[15..17].copy_from_slice(&alt_enc(m.alt_geo).to_le_bytes());
            o[17..19].copy_from_slice(&alt_enc(m.height).to_le_bytes());
            o[19] = (m.vert_acc & 15) << 4 | (m.horiz_acc & 15);
            o[20] = (m.baro_acc & 15) << 4 | (m.speed_acc & 15);
            let ts: u16 = if m.timestamp < 0 {
                0xFFFF
            } else {
                m.timestamp.min(65535) as u16
            };
            o[21..23].copy_from_slice(&ts.to_le_bytes());
            o[23] = m.ts_acc & 15;
        }
        AUTH => {
            o[1] = (m.auth_type & 15) << 4 | (m.page & 15);
            if m.page == 0 {
                o[2] = m.last_page;
                o[3] = m.auth_length;
                o[4..8].copy_from_slice(&m.auth_time.to_le_bytes());
                for (i, &b) in m.auth_data.iter().take(17).enumerate() {
                    o[8 + i] = b;
                }
            } else {
                for (i, &b) in m.auth_data.iter().take(23).enumerate() {
                    o[2 + i] = b;
                }
            }
        }
        SELF_ID => {
            o[1] = m.desc_type;
            put_text(&mut o[2..25], &m.text);
        }
        SYSTEM => {
            o[1] = (m.class_type & 7) << 2 | (m.op_loc_type & 3);
            o[2..6]
                .copy_from_slice(&(if m.op_valid { deg_enc(m.op_lat) } else { 0 }).to_le_bytes());
            o[6..10]
                .copy_from_slice(&(if m.op_valid { deg_enc(m.op_lon) } else { 0 }).to_le_bytes());
            o[10..12].copy_from_slice(&m.area_count.to_le_bytes());
            o[12] = (m.area_radius / 10).min(255) as u8;
            o[13..15].copy_from_slice(&alt_enc(m.area_ceiling).to_le_bytes());
            o[15..17].copy_from_slice(&alt_enc(m.area_floor).to_le_bytes());
            o[17] = (m.category & 15) << 4 | (m.ua_class & 15);
            o[18..20].copy_from_slice(&alt_enc(m.op_alt).to_le_bytes());
            o[20..24].copy_from_slice(&m.sys_time.to_le_bytes());
        }
        OPERATOR_ID => {
            o[1] = m.op_id_type;
            put_text(&mut o[2..22], &m.text);
        }
        _ => {}
    }
    o
}

pub fn encode_pack(msgs: &[Message]) -> Vec<u8> {
    let mut v = vec![PACK << 4 | 2, MSG_SIZE as u8, msgs.len() as u8];
    for m in msgs {
        v.extend_from_slice(&encode_message(m));
    }
    v
}

/// The AD structures of an advertising packet: the counter and messages of the Open Drone ID service data.
pub fn from_ble_adv_data(ad: &[u8], out: &mut Vec<Message>) -> Option<u8> {
    let mut counter = None;
    let mut i = 0;
    while i + 1 < ad.len() {
        let len = ad[i] as usize;
        if len == 0 || i + 1 + len > ad.len() {
            break;
        }
        let d = &ad[i + 1..i + 1 + len];
        if d[0] == 0x16
            && len >= 5 + MSG_SIZE
            && get16(&d[1..]) == BLE_UUID
            && d[3] == APP_CODE
            && decode_block(&d[5..], out).is_some_and(|n| n > 0)
        {
            counter = Some(d[4]);
        }
        i += 1 + len;
    }
    counter
}

/// A beacon or probe response (without FCS): the counter and messages of the Open Drone ID vendor element.
pub fn from_beacon(f: &[u8], out: &mut Vec<Message>) -> Option<u8> {
    if f.len() < 36 {
        return None;
    }
    let (typ, sub) = ((f[0] >> 2) & 3, f[0] >> 4);
    if typ != 0 || (sub != 8 && sub != 5) {
        return None;
    }
    let mut counter = None;
    let mut i = 36;
    while i + 2 <= f.len() {
        let (id, len) = (f[i], f[i + 1] as usize);
        if i + 2 + len > f.len() {
            break;
        }
        let d = &f[i + 2..i + 2 + len];
        if id == 221
            && len >= 8
            && d[..3] == OUI
            && d[3] == APP_CODE
            && decode_block(&d[5..], out).is_some_and(|n| n > 0)
        {
            counter = Some(d[4]);
        }
        i += 2 + len;
    }
    counter
}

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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trips() {
        let l = Message {
            typ: LOCATION,
            status: 2,
            pos_valid: true,
            lat: 54.6872,
            lon: 25.2797,
            alt_baro: 230.5,
            alt_geo: 245.0,
            height: 120.0,
            speed: 8.5,
            vspeed: Some(1.5),
            direction: 270.0,
            horiz_acc: 10,
            timestamp: 12345,
            ..Message::default()
        };
        assert_eq!(decode_message(&encode_message(&l)).unwrap(), l);
        let fast = Message {
            speed: 70.0,
            direction: 90.0,
            vspeed: None,
            ..l.clone()
        };
        let d = decode_message(&encode_message(&fast)).unwrap();
        assert!((d.speed - 70.0).abs() < 0.4 && d.direction == 90.0 && d.vspeed.is_none());
        let b = Message {
            typ: BASIC_ID,
            id_type: 1,
            ua_type: 2,
            id: "1581F5FKD229400B".into(),
            ..Message::default()
        };
        assert_eq!(decode_message(&encode_message(&b)).unwrap(), b);
        let s = Message {
            typ: SYSTEM,
            op_loc_type: 1,
            class_type: 1,
            op_valid: true,
            op_lat: -33.5,
            op_lon: 151.25,
            op_alt: 126.0,
            category: 1,
            ua_class: 2,
            sys_time: 245000000,
            ..Message::default()
        };
        assert_eq!(decode_message(&encode_message(&s)).unwrap(), s);
        let mut out = Vec::new();
        assert_eq!(
            decode_block(&encode_pack(&[b.clone(), s.clone(), l.clone()]), &mut out),
            Some(3)
        );
        assert_eq!(out, vec![b.clone(), s, l]);
        let mut out = Vec::new();
        assert_eq!(
            from_ble_adv_data(&ble_service_data(7, &b), &mut out),
            Some(7)
        );
        assert_eq!(out, vec![b]);
        assert!(decode_block(&[0xF2, 25, 200], &mut out).is_none());
    }
}
