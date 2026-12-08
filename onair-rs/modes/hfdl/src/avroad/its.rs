// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! 802.11p / ITS-G5 safety messages on 10 MHz channels at 5.9 GHz: J2735 BSM (WSMP, checked against the published example of
//! the Kitt project) and ETSI CAM, and beyond CAM: SPATEM, MAPEM (SAE J2735 / ETSI TS 103 301), IVIM (ISO 19321), CPM
//! (TS 103 324) and VAM (TS 103 300-3). UPER, read field by field from the ASN.1; only the leading, fixed-layout part of each
//! message is decoded. A signed message carries its payload in the clear; an encrypted one does not match and shows its
//! header only. Signatures are never checked. Receive only.

use super::ofdm80211::OfdmRx;
use super::{Dec, Facts, Motion, Sink};
use onair_core::Complex32;

struct Uper<'a> {
    p: &'a [u8],
    pos: usize,
    bad: bool,
}

impl<'a> Uper<'a> {
    fn new(p: &'a [u8]) -> Self {
        Uper {
            p,
            pos: 0,
            bad: false,
        }
    }
    fn get(&mut self, k: u32) -> u64 {
        let mut v = 0u64;
        for _ in 0..k {
            if self.pos >= self.p.len() * 8 {
                self.bad = true;
                return 0;
            }
            v = (v << 1) | ((self.p[self.pos / 8] >> (7 - self.pos % 8)) & 1) as u64;
            self.pos += 1;
        }
        v
    }
    fn b(&mut self) -> bool {
        self.get(1) != 0
    }
    fn skip(&mut self, k: u32) {
        if self.pos + k as usize > self.p.len() * 8 {
            self.bad = true;
            self.pos = self.p.len() * 8;
        } else {
            self.pos += k as usize;
        }
    }
    fn have(&self, k: usize) -> bool {
        self.pos + k <= self.p.len() * 8
    }
}

/// ITS station type names.
pub fn station_type_name(t: i32) -> &'static str {
    const K: [&str; 16] = [
        "unknown",
        "pedestrian",
        "cyclist",
        "moped",
        "motorcycle",
        "car",
        "bus",
        "light truck",
        "heavy truck",
        "trailer",
        "special vehicle",
        "tram",
        "",
        "",
        "",
        "roadside unit",
    ];
    if (0..16).contains(&t) && !K[t as usize].is_empty() {
        K[t as usize]
    } else {
        "other"
    }
}

/// DescriptiveName, IA5String (1..63).
fn desc_name(u: &mut Uper) {
    let l = u.get(6) as u32 + 1;
    u.skip(7 * l);
}

fn spat(u: &mut Uper) -> String {
    const PH: [&str; 10] = [
        "unavailable",
        "dark",
        "stop then proceed",
        "stop",
        "pre-movement",
        "permissive",
        "protected",
        "permissive clearance",
        "protected clearance",
        "caution",
    ];
    if u.b() {
        return String::new(); // SPAT extension: layout unknown
    }
    let has_ts = u.b();
    let has_name = u.b();
    u.skip(1);
    if has_ts {
        u.skip(20);
    }
    if has_name {
        desc_name(u);
    }
    let count = u.get(5) + 1;
    if u.b() {
        return String::new();
    }
    let (o_name, o_moy, o_ts, o_lanes) = (u.b(), u.b(), u.b(), u.b());
    u.skip(2);
    if o_name {
        desc_name(u);
    }
    if u.b() {
        u.skip(16);
    }
    let id = u.get(16);
    u.skip(7);
    u.skip(16);
    if o_moy {
        u.skip(20);
    }
    if o_ts {
        u.skip(16);
    }
    if o_lanes {
        let l = u.get(4) as u32 + 1;
        u.skip(8 * l);
    }
    let groups = u.get(8) + 1;
    if u.bad {
        return String::new();
    }
    let mut s = format!("intersection {id}, {groups} groups");
    if count > 1 {
        s += &format!(" (+{} more)", count - 1);
    }
    for _ in 0..groups.min(3) {
        if u.b() {
            break;
        }
        let (on, om, or) = (u.b(), u.b(), u.b());
        if on {
            desc_name(u);
        }
        let sg = u.get(8);
        let ev = u.get(4) + 1;
        if u.b() {
            break;
        }
        let (o_timing, o_speeds, o_reg) = (u.b(), u.b(), u.b());
        let st = u.get(4) as usize;
        if u.bad || st > 9 {
            break;
        }
        s += &format!("; sg{sg} {}", PH[st]);
        if !o_timing {
            if o_speeds || o_reg || om || or {
                break;
            }
            continue;
        }
        let (o_start, o_max, o_likely, o_conf, o_next) = (u.b(), u.b(), u.b(), u.b(), u.b());
        if o_start {
            u.skip(16);
        }
        let mn = u.get(16);
        let mx = if o_max { u.get(16) } else { 36001 };
        if u.bad {
            break;
        }
        s += &format!(" min {:.1}s", (mn % 36001) as f64 * 0.1);
        if mx != 36001 {
            s += &format!(" max {:.1}s", (mx % 36001) as f64 * 0.1);
        }
        if o_likely {
            u.skip(16);
        }
        if o_conf {
            u.skip(4);
        }
        if o_next {
            u.skip(16);
        }
        if o_speeds || o_reg || om || or || ev > 1 {
            break; // the rest of this group is not decoded
        }
    }
    s
}

fn map_data(u: &mut Uper, o: &mut ItsMsg) -> String {
    if u.b() {
        return String::new();
    }
    let (o_ts, o_lt, o_li, o_inter) = (u.b(), u.b(), u.b(), u.b());
    u.skip(4);
    if o_ts {
        u.skip(20);
    }
    u.skip(7);
    if o_lt {
        u.skip(3);
    }
    if o_li {
        u.skip(7);
    }
    if !o_inter {
        return "no intersections".into();
    }
    let count = u.get(5) + 1;
    if u.b() {
        return String::new();
    }
    let (o_name, o_width, o_limits) = (u.b(), u.b(), u.b());
    u.skip(2);
    if o_name {
        desc_name(u);
    }
    if u.b() {
        u.skip(16);
    }
    let id = u.get(16);
    u.skip(7);
    if u.b() {
        return String::new();
    }
    let (o_elev, o_pos_reg) = (u.b(), u.b());
    let la = u.get(31) as i64 - 900000000;
    let lo = u.get(32) as i64 - 1799999999;
    if o_elev {
        u.skip(16);
    }
    if u.bad {
        return String::new();
    }
    o.lat = la as f64 * 1e-7;
    o.lon = lo as f64 * 1e-7;
    o.has_pos = la != 900000001 && lo != 1800000001;
    let mut s = format!("intersection {id}");
    if count > 1 {
        s += &format!(" (+{} more)", count - 1);
    }
    if o_pos_reg {
        return s;
    }
    if o_width {
        u.skip(15);
    }
    if o_limits {
        let l = u.get(4) as u32 + 1;
        u.skip(17 * l);
    }
    let lanes = u.get(8) + 1;
    if !u.bad {
        s += &format!(", {lanes} lanes");
    }
    s
}

fn ivi(u: &mut Uper) -> String {
    const KIND: [&str; 5] = [
        "general",
        "vehicle info",
        "road config",
        "traffic sign",
        "layout",
    ];
    const ST: [&str; 4] = ["new", "update", "cancel", "negation"];
    if u.b() {
        return String::new();
    }
    let o_cont = u.b();
    if u.b() {
        return String::new();
    }
    let (o_ts, o_from, o_to, o_conn) = (u.b(), u.b(), u.b(), u.b());
    let prov = u.get(18);
    let num = u.get(15);
    if o_ts {
        u.skip(42);
    }
    if o_from {
        u.skip(42);
    }
    if o_to {
        u.skip(42);
    }
    if o_conn {
        u.skip(3);
    }
    let status = u.get(2) as usize;
    if u.bad {
        return String::new();
    }
    let mut s = format!("IVI {num} {}, provider {}", ST[status], prov & 0xFF);
    if o_cont {
        let n = u.get(3) + 1;
        s += &format!(", {n} container{}", if n > 1 { "s" } else { "" });
        if !u.b() {
            let k = u.get(3) as usize;
            if !u.bad && k < 5 {
                s += &format!(", first {}", KIND[k]);
            }
        }
    }
    s
}

fn cpm_vam(u: &mut Uper, kind: u64, o: &mut ItsMsg) -> String {
    u.skip(16);
    let present;
    if kind == 14 {
        if u.b() {
            return String::new();
        }
        let (st, se, po, fs) = (u.b(), u.b(), u.b(), u.b());
        if u.b() {
            return String::new();
        }
        u.skip(2);
        present = [
            (st, " station"),
            (se, " sensors"),
            (po, " objects"),
            (fs, " free-space"),
        ]
        .iter()
        .filter(|x| x.0)
        .map(|x| x.1)
        .collect::<String>();
    } else {
        if u.b() {
            return String::new();
        }
        let (lo, cl, co, mo) = (u.b(), u.b(), u.b(), u.b());
        if u.b() {
            return String::new();
        }
        present = [
            (lo, " low-freq"),
            (cl, " cluster"),
            (co, " cluster-op"),
            (mo, " prediction"),
        ]
        .iter()
        .filter(|x| x.0)
        .map(|x| x.1)
        .collect::<String>();
    }
    let st = u.get(8) as i32;
    let la = u.get(31) as i64 - 900000000;
    let lo = u.get(32) as i64 - 1800000000;
    if u.bad {
        return String::new();
    }
    o.lat = la as f64 * 1e-7;
    o.lon = lo as f64 * 1e-7;
    o.has_pos = la != 900000001 && lo != 1800000001;
    let mut s = format!("station type {}", station_type_name(st));
    if !present.is_empty() {
        s += &format!("; has{present}");
    }
    s
}

/// A C-ITS message beyond CAM.
#[derive(Clone, Debug, Default)]
pub struct ItsMsg {
    pub kind: &'static str,
    pub text: String,
    pub station: u32,
    pub pos: bool,
    pub has_pos: bool,
    pub header_only: bool,
    pub lat: f64,
    pub lon: f64,
}

/// `p` at the ItsPduHeader: SPATEM, MAPEM, IVIM, CPM or VAM; `None` for any other message id.
pub fn its_message_parse(p: &[u8]) -> Option<ItsMsg> {
    if p.len() < 6 {
        return None;
    }
    let mut u = Uper::new(p);
    let proto = u.get(8);
    let msg = u.get(8);
    let station = u.get(32) as u32;
    if !(1..=3).contains(&proto) {
        return None;
    }
    let kind = match msg {
        4 => "SPATEM",
        5 => "MAPEM",
        6 => "IVIM",
        14 => "CPM",
        16 => "VAM",
        _ => return None,
    };
    let mut o = ItsMsg {
        kind,
        station,
        ..ItsMsg::default()
    };
    let s = match msg {
        4 => spat(&mut u),
        5 => map_data(&mut u, &mut o),
        6 => ivi(&mut u),
        _ => cpm_vam(&mut u, msg, &mut o),
    };
    if s.is_empty() || u.bad {
        o.header_only = true;
        o.has_pos = false;
        o.text = "header only (payload not readable)".into();
    } else {
        o.text = s;
    }
    Some(o)
}

/// A J2735 BSM core.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Bsm {
    pub msg_cnt: u32,
    pub id: u32,
    pub lat: i32,
    pub lon: i32,
    pub elev: i32,
    pub speed: u32,
    pub heading: u32,
}

/// `p` at the start of the MessageFrame (messageId 20, UPER).
pub fn bsm_parse(p: &[u8]) -> Option<Bsm> {
    let n = p.len();
    if n < 40 || p[0] != 0x00 || p[1] != 0x14 {
        return None;
    }
    let mut len = p[2] as usize;
    let mut at = 3;
    if len & 0x80 != 0 {
        if len & 0x40 == 0 {
            len = ((len & 0x3F) << 8) | p[3] as usize;
            at = 4;
        } else {
            return None;
        }
    }
    if len < 30 || at + len > n {
        return None;
    }
    let mut b = Uper::new(&p[at..at + len]);
    b.get(3);
    if !b.have(7 + 32 + 16 + 31 + 32 + 16 + 32 + 3 + 13 + 16) {
        return None;
    }
    let msg_cnt = b.get(7) as u32;
    let id = b.get(32) as u32;
    b.get(16);
    let lat = (b.get(31) as i64 - 900000000) as i32;
    let lon = (b.get(32) as i64 - 1799999999) as i32;
    let elev = b.get(16) as i32 - 4096;
    b.get(32);
    b.get(3);
    let speed = b.get(13) as u32;
    let heading = b.get(15) as u32; // the published example fixes this at 15 bits
    Some(Bsm {
        msg_cnt,
        id,
        lat,
        lon,
        elev,
        speed,
        heading,
    })
}

/// An ETSI CAM.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Cam {
    pub station: u32,
    pub protocol: u32,
    pub station_type: i32,
    pub lat: i32,
    pub lon: i32,
}

/// `p` at the ItsPduHeader.
pub fn cam_parse(p: &[u8]) -> Option<Cam> {
    if p.len() < 28 {
        return None;
    }
    let mut b = Uper::new(p);
    let protocol = b.get(8) as u32;
    let msg = b.get(8);
    let station = b.get(32) as u32;
    if msg != 2 || !(1..=3).contains(&protocol) {
        return None;
    }
    b.get(16);
    b.get(3);
    b.get(1);
    let station_type = b.get(8) as i32;
    let lat = (b.get(31) as i64 - 900000000) as i32;
    let lon = (b.get(32) as i64 - 1800000000) as i32;
    Some(Cam {
        station,
        protocol,
        station_type,
        lat,
        lon,
    })
}

/// What a frame carried.
#[derive(Clone, Debug, Default)]
pub struct ItsFrame {
    pub kind: String,
    pub id: String,
    pub text: String,
    pub pos: Option<(f64, f64)>,
    pub motion: Motion,
}

/// An 802.11 data frame (MPDU without FCS); `None` when it is not WSMP or GeoNetworking.
pub fn its_frame(m: &[u8]) -> Option<ItsFrame> {
    let n = m.len();
    if n < 28 || (m[0] & 0x0C) != 0x08 {
        return None;
    }
    let h = 24 + if m[0] & 0x80 != 0 { 2 } else { 0 };
    if n < h + 8 || m[h] != 0xAA || m[h + 1] != 0xAA {
        return None;
    }
    let eth = ((m[h + 6] as u16) << 8) | m[h + 7] as u16;
    let q = &m[h + 8..];
    let l = q.len();
    let mut f = ItsFrame::default();
    if eth == 0x88DC {
        for i in 0..(l + 1).saturating_sub(40) {
            if q[i] == 0x00
                && q[i + 1] == 0x14
                && let Some(b) = bsm_parse(&q[i..])
            {
                f.kind = "BSM".into();
                f.id = format!("{:08X}", b.id);
                f.motion.speed_ms = if b.speed >= 8191 {
                    None
                } else {
                    Some(b.speed as f32 * 0.02)
                };
                f.motion.heading_deg = if b.heading >= 28801 {
                    None
                } else {
                    Some(b.heading as f32 * 0.0125)
                };
                if b.lat != 900000001 && b.lon != 1800000001 {
                    f.pos = Some((b.lat as f64 * 1e-7, b.lon as f64 * 1e-7));
                }
                f.text = format!(
                    "message {}, elevation {:.1} m, speed {:.1} m/s, heading {:.1}",
                    b.msg_cnt,
                    b.elev as f64 * 0.1,
                    b.speed as f64 * 0.02,
                    b.heading as f64 * 0.0125
                );
                return Some(f);
            }
        }
        f.kind = "WSMP".into();
        f.id = "-".into();
        f.text = format!("{l} bytes, no BSM found");
        return Some(f);
    }
    if eth == 0x8947 {
        for i in 0..(l + 1).saturating_sub(14) {
            if q[i] != 0x07 {
                continue;
            }
            if i + 34 <= l
                && q[i + 1] == 0xD1
                && let Some(c) = cam_parse(&q[i + 4..])
            {
                f.kind = "CAM".into();
                f.id = c.station.to_string();
                f.motion.station_type = Some(c.station_type);
                if c.lat != 900000001 {
                    f.pos = Some((c.lat as f64 * 1e-7, c.lon as f64 * 1e-7));
                }
                f.text = format!("station type {}", station_type_name(c.station_type));
                return Some(f);
            }
            if (0xD3..=0xE4).contains(&q[i + 1])
                && let Some(im) = its_message_parse(&q[i + 4..])
            {
                f.kind = im.kind.into();
                f.id = im.station.to_string();
                if im.has_pos {
                    f.pos = Some((im.lat, im.lon));
                }
                f.text = im.text;
                return Some(f);
            }
            if q[i + 1] == 0xD2 {
                f.kind = "DENM".into();
                f.id = "-".into();
                f.text = "hazard warning (counted, not decoded)".into();
                return Some(f);
            }
        }
        f.kind = "GeoNetworking".into();
        f.id = "-".into();
        f.text = format!("{l} bytes, no CAM found");
        return Some(f);
    }
    None
}

/// The 802.11p receiver at 10 Msps.
pub struct Its {
    rx: OfdmRx,
    frames: u64,
    msgs: u64,
}

impl Its {
    pub fn new(fs: f64) -> Its {
        let mut rx = OfdmRx::new(fs);
        rx.allow_qpsk = true;
        Its {
            rx,
            frames: 0,
            msgs: 0,
        }
    }
}

impl Dec for Its {
    fn feed(&mut self, x: &[Complex32], s: &mut Sink) {
        for (m, info) in self.rx.feed(x) {
            self.frames += 1;
            let Some(f) = its_frame(&m) else {
                s.energy();
                continue;
            };
            self.msgs += 1;
            s.good(info.snr_db, info.cfo_hz);
            s.row_motion(&f.kind, &f.id, &f.text, info.rssi_db, f.pos, f.motion);
        }
    }
    fn reset(&mut self) {
        self.rx.reset();
    }
    fn fill(&self, t: &mut Facts) {
        t.headline = if self.frames > 0 {
            format!("{} safety messages", self.msgs)
        } else {
            "listening on the 10 MHz ITS channel".into()
        };
        let s = &self.rx.st;
        t.fact(
            "frames",
            format!("{} with a good checksum, {} bad", s.frames_ok, s.frames_bad),
        );
        t.fact(
            "note",
            "J2735 layout checked against a published example; CAM against the public ETSI ASN.1",
        );
    }
}

// ---------------------------------------------------------------- test signal

/// The published J2735 BSM example (Kitt project).
pub const BSM_EXAMPLE: &str =
    "0014251200000A252F24E6D03FEF9CCC88740D5F7FFFFFFFF098D5F0FDFA1FA1007FFF00004B1090";

pub fn unhex(s: &str) -> Vec<u8> {
    (0..s.len() / 2)
        .filter_map(|i| u8::from_str_radix(&s[2 * i..2 * i + 2], 16).ok())
        .collect()
}

/// An 802.11 QoS data frame with LLC / SNAP and `eth`.
pub fn data_frame(eth: u16, body: &[u8]) -> Vec<u8> {
    let mut f = vec![0u8; 26];
    f[0] = 0x88;
    for i in 0..6 {
        f[4 + i] = 0xFF;
        f[10 + i] = 0x10 + i as u8;
        f[16 + i] = 0xFF;
    }
    f.extend([0xAA, 0xAA, 0x03, 0, 0, 0, (eth >> 8) as u8, eth as u8]);
    f.extend_from_slice(body);
    f
}

/// A CAM with its BTP header.
pub fn cam_bytes(station: u32, lat: f64, lon: f64) -> Vec<u8> {
    let mut v = vec![0x07, 0xD1, 0, 0, 2, 2];
    v.extend(station.to_be_bytes());
    v.extend([0x12, 0x34]);
    let la = (lat * 1e7 + 900000000.0).round() as u64;
    let lo = (lon * 1e7 + 1800000000.0).round() as u64;
    let mut bits = Vec::new();
    let mut put = |x: u64, n: u32| (0..n).rev().for_each(|i| bits.push(((x >> i) & 1) as u8));
    put(0, 3);
    put(0, 1);
    put(5, 8);
    put(la, 31);
    put(lo, 32);
    put(0, 200);
    v.extend(
        bits.chunks_exact(8)
            .map(|c| c.iter().fold(0u8, |a, &b| (a << 1) | b)),
    );
    v
}

/// The BSM and CAM test frames (MPDUs without FCS).
pub fn test_frames() -> Vec<Vec<u8>> {
    let real = unhex(BSM_EXAMPLE);
    let mut wsm = vec![0x03, 0x00, 0x20, 0x00, real.len() as u8];
    wsm.extend(&real);
    let mut g = vec![0x11u8; 40];
    g.extend(cam_bytes(0xCAFE01, 54.68, 25.28));
    vec![data_frame(0x88DC, &wsm), data_frame(0x8947, &g)]
}

/// The frames as 802.11p PPDUs at 10 Msps, with gaps.
pub fn its_scene(fs: f64, mpdus: &[Vec<u8>], qpsk: bool) -> Vec<Complex32> {
    use super::ofdm80211::{crc32, tx_ppdu};
    let mut x = vec![Complex32::default(); (fs * 0.001) as usize];
    for m in mpdus {
        let mut f = m.clone();
        f.extend(crc32(m).to_le_bytes());
        x.extend(tx_ppdu(&f, 0x5D, qpsk));
        x.resize(x.len() + (fs * 0.0008) as usize, Complex32::default());
    }
    x
}
