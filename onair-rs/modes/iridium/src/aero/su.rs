// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Inmarsat Aero signal-unit layer (port of aero_su.cpp and aero_acars.cpp): the information bytes of one P-channel block ->
//! 12-byte SUs -> logons, system table and ACARS messages (ISU + SSUs, ARINC 618 block inside), and the builders of the test signal.
//! Field positions follow JAERO (aerol.cpp / aerol.h).

use super::phy::{crc16, su_crc_ok};
use crate::util::hex;
use std::collections::VecDeque;

pub const FILL: u8 = 0x01;
pub const SYS_GES_CHAN: u8 = 0x05;
pub const SYS_SAT: u8 = 0x0C;
pub const LOGON_CONFIRM: u8 = 0x11;
pub const LOGOFF_REQ: u8 = 0x12;
pub const PR_CONTROL: u8 = 0x40;
pub const USER_ISU: u8 = 0x71;

pub fn type_name(t: u8) -> &'static str {
    match t {
        0x00 => "Reserved 0",
        0x01 => "Fill-in",
        0x05 => "System table: GES channels",
        0x07 => "System table: GES beam support",
        0x0A => "System table: index",
        0x0C => "System table: satellite",
        0x10 => "Log-on request",
        0x11 => "Log-on confirm",
        0x12 => "Log-off request",
        0x13 => "Log-on reject",
        0x14 => "Log-on interrogation",
        0x15 => "Log-on/off acknowledge",
        0x16 => "Log-on prompt",
        0x17 => "Data channel reassignment",
        0x18 | 0x19 | 0x26 => "Reserved",
        0x21 => "Call announcement",
        0x28 => "EIRP table",
        0x30 => "Call progress",
        0x31 => "C channel assignment (distress)",
        0x32 => "C channel assignment (flight safety)",
        0x33 => "C channel assignment (other safety)",
        0x34 => "C channel assignment (non-safety)",
        0x40 => "P/R channel control",
        0x41 => "T channel control",
        0x51 => "T channel assignment",
        0x61 => "Request for acknowledgement",
        0x62 => "Acknowledgement",
        0x71 => "User data ISU",
        0x74 => "User data 3-octet LSDU",
        0x76 => "User data 4-octet LSDU",
        t if t & 0xC0 == 0xC0 => "User data SSU",
        _ => "Unknown",
    }
}

/// types whose octets 1..3 are the AES id and octet 4 the GES id
fn has_aes_ges(t: u8) -> bool {
    matches!(t, 0x10..=0x17 | 0x21 | 0x30..=0x34 | 0x71)
}

#[derive(Clone, Debug, PartialEq)]
pub struct Su {
    pub bytes: [u8; 12],
    pub crc_ok: bool,
}

impl Su {
    pub fn kind(&self) -> u8 {
        self.bytes[0]
    }
    pub fn aes_id(&self) -> u32 {
        if has_aes_ges(self.kind()) {
            u32::from_be_bytes([0, self.bytes[1], self.bytes[2], self.bytes[3]])
        } else {
            0
        }
    }
    pub fn ges_id(&self) -> i32 {
        match self.kind() {
            t if has_aes_ges(t) => self.bytes[4] as i32,
            SYS_GES_CHAN => self.bytes[3] as i32,
            PR_CONTROL => self.bytes[4] as i32,
            _ => -1,
        }
    }
    pub fn name(&self) -> &'static str {
        if self.crc_ok {
            type_name(self.kind())
        } else {
            "Bad CRC"
        }
    }
    fn new(kind: u8) -> Su {
        let mut bytes = [0u8; 12];
        bytes[0] = kind;
        Su {
            bytes,
            crc_ok: false,
        }
    }
    fn finish(mut self) -> Su {
        let c = crc16(&self.bytes[..10]).to_le_bytes();
        self.bytes[10] = c[0];
        self.bytes[11] = c[1];
        self.crc_ok = true;
        self
    }
    fn put_aes_ges(&mut self, aes: u32, ges: i32) {
        self.bytes[1] = (aes >> 16) as u8;
        self.bytes[2] = (aes >> 8) as u8;
        self.bytes[3] = aes as u8;
        self.bytes[4] = ges.max(0) as u8;
    }
}

pub fn block_bytes(bit_rate: u32) -> usize {
    match bit_rate {
        600 => 24,
        1200 => 36,
        10500 => 312,
        _ => 0,
    }
}

pub fn split_sus(block: &[u8]) -> Vec<Su> {
    block
        .chunks_exact(12)
        .map(|c| {
            let mut bytes = [0u8; 12];
            bytes.copy_from_slice(c);
            Su {
                crc_ok: su_crc_ok(&bytes),
                bytes,
            }
        })
        .collect()
}

fn chan_to_mhz(ch: i32) -> f64 {
    ch as f64 * 0.0025 + 1510.0
}
fn mhz_to_chan(f: f64) -> i32 {
    ((f - 1510.0) / 0.0025).round() as i32
}
fn bit_rate_of_code(c: u8) -> u32 {
    match c {
        0 => 600,
        1 => 1200,
        2 => 2400,
        3 => 4800,
        4 => 6000,
        5 => 5250,
        6 => 10500,
        7 => 8400,
        9 => 21000,
        _ => 0,
    }
}
fn code_of_bit_rate(r: u32) -> u8 {
    match r {
        600 => 0,
        1200 => 1,
        2400 => 2,
        4800 => 3,
        6000 => 4,
        5250 => 5,
        10500 => 6,
        8400 => 7,
        21000 => 9,
        _ => 15,
    }
}

/// System information (P channel system table SUs).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SysInfo {
    /// 0 none, 1 GES channels (0x05), 2 satellite id (0x0C), 3 P/R channel control (0x40)
    pub kind: u8,
    pub ges_id: i32,
    pub seq: u8,
    pub lsu: u8,
    pub sat_id: i32,
    pub lon_deg: f64,
    pub bit_rate: u32,
    pub freq_mhz: [f64; 3],
    pub spot_beam: bool,
    pub names: &'static str,
}

pub fn parse_system_su(su: &Su) -> SysInfo {
    let mut r = SysInfo {
        ges_id: -1,
        sat_id: -1,
        ..Default::default()
    };
    if !su.crc_ok {
        return r;
    }
    let b = &su.bytes;
    let be16 = |i: usize| ((b[i] as i32) << 8) | b[i + 1] as i32;
    match su.kind() {
        SYS_GES_CHAN => {
            r.kind = 1;
            r.ges_id = b[3] as i32;
            r.seq = (b[2] >> 2) & 0x3f;
            r.lsu = b[2] & 3;
            for i in 0..3 {
                r.freq_mhz[i] = chan_to_mhz(be16(4 + 2 * i));
            }
            if r.lsu <= 1 {
                r.freq_mhz[1] += 101.5;
                r.freq_mhz[2] += 101.5;
                r.names = "Psmc Rsmc0 Rsmc1";
            } else {
                for f in r.freq_mhz.iter_mut() {
                    *f += 101.5;
                }
                r.names = if r.lsu == 2 {
                    "Rsmc2 Rsmc3 Rsmc4"
                } else {
                    "Rsmc5 Rsmc6 Rsmc7"
                };
            }
        }
        SYS_SAT => {
            r.kind = 2;
            r.seq = (b[2] >> 2) & 0x3f;
            r.sat_id = (((b[2] << 4) & 0x30) | ((b[3] >> 4) & 0x0f)) as i32;
            let lon = b[5] as f64 * 1.5;
            r.lon_deg = if lon > 180.0 { lon - 360.0 } else { lon };
            r.freq_mhz[0] = chan_to_mhz((((b[6] & 0x7f) as i32) << 8) | b[7] as i32);
            let ch2 = (((b[8] & 0x7f) as i32) << 8) | b[9] as i32;
            r.freq_mhz[1] = if ch2 != 0 { chan_to_mhz(ch2) } else { 0.0 };
            r.spot_beam = b[6] & 0x80 != 0;
        }
        PR_CONTROL => {
            r.kind = 3;
            r.ges_id = b[4] as i32;
            r.bit_rate = bit_rate_of_code((b[7] >> 4) & 0x0f);
            r.freq_mhz[0] = chan_to_mhz((((b[8] & 0x7f) as i32) << 8) | b[9] as i32);
            r.spot_beam = b[8] & 0x80 != 0;
        }
        _ => {}
    }
    r
}

// ---- builders ----

pub fn fill_su() -> Su {
    Su::new(FILL).finish()
}

pub fn logon_su(aes: u32, ges: i32, logon: bool) -> Su {
    let mut s = Su::new(if logon { LOGON_CONFIRM } else { LOGOFF_REQ });
    s.put_aes_ges(aes, ges);
    s.finish()
}

pub fn satellite_id_su(sat_id: i32, lon_east: f64, psmc1: f64, psmc2: f64, seq: u8) -> Su {
    let mut s = Su::new(SYS_SAT);
    let lon = lon_east.rem_euclid(360.0);
    s.bytes[2] = ((seq & 0x3f) << 2) | ((sat_id >> 4) & 3) as u8;
    s.bytes[3] = ((sat_id & 0x0f) << 4) as u8;
    s.bytes[5] = ((lon / 1.5).round() as i64 & 0xff) as u8;
    let c1 = mhz_to_chan(psmc1);
    s.bytes[6] = ((c1 >> 8) & 0x7f) as u8;
    s.bytes[7] = c1 as u8;
    if psmc2 > 0.0 {
        let c2 = mhz_to_chan(psmc2);
        s.bytes[8] = ((c2 >> 8) & 0x7f) as u8;
        s.bytes[9] = c2 as u8;
    }
    s.finish()
}

pub fn channel_control_su(ges: i32, bit_rate: u32, p_mhz: f64, spot: bool) -> Su {
    let mut s = Su::new(PR_CONTROL);
    s.bytes[4] = ges as u8;
    s.bytes[7] = (code_of_bit_rate(bit_rate) & 0x0f) << 4;
    let c = mhz_to_chan(p_mhz);
    s.bytes[8] = ((c >> 8) & 0x7f) as u8 | if spot { 0x80 } else { 0 };
    s.bytes[9] = c as u8;
    s.finish()
}

/// part 0..3: GES channel SU with lsu = part; 4: satellite id; 5: P/R channel control (synthetic frequencies in the real bands)
pub fn system_table_su(ges: i32, part: i32) -> Su {
    let p_mhz = 1545.0 + 0.0125 * (ges & 0x0f) as f64;
    if part == 4 {
        return satellite_id_su(ges & 0x3f, 64.5, p_mhz, 0.0, 0);
    }
    if part == 5 {
        return channel_control_su(ges, 10500, p_mhz, false);
    }
    let lsu = (part & 3) as u8;
    let seq = ((part >> 2) & 0x3f) as u8;
    let mut s = Su::new(SYS_GES_CHAN);
    s.bytes[2] = (seq << 2) | lsu;
    s.bytes[3] = ges as u8;
    let r = |f: f64| ((f - 1611.5) / 0.0025).round() as i32;
    let ch: [i32; 3] = if lsu <= 1 {
        [
            mhz_to_chan(p_mhz),
            r(1626.5 + 0.05 * lsu as f64),
            r(1627.0 + 0.05 * lsu as f64),
        ]
    } else {
        [0, 1, 2].map(|i| r(1628.0 + 0.5 * lsu as f64 + 0.05 * i as f64))
    };
    for i in 0..3 {
        s.bytes[4 + 2 * i] = (ch[i] >> 8) as u8;
        s.bytes[5 + 2 * i] = ch[i] as u8;
    }
    s.finish()
}

pub fn build_block(sus: &[Su], bit_rate: u32) -> Vec<u8> {
    let n = block_bytes(bit_rate) / 12;
    let fill = fill_su();
    let mut out = Vec::with_capacity(n * 12);
    for i in 0..n {
        out.extend_from_slice(&sus.get(i).unwrap_or(&fill).bytes);
    }
    out
}

// ---- ACARS block (ARINC 618 inside the ISU user data) ----
const SOH: u8 = 0x01;
const STX: u8 = 0x02;
const ETX: u8 = 0x03;
const ETB: u8 = 0x17;
const DEL: u8 = 0x7f;

/// CRC-16/KERMIT, the ACARS block check (from onair_acars)
pub fn acars_crc(p: &[u8]) -> u16 {
    onair_acars::crc::crc(p, 0)
}

pub fn add_odd_parity(c: u8) -> u8 {
    let c = c & 0x7f;
    if c.count_ones() & 1 == 1 { c } else { c | 0x80 }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct AcarsBlock {
    pub mode: String,
    /// as sent: 7 characters, '.' in front
    pub registration: String,
    pub tak: u8,
    pub label: String,
    pub block_id: u8,
    pub text: String,
    pub has_text: bool,
    pub more: bool,
    pub parity_ok: bool,
    pub crc_ok: bool,
}

fn printable(c: u8) -> char {
    if (0x20..0x7f).contains(&c) {
        c as char
    } else {
        '?'
    }
}

pub fn parse_acars_block(u: &[u8]) -> Option<AcarsBlock> {
    let n = u.len();
    if n < 19 || u[0] != 0xff || u[1] != 0xff || u[2] != SOH {
        return None;
    }
    let at15 = u[15];
    if at15 != STX && at15 != 0x83 && at15 != 0x97 {
        return None;
    }
    let endc = u[n - 4] & 0x7f;
    if endc != ETX && endc != ETB {
        return None;
    }
    if at15 != STX && n != 19 {
        return None;
    }
    let mut b = AcarsBlock {
        has_text: at15 == STX,
        more: endc == ETB,
        ..Default::default()
    };
    b.parity_ok = u[3..=n - 4].iter().all(|&c| onair_acars::crc::parity_ok(c));
    b.crc_ok = acars_crc(&u[3..n - 3]) == u16::from_le_bytes([u[n - 3], u[n - 2]]);
    b.mode = printable(u[3] & 0x7f).to_string();
    b.registration = u[4..11].iter().map(|&c| printable(c & 0x7f)).collect();
    b.tak = u[11] & 0x7f;
    b.label = u[12..14]
        .iter()
        .map(|&c| {
            if c & 0x7f == DEL {
                'd'
            } else {
                printable(c & 0x7f)
            }
        })
        .collect();
    b.block_id = u[14] & 0x7f;
    if b.has_text {
        for &c in &u[16..n - 4] {
            let c = c & 0x7f;
            if c == DEL {
                b.text.push_str("<DEL>");
            } else if c >= 0x20 || c == b'\r' || c == b'\n' {
                b.text.push(c as char);
            } else {
                b.text.push('?');
            }
        }
    }
    Some(b)
}

pub fn build_acars_block(b: &AcarsBlock) -> Vec<u8> {
    let mut u = vec![0xff, 0xff, SOH];
    let start = u.len();
    u.push(add_odd_parity(*b.mode.as_bytes().first().unwrap_or(&b'2')));
    let mut reg: Vec<u8> = b.registration.bytes().take(7).collect();
    while reg.len() < 7 {
        reg.insert(0, b'.');
    }
    u.extend(reg.iter().map(|&c| add_odd_parity(c)));
    u.push(add_odd_parity(if b.tak == 0 { 0x15 } else { b.tak }));
    let mut lab: Vec<u8> = b.label.bytes().take(2).collect();
    lab.resize(2, b' ');
    u.push(add_odd_parity(lab[0]));
    u.push(add_odd_parity(if lab == b"_d" { DEL } else { lab[1] }));
    u.push(add_odd_parity(if b.block_id != 0 {
        b.block_id
    } else {
        b'0'
    }));
    if b.has_text || !b.text.is_empty() {
        u.push(add_odd_parity(STX));
        u.extend(b.text.bytes().take(220).map(add_odd_parity));
    }
    u.push(add_odd_parity(if b.more { ETB } else { ETX }));
    let bcs = acars_crc(&u[start..]).to_le_bytes();
    u.extend_from_slice(&bcs);
    u.push(DEL);
    u
}

// ---- messages ----

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Acars {
    pub aes_id: u32,
    pub ges_id: i32,
    pub uplink: bool,
    pub mode: String,
    pub registration: String,
    pub label: String,
    pub block_id: String,
    pub msg_no: String,
    pub flight: String,
    pub text: String,
    pub crc_ok: bool,
    /// user data that is not an ACARS block (shown as hex)
    pub non_acars: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Logon {
    pub aes_id: u32,
    pub ges_id: i32,
    pub logon: bool,
}

fn next_block_id(b: u8) -> u8 {
    match b {
        b'0'..=b'9' => b'0' + (b - b'0' + 1) % 10,
        b'A'..=b'Z' => b'A' + (b - b'A' + 1) % 26,
        _ => b.wrapping_add(1),
    }
}

/// An ACARS message as the SUs that carry it (ISU 0x71 + SSUs), with explicit queue and reference numbers.
pub fn acars_to_sus_with(m: &Acars, qno: u8, refno: u8) -> Vec<Su> {
    let mut out = Vec::new();
    let prefix = if m.uplink { 0 } else { 10 };
    let chunk = 220 - prefix;
    let all: Vec<char> = m.text.chars().collect();
    let mut bi = m
        .block_id
        .bytes()
        .next()
        .unwrap_or(if m.uplink { b'A' } else { b'0' });
    let mut pos = 0;
    let mut block_no = 0u8;
    loop {
        let n = chunk.min(all.len() - pos);
        let mut text: String = all[pos..pos + n].iter().collect();
        if !m.uplink && block_no == 0 {
            let mut mn: String = if m.msg_no.is_empty() {
                "M01A".into()
            } else {
                m.msg_no.chars().take(4).collect()
            };
            while mn.len() < 4 {
                mn.push(' ');
            }
            let fl = format!("{:<6}", m.flight.chars().take(6).collect::<String>());
            text = mn + &fl + &text;
        }
        let blk = AcarsBlock {
            mode: if m.mode.is_empty() {
                "2".into()
            } else {
                m.mode.chars().take(1).collect()
            },
            registration: m.registration.clone(),
            tak: 0x15,
            label: if m.label.is_empty() {
                "H1".into()
            } else {
                m.label.clone()
            },
            block_id: bi,
            has_text: !text.is_empty(),
            more: pos + n < all.len(),
            text,
            ..Default::default()
        };
        let ud = build_acars_block(&blk);
        let rf = (refno + block_no) & 0x0f;
        let rest = ud.len() - 2;
        let n_ssu = rest.div_ceil(8);
        let last_n = rest - 8 * (n_ssu - 1);
        let mut head = Su::new(USER_ISU);
        head.put_aes_ges(m.aes_id, m.ges_id);
        head.bytes[5] = ((qno & 0x0f) << 4) | rf;
        head.bytes[6] = (n_ssu & 0x3f) as u8;
        head.bytes[7] = (last_n << 4) as u8;
        head.bytes[8] = ud[0];
        head.bytes[9] = ud[1];
        out.push(head.finish());
        for j in 0..n_ssu {
            let mut s = Su::new(0xC0 | (n_ssu - 1 - j) as u8);
            s.bytes[1] = ((qno & 0x0f) << 4) | rf;
            let take = if j + 1 == n_ssu { last_n } else { 8 };
            s.bytes[2..2 + take].copy_from_slice(&ud[2 + 8 * j..2 + 8 * j + take]);
            out.push(s.finish());
        }
        pos += n;
        bi = next_block_id(bi);
        block_no += 1;
        if pos >= all.len() {
            break;
        }
    }
    out
}

/// The same with a reference number that depends on the message only.
pub fn acars_to_sus(m: &Acars) -> Vec<Su> {
    let mut h: u32 = 2_166_136_261;
    let mut mix = |c: u8| h = (h ^ c as u32).wrapping_mul(16_777_619);
    for c in [
        m.aes_id as u8,
        (m.aes_id >> 8) as u8,
        (m.aes_id >> 16) as u8,
    ] {
        mix(c);
    }
    m.label.bytes().for_each(&mut mix);
    m.text.bytes().for_each(&mut mix);
    acars_to_sus_with(m, 0, ((h >> 24) & 0x0f) as u8)
}

struct Isu {
    aes: u32,
    ges: i32,
    qno: u8,
    refno: u8,
    remaining: u8,
    last_octets: usize,
    data: Vec<u8>,
    t: f64,
}

struct Frag {
    msg: Acars,
    tak: u8,
    last_bi: u8,
    t: f64,
}

/// Reassembles ACARS messages from the user-data SUs (bounded: 16 open ISUs and 16 open multi-block messages).
#[derive(Default)]
pub struct SuDecoder {
    isus: VecDeque<Isu>,
    frags: VecDeque<Frag>,
}

fn strip_dots(r: &str) -> String {
    r.trim_start_matches('.').trim_end_matches(' ').to_string()
}

impl SuDecoder {
    pub fn reset(&mut self) {
        self.isus.clear();
        self.frags.clear();
    }

    pub fn feed(&mut self, su: &Su, t: f64, acars: &mut Vec<Acars>, logons: &mut Vec<Logon>) {
        if !su.crc_ok {
            return;
        }
        self.isus.retain(|i| t - i.t <= 60.0);
        self.frags.retain(|f| t - f.t <= 120.0);
        let kind = su.kind();
        if kind == LOGON_CONFIRM || kind == LOGOFF_REQ {
            logons.push(Logon {
                aes_id: su.aes_id(),
                ges_id: su.ges_id(),
                logon: kind == LOGON_CONFIRM,
            });
            return;
        }
        if kind == USER_ISU {
            let b = &su.bytes;
            let i = Isu {
                aes: su.aes_id(),
                ges: su.ges_id(),
                qno: (b[5] >> 4) & 0x0f,
                refno: b[5] & 0x0f,
                remaining: b[6] & 0x3f,
                last_octets: ((b[7] >> 4) & 0x0f) as usize,
                data: b[8..10].to_vec(),
                t,
            };
            if i.last_octets > 8 || i.remaining == 0 {
                return;
            }
            if let Some(k) = self.isus.iter().position(|o| {
                o.aes == i.aes && o.ges == i.ges && o.qno == i.qno && o.refno == i.refno
            }) {
                self.isus.remove(k);
            }
            if self.isus.len() >= 16 {
                self.isus.pop_front();
            }
            self.isus.push_back(i);
            return;
        }
        if kind & 0xC0 != 0xC0 {
            return;
        }
        let seq = kind & 0x3f;
        let (qno, rf) = ((su.bytes[1] >> 4) & 0x0f, su.bytes[1] & 0x0f);
        let Some(k) = self
            .isus
            .iter()
            .rposition(|i| i.qno == qno && i.refno == rf && i.remaining as u16 == seq as u16 + 1)
        else {
            return;
        };
        let i = &mut self.isus[k];
        i.remaining -= 1;
        i.t = t;
        if i.remaining > 0 {
            i.data.extend_from_slice(&su.bytes[2..10]);
            return;
        }
        let n = i.last_octets;
        i.data.extend_from_slice(&su.bytes[2..2 + n]);
        let Some(done) = self.isus.remove(k) else {
            return;
        };
        self.complete(done, t, acars);
    }

    fn complete(&mut self, done: Isu, t: f64, acars: &mut Vec<Acars>) {
        let Some(blk) = parse_acars_block(&done.data) else {
            acars.push(Acars {
                aes_id: done.aes,
                ges_id: done.ges,
                text: hex(&done.data),
                crc_ok: true,
                non_acars: true,
                ..Default::default()
            });
            return;
        };
        let uplink = !blk.block_id.is_ascii_digit();
        let reg = strip_dots(&blk.registration);
        if let Some(k) = self.frags.iter().position(|f| {
            f.msg.aes_id == done.aes
                && f.msg.ges_id == done.ges
                && f.msg.label == blk.label
                && f.msg.mode == blk.mode
                && f.tak == blk.tak
                && f.msg.registration == reg
                && next_block_id(f.last_bi) == blk.block_id
        }) {
            let f = &mut self.frags[k];
            f.msg.text.push_str(&blk.text);
            f.msg.crc_ok = f.msg.crc_ok && blk.crc_ok && blk.parity_ok;
            f.last_bi = blk.block_id;
            f.t = t;
            if !blk.more {
                f.msg.block_id = (blk.block_id as char).to_string();
                if let Some(f) = self.frags.remove(k) {
                    acars.push(f.msg);
                }
            }
            return;
        }
        let mut m = Acars {
            aes_id: done.aes,
            ges_id: done.ges,
            uplink,
            mode: blk.mode.clone(),
            registration: reg,
            label: blk.label.clone(),
            block_id: (blk.block_id as char).to_string(),
            text: blk.text.clone(),
            crc_ok: blk.crc_ok && blk.parity_ok,
            ..Default::default()
        };
        if !uplink && blk.has_text && m.text.len() >= 10 && m.text.is_char_boundary(10) {
            m.msg_no = m.text[..4].to_string();
            m.flight = m.text[4..10].trim_end().to_string();
            m.text = m.text[10..].to_string();
        }
        if blk.more {
            if self.frags.len() >= 16 {
                self.frags.pop_front();
            }
            self.frags.push_back(Frag {
                msg: m,
                tak: blk.tak,
                last_bi: blk.block_id,
                t,
            });
            return;
        }
        acars.push(m);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn kermit_check_value() {
        assert_eq!(acars_crc(b"123456789"), 0x2189);
    }

    #[test]
    fn acars_round_trip_with_continuation() {
        let long: String = (0..300).map(|i| (b'A' + (i % 26) as u8) as char).collect();
        for (uplink, text) in [
            (true, "WX OMDB 071300Z 32012KT CAVOK"),
            (false, "#M1BPOSN25360E056480,PARAR,125000,370"),
            (true, &long[..]),
        ] {
            let m = Acars {
                aes_id: 0x896411,
                ges_id: 5,
                uplink,
                mode: "2".into(),
                registration: "A6-EUA".into(),
                label: "H1".into(),
                block_id: if uplink { "A".into() } else { "3".into() },
                flight: "EK0501".into(),
                msg_no: "M01A".into(),
                text: text.to_string(),
                crc_ok: true,
                ..Default::default()
            };
            let sus = acars_to_sus(&m);
            let mut dec = SuDecoder::default();
            let (mut a, mut l) = (Vec::new(), Vec::new());
            for s in &sus {
                let back = split_sus(&s.bytes);
                assert!(back[0].crc_ok);
                dec.feed(&back[0], 1.0, &mut a, &mut l);
            }
            assert_eq!(a.len(), 1);
            let d = &a[0];
            assert!(d.crc_ok);
            assert_eq!(d.registration, "A6-EUA");
            assert_eq!(d.text, text);
            assert_eq!(d.uplink, uplink);
            if !uplink {
                assert_eq!(d.flight, "EK0501");
            }
        }
    }

    #[test]
    fn system_and_logon() {
        let s = satellite_id_su(10, 64.5, 1545.0125, 0.0, 0);
        let i = parse_system_su(&s);
        assert_eq!((i.kind, i.sat_id), (2, 10));
        assert!((i.lon_deg - 64.5).abs() < 1e-9 && (i.freq_mhz[0] - 1545.0125).abs() < 1e-6);
        let c = parse_system_su(&channel_control_su(5, 10500, 1546.0, true));
        assert_eq!(
            (c.kind, c.bit_rate, c.ges_id, c.spot_beam),
            (3, 10500, 5, true)
        );
        let g = parse_system_su(&system_table_su(5, 2));
        assert_eq!(g.kind, 1);
        let mut dec = SuDecoder::default();
        let (mut a, mut l) = (Vec::new(), Vec::new());
        dec.feed(&logon_su(0x123456, 5, true), 0.0, &mut a, &mut l);
        assert_eq!(
            l,
            vec![Logon {
                aes_id: 0x123456,
                ges_id: 5,
                logon: true
            }]
        );
        let mut bad = logon_su(1, 1, true);
        bad.bytes[3] ^= 1;
        assert!(!split_sus(&bad.bytes)[0].crc_ok);
    }
}
