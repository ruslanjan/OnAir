// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! TETRAPOL data blocks, HDLC, TPDU and the signalling messages (a port of `tetrapol_link.cpp`, written there from the public
//! PAS 0001-3-3 v2.0.6, 0001-3-2 v2.3.9 and 0001-3-4 v1.3.0). Key references are only read to tell a clear call from an encrypted
//! one: an encrypted call is never decoded and no key is ever used.

use super::codec::{DataFrame, PAYLOAD_BITS};
use std::fmt::Write;

const BLOCK_FRAMES_MAX: usize = 16;

fn fn_of(f: &DataFrame) -> i32 {
    i32::from(f.payload[0] & 1) | (i32::from(f.payload[1] & 1) << 1)
}

/// MSB-first field of a byte string (missing bytes read as zero).
pub fn field(t: &[u8], off: usize, n: usize) -> i32 {
    let mut v = 0;
    for i in 0..n {
        let b = off + i;
        let byte = t.get(b / 8).copied().unwrap_or(0);
        v = (v << 1) | i32::from((byte >> (7 - b % 8)) & 1);
    }
    v
}

/// Gathers data frames into data blocks.
#[derive(Default)]
pub struct BlockAssembler {
    fr: Vec<DataFrame>,
    ok: Vec<bool>,
    fns: Vec<i32>,
    bad: u32,
    pub repaired: u64,
}

impl BlockAssembler {
    pub fn reset(&mut self) {
        self.fr.clear();
        self.ok.clear();
        self.fns.clear();
        self.bad = 0;
    }
    fn finish(&mut self, data_frames: usize) -> Option<Vec<u8>> {
        let n = self.fr.len();
        if self.bad > 0 {
            if n < 3 || self.bad > 1 {
                self.reset();
                return None;
            }
            if let Some(k) = (0..n).rev().find(|&i| !self.ok[i])
                && k != n - 1
            {
                for b in 2..PAYLOAD_BITS {
                    let mut v = 0;
                    for i in 0..n {
                        if i != k {
                            v ^= self.fr[i].payload[b];
                        }
                    }
                    self.fr[k].payload[b] = v;
                }
                self.repaired += 1;
            }
        }
        let mut bytes = vec![0u8; data_frames * 8];
        for i in 0..data_frames.min(n) {
            for b in 0..64 {
                if self.fr[i].payload[2 + b] & 1 == 1 {
                    bytes[i * 8 + b / 8] |= 1 << (b % 8);
                }
            }
        }
        self.reset();
        Some(bytes)
    }
    fn add(&mut self, f: &DataFrame, ok: bool, fnv: i32) {
        self.fr.push(*f);
        self.ok.push(ok);
        self.fns.push(fnv);
    }
    /// A data frame (`ok`: it passed its checks); returns a whole block when one is complete.
    pub fn push(&mut self, f: &DataFrame, ok: bool) -> Option<Vec<u8>> {
        self.push_depth(f, ok, 0)
    }
    fn push_depth(&mut self, f: &DataFrame, ok: bool, depth: u32) -> Option<Vec<u8>> {
        if self.fr.len() > BLOCK_FRAMES_MAX {
            self.reset();
        }
        let fnv = if ok { fn_of(f) } else { -1 };
        if self.fr.is_empty() {
            if !ok {
                return None;
            }
            if fnv == 0 {
                self.add(f, true, 0);
                return self.finish(1);
            }
            if fnv == 1 {
                self.add(f, true, 1);
            }
            return None;
        }
        self.add(f, ok, fnv);
        let n = self.fr.len();
        if !ok {
            self.bad += 1;
            if self.bad > 1 {
                self.reset();
            }
            return None;
        }
        let retry = |s: &mut Self| {
            if depth == 0 {
                s.push_depth(f, true, 1)
            } else {
                None
            }
        };
        if n == 2 {
            if fnv == 3 {
                return self.finish(2);
            }
            if fnv == 2 {
                return None;
            }
            self.reset();
            return if fnv == 0 || fnv == 1 {
                retry(self)
            } else {
                None
            };
        }
        if fnv == 1 {
            let prev = self.fns[n - 2];
            if n > 3 && (prev == 2 || prev == -1) {
                return self.finish(n - 1);
            }
            self.reset();
            return retry(self);
        }
        if fnv == 0 {
            self.reset();
            return retry(self);
        }
        None
    }
}

/// A data block (a multiple of 8 bytes) as data frames (with the parity frame of a block of three or more).
pub fn block_frames(bytes: &[u8], scramble: i32, asb0: u8) -> Vec<DataFrame> {
    let n = bytes.len() / 8;
    let mut out = vec![DataFrame::default(); if n >= 3 { n + 1 } else { n }];
    for i in 0..n {
        for b in 0..64 {
            out[i].payload[2 + b] = (bytes[i * 8 + b / 8] >> (b % 8)) & 1;
        }
    }
    let set = |f: &mut DataFrame, v: u8| {
        f.payload[0] = v & 1;
        f.payload[1] = (v >> 1) & 1;
    };
    if n == 1 {
        set(&mut out[0], 0);
    } else if n == 2 {
        set(&mut out[0], 1);
        set(&mut out[1], 3);
    } else if n >= 3 {
        set(&mut out[0], 1);
        set(&mut out[1], 2);
        for f in out.iter_mut().take(n - 1).skip(2) {
            set(f, 3);
        }
        set(&mut out[n - 1], 2);
        set(&mut out[n], 1);
        for b in 2..PAYLOAD_BITS {
            let v = out[..n].iter().fold(0, |v, f| v ^ f.payload[b]);
            out[n].payload[b] = v;
        }
    }
    for f in out.iter_mut() {
        f.scramble = scramble;
        f.asb[0] = asb0 & 1;
    }
    out
}

fn fcs_run(bytes: &[u8], nbits: usize, zeros: usize) -> u32 {
    let mut r = 0u32;
    for i in 0..nbits + zeros {
        let mut bit = if i < nbits {
            u32::from((bytes[i / 8] >> (i % 8)) & 1)
        } else {
            0
        };
        if i < 16 {
            bit ^= 1;
        }
        r = (r << 1) | bit;
        if r & 0x10000 != 0 {
            r ^= 0x11021;
        }
    }
    r & 0xffff
}

pub fn fcs_ok(bytes: &[u8]) -> bool {
    bytes.len() >= 3 && fcs_run(bytes, bytes.len() * 8, 0) == 0xffff
}

fn put_fcs(b: &mut [u8], n: usize) {
    let f = fcs_run(b, n * 8, 16) ^ 0xffff;
    for i in 0..16 {
        let pos = n * 8 + i;
        if (f >> (15 - i)) & 1 == 1 {
            b[pos / 8] |= 1 << (pos % 8);
        }
    }
}

pub fn append_fcs(b: &mut Vec<u8>) {
    let n = b.len();
    b.extend([0, 0]);
    put_fcs(b, n);
}

#[derive(Clone, Debug, Default)]
pub struct Hdlc {
    pub z: i32,
    pub y: i32,
    pub x: i32,
    pub cmd: u8,
    pub info: Vec<u8>,
}

pub fn parse_hdlc(b: &[u8]) -> Option<Hdlc> {
    if b.len() < 5 || !fcs_ok(b) {
        return None;
    }
    Some(Hdlc {
        z: field(b, 0, 1),
        y: field(b, 1, 3),
        x: field(b, 4, 12),
        cmd: b[2],
        info: b[3..b.len() - 2].to_vec(),
    })
}

pub fn build_hdlc(z: i32, y: i32, x: i32, cmd: u8, info: &[u8], nbytes: usize) -> Vec<u8> {
    let mut b = vec![0u8; nbytes.max(5)];
    let nbytes = b.len();
    b[0] = (((z & 1) << 7) | ((y & 7) << 4) | ((x >> 8) & 15)) as u8;
    b[1] = (x & 255) as u8;
    b[2] = cmd;
    for (i, &v) in info.iter().enumerate().take(nbytes - 5) {
        b[3 + i] = v;
    }
    put_fcs(&mut b, nbytes - 2);
    b
}

pub const CMD_UI: u8 = 0x03;
pub const CMD_UI_VCH: u8 = 0xc3;
pub const CMD_UI_CD: u8 = 0xa3;

/// The TSDU of an HDLC frame (UI, or an unsegmented connection-oriented DT / DTE).
pub fn tsdu_of(h: &Hdlc) -> Option<Vec<u8>> {
    let d = &h.info;
    let n = d.len();
    if n == 0 || h.cmd == CMD_UI_VCH || h.cmd == CMD_UI_CD {
        return None;
    }
    let ext = (d[0] >> 7) & 1 == 1;
    let seg = (d[0] >> 6) & 1 == 1;
    if (h.cmd & 0xef) == CMD_UI || (h.cmd & 0xef) == 0x07 {
        if ext || seg {
            return None;
        }
        let t = if n > 3 {
            let len = usize::from(d[1]);
            if len < 1 || len > n - 2 {
                return None;
            }
            d[2..2 + len].to_vec()
        } else {
            d[1..].to_vec()
        };
        return (!t.is_empty()).then_some(t);
    }
    if h.cmd & 1 == 0 {
        let has = (d[0] >> 5) & 1 == 1;
        let code = d[0] & 0x1f;
        if ext || seg || !has || n < 3 || (code != 0x1b && code != 0x1c) {
            return None;
        }
        let len = usize::from(d[2]);
        if len < 1 || len > n - 3 {
            return None;
        }
        return Some(d[3..3 + len].to_vec());
    }
    None
}

pub fn ui_info(tsdu: &[u8], nbytes: usize) -> Vec<u8> {
    let mut v = vec![0u8];
    if nbytes > 8 {
        v.push(tsdu.len() as u8);
    }
    v.extend_from_slice(tsdu);
    v
}

pub fn ui_block_bytes(len: usize) -> usize {
    if len <= 2 {
        return 8;
    }
    let mut n = 16;
    while n - 7 < len {
        n += 8;
    }
    n
}

pub const D_SYSTEM_INFO: u8 = 0x90;
pub const D_GROUP_ACTIVATION: u8 = 0x55;
pub const D_CALL_CONNECT: u8 = 0x34;
pub const D_CALL_START: u8 = 0x3e;
pub const D_CALL_END: u8 = 0xe2;
pub const D_NEIGHBOURING_CELL: u8 = 0x94;
const IEI_KEY_REFERENCE: u8 = 0x83;
const IEI_KEY_OF_CALL: u8 = 0x03;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SysInfo {
    pub country: i32,
    pub system_id: i32,
    pub loc_area: i32,
    pub bn_id: i32,
    pub bs_id: i32,
    pub rsw_id: i32,
    pub u_scramble: i32,
    pub channel_id: i32,
    pub disconnected: bool,
    pub mode: i32,
    pub bch: i32,
    pub cell_config: i32,
    pub cell_bn: i32,
}

impl Default for SysInfo {
    fn default() -> Self {
        SysInfo {
            country: -1,
            system_id: -1,
            loc_area: -1,
            bn_id: -1,
            bs_id: -1,
            rsw_id: -1,
            u_scramble: -1,
            channel_id: -1,
            disconnected: false,
            mode: 0,
            bch: 0,
            cell_config: -1,
            cell_bn: -1,
        }
    }
}

impl SysInfo {
    pub fn mux_type(&self) -> i32 {
        if self.cell_config < 0 {
            0
        } else {
            (self.cell_config >> 2) & 7
        }
    }
}

fn cell_id(t: &[u8], off: usize) -> (i32, i32) {
    match field(t, off, 2) {
        0 => (field(t, off + 2, 6), field(t, off + 8, 4)),
        1 => (field(t, off + 8, 4), field(t, off + 2, 6)),
        _ => (-1, -1),
    }
}

pub fn parse_sys_info(t: &[u8]) -> Option<SysInfo> {
    if t.len() < 9 || t[0] != D_SYSTEM_INFO {
        return None;
    }
    let mut s = SysInfo {
        mode: i32::from((t[1] >> 5) & 7),
        bch: i32::from((t[1] >> 4) & 1),
        ..SysInfo::default()
    };
    if s.mode == 0 {
        if t.len() < 17 {
            return None;
        }
        s.cell_config = i32::from(t[2]);
        s.cell_bn = field(&t[8..], 4, 12);
        s.country = i32::from(t[3]);
        s.system_id = i32::from(t[4]);
        s.loc_area = i32::from(t[5]);
        s.bn_id = i32::from(t[6]);
        (s.bs_id, s.rsw_id) = cell_id(&t[7..], 0);
        s.u_scramble = i32::from(t[10]);
        return Some(s);
    }
    if s.mode > 4 {
        return None;
    }
    s.disconnected = true;
    (s.bs_id, s.rsw_id) = cell_id(&t[1..], 4);
    s.bn_id = i32::from(t[3]);
    s.u_scramble = i32::from(t[4]);
    s.channel_id = field(&t[7..], 4, 12);
    Some(s)
}

pub fn build_sys_info(s: &SysInfo) -> Vec<u8> {
    let mut t = vec![0u8; 17];
    t[0] = D_SYSTEM_INFO;
    t[1] = ((s.bch & 1) << 4) as u8;
    t[2] = s.cell_config.max(0) as u8;
    t[3] = s.country as u8;
    t[4] = s.system_id as u8;
    t[5] = s.loc_area as u8;
    t[6] = s.bn_id as u8;
    t[7] = (s.bs_id & 63) as u8;
    t[8] = ((s.rsw_id & 15) << 4) as u8;
    t[10] = s.u_scramble as u8;
    t
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum CallKind {
    #[default]
    None,
    GroupActivation,
    CallConnect,
    CallStart,
    CallEnd,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CallSignal {
    pub kind: CallKind,
    pub group_id: i32,
    pub channel_id: i32,
    pub key_ref: i32,
    pub d_scramble: i32,
}

pub fn parse_call_signal(t: &[u8]) -> Option<CallSignal> {
    let mut c = CallSignal {
        kind: CallKind::None,
        group_id: -1,
        channel_id: -1,
        key_ref: -1,
        d_scramble: -1,
    };
    let len = t.len();
    match *t.first()? {
        D_GROUP_ACTIVATION => {
            if len < 9 {
                return None;
            }
            c.kind = CallKind::GroupActivation;
            c.group_id = field(&t[1..], 4, 12);
            c.channel_id = field(&t[4..], 4, 12);
            c.d_scramble = i32::from(t[7]);
            c.key_ref = i32::from(t[8]);
            Some(c)
        }
        D_CALL_CONNECT => {
            if len < 15 {
                return None;
            }
            c.kind = CallKind::CallConnect;
            c.channel_id = field(&t[2..], 4, 12);
            c.d_scramble = i32::from(t[5]);
            c.key_ref = i32::from(t[6]);
            Some(c)
        }
        D_CALL_START => {
            c.kind = CallKind::CallStart;
            let mut i = 1;
            while i < len {
                let iei = t[i];
                i += 1;
                if iei == IEI_KEY_REFERENCE {
                    c.key_ref = i32::from(*t.get(i)?);
                    i += 1;
                } else if iei == IEI_KEY_OF_CALL {
                    i += 1 + usize::from(*t.get(i)?);
                } else {
                    return (c.key_ref >= 0).then_some(c);
                }
            }
            (i == len).then_some(c)
        }
        D_CALL_END | 0x57 | 0x0c | 0x0b | 0x58 => {
            c.kind = CallKind::CallEnd;
            Some(c)
        }
        _ => None,
    }
}

/// A clear call is key type 0 (RNK) or 15 (ESC) with key index 0.
pub fn key_ref_clear(k: i32) -> bool {
    k == 0x00 || k == 0xf0
}

pub fn build_group_activation(group: i32, channel: i32, d_scramble: i32, key_ref: i32) -> Vec<u8> {
    let mut t = vec![0u8; 9];
    t[0] = D_GROUP_ACTIVATION;
    t[1] = ((group >> 8) & 15) as u8;
    t[2] = (group & 255) as u8;
    t[4] = ((channel >> 8) & 15) as u8;
    t[5] = (channel & 255) as u8;
    t[6] = d_scramble as u8;
    t[7] = d_scramble as u8;
    t[8] = key_ref as u8;
    t
}

pub fn build_call_start(key_ref: i32) -> Vec<u8> {
    let mut t = vec![D_CALL_START];
    if key_ref >= 0 {
        t.extend([IEI_KEY_REFERENCE, key_ref as u8]);
    }
    t
}

pub fn build_call_end() -> Vec<u8> {
    vec![D_CALL_END, 0]
}

pub fn codop_name(c: u8) -> Option<&'static str> {
    Some(match c {
        0x08 => "D_REJECT",
        0x09 => "D_REFUSAL",
        0x0a => "D_END",
        0x0b => "D_BACK_CCH",
        0x0c => "D_RELEASE",
        0x0f => "D_HOOK_ON_INVITATION",
        0x10 => "D_RETURN",
        0x12 => "D_CALL_WAITING",
        0x13 => "D_AUTHENTICATION",
        0x16 => "D_AUTHORISATION",
        0x18 => "D_CHANNEL_INIT",
        0x21 => "D_REGISTRATION_NAK",
        0x22 => "D_REGISTRATION_ACK",
        0x23 => "D_FORCED_REGISTRATION",
        0x25 => "D_LOCATION_ACTIVITY_ACK",
        0x31 => "D_CALL_ALERT",
        0x32 => "D_CALL_SETUP",
        0x34 => "D_CALL_CONNECT",
        0x35 => "D_CALL_SWITCH",
        0x39 => "D_TRANSFER_NAK",
        0x3e => "D_CALL_START",
        0x42 => "D_FUNCTIONAL_SHORT_DATA",
        0x45 => "D_DATA_MSG_DOWN",
        0x46 => "D_EXPLICIT_SHORT_DATA",
        0x48 => "D_DATA_END",
        0x49 => "D_DATAGRAM_NOTIFY",
        0x4a => "D_DATAGRAM",
        0x4b => "D_BROADCAST",
        0x4c => "D_DATA_SERV",
        0x4e => "D_DATA_DOWN_STATUS",
        0x53 => "D_EMERGENCY_NOTIFICATION",
        0x55 => "D_GROUP_ACTIVATION",
        0x56 => "D_ECH_ACTIVATION",
        0x57 => "D_GROUP_END",
        0x58 => "D_GROUP_IDLE",
        0x59 => "D_GROUP_REJECT",
        0x5a => "D_ECH_REJECT",
        0x5b => "D_GROUP_PAGING",
        0x5c => "D_BROADCAST_NOTIFICATION",
        0x5f => "D_EMERGENCY_ACK",
        0x60 => "D_CONNECT_DCH",
        0x62 => "D_CONNECT_CCH",
        0x63 => "D_DATA_AUTHENTICATION",
        0x64 => "D_DATA_REQUEST",
        0x65 => "D_DCH_OPEN",
        0x67 => "D_EXTENDED_STATUS",
        0x68 => "D_CCH_OPEN",
        0x69 => "D_BROADCAST_WAITING",
        0x70 => "D_ACCESS_DISABLED",
        0x71 => "D_TRAFFIC_ENABLED",
        0x72 => "D_TRAFFIC_DISABLED",
        0x76 => "D_DEVIATION_ON",
        0x77 => "D_ABILITY_MNGT",
        0x78 => "D_SERVICE_DISABLED",
        0x80 => "D_EMERGENCY_NAK",
        0x82 => "D_GROUP_OVERLOAD_ID",
        0x83 => "D_ECH_OVERLOAD_ID",
        0x84 => "D_PRIORITY_GRP_WAITING",
        0x86 => "D_OC_ACTIVATION",
        0x87 => "D_OC_REJECT",
        0x88 => "D_OC_PAGING",
        0x90 => "D_SYSTEM_INFO",
        0x92 => "D_GROUP_LIST",
        0x93 => "D_GROUP_COMPOSITION",
        0x94 => "D_NEIGHBOURING_CELL",
        0x95 => "D_ECCH_DESCRIPTION",
        0x96 => "D_ADDITIONAL_PARTICIPANTS",
        0x97 => "D_DDCH_DESCRIPTION",
        0x98 => "D_TKG_PRIO_LIST",
        0x99 => "D_GROUP_MASTER",
        0xc5 => "D_INFORMATION_DELIVERY",
        0xe0 => "D_CALL_ACTIVATION",
        0xe1 => "D_CALL_COMPOSITION",
        0xe2 => "D_CALL_END",
        0xe3 => "D_CALL_OVERLOAD_ID",
        _ => return None,
    })
}

pub fn rti_text(z: i32, y: i32, x: i32) -> String {
    format!("{}.{}.0x{:03x}", z & 1, y & 7, x & 0xfff)
}

pub fn hex(p: &[u8]) -> String {
    p.iter()
        .map(|b| format!("{b:02x}"))
        .collect::<Vec<_>>()
        .join(" ")
}

fn key_text(k: i32) -> String {
    if k < 0 {
        String::new()
    } else if key_ref_clear(k) {
        format!("key ref 0x{k:02x} (clear)")
    } else {
        format!(
            "key ref 0x{k:02x} (encrypted, key type {} index {})",
            k >> 4,
            k & 15
        )
    }
}

fn mode_text(o: u8) -> String {
    const TYPE: [&str; 4] = [
        "open channel",
        "internal group",
        "broadcast",
        "external group",
    ];
    const HOOK: [&str; 4] = ["automatic", "automatic with tone", "ring", "hook 3"];
    format!(
        "{} ({}) ",
        TYPE[usize::from((o >> 6) & 3)],
        HOOK[usize::from((o >> 4) & 3)]
    )
}

/// The variable-length address of a TSDU (RFSI digits, PABX digits, ...) and its length in bytes.
pub fn address_text(p: &[u8]) -> (String, usize) {
    let Some(&p0) = p.first() else {
        return ("?".into(), 0);
    };
    let cna = (p0 >> 4) & 7;
    match cna {
        0 => ("-".into(), 1),
        1 => {
            if p.len() < 5 {
                return ("?".into(), 0);
            }
            let d: Vec<i32> = (0..9).map(|i| field(p, 4 + 4 * i, 4)).collect();
            (
                format!(
                    "{}{}{}-{}-{}{}-{}{}{}",
                    d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7], d[8]
                ),
                5,
            )
        }
        3 => {
            let n = usize::from(p0 & 15);
            let used = 1 + n.div_ceil(2);
            if used > p.len() {
                return ("?".into(), p.len());
            }
            let s: String = (0..n)
                .map(|i| char::from(b'0' + field(p, 8 + 4 * i, 4).min(9) as u8))
                .collect();
            (format!("PABX {s}"), used)
        }
        _ => {
            const K: [&str; 8] = [
                "",
                "",
                "X.400",
                "",
                "functional",
                "long",
                "binary",
                "escape",
            ];
            (format!("{} address", K[usize::from(cna)]), p.len())
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Neighbour {
    pub bn: i32,
    pub channel: i32,
    pub param: i32,
    pub bs_id: i32,
    pub rsw_id: i32,
}

pub fn parse_neighbours(t: &[u8]) -> Option<Vec<Neighbour>> {
    if t.len() < 2 || t[0] != D_NEIGHBOURING_CELL {
        return None;
    }
    let n = usize::from(t[1] & 15);
    let mut out = Vec::new();
    if n == 0 {
        return Some(out);
    }
    if t.len() < 3 + 3 * n {
        return None;
    }
    let mut d = 3;
    for _ in 0..n {
        out.push(Neighbour {
            bn: field(&t[d..], 0, 4),
            channel: field(&t[d..], 4, 12),
            param: i32::from(t[d + 2]),
            bs_id: -1,
            rsw_id: -1,
        });
        d += 3;
    }
    let mut ci = 0;
    while t.len() >= d + 2 {
        let (iei, il) = (t[d], usize::from(t[d + 1]));
        d += 2;
        if il > t.len() - d {
            break;
        }
        if iei == 0x02 {
            let mut k = 0;
            while k + 1 < il && ci < out.len() {
                (out[ci].bs_id, out[ci].rsw_id) = cell_id(&t[d + k..], 0);
                k += 2;
                ci += 1;
            }
        }
        d += il;
    }
    Some(out)
}

/// One TSDU as a line of text, and the key reference when it carries one.
pub fn describe_tsdu(t: &[u8]) -> (String, i32) {
    let Some(&c) = t.first() else {
        return (String::new(), -1);
    };
    let len = t.len();
    let mut key = -1;
    let mut o = codop_name(c).map_or_else(
        || format!("codop 0x{c:02x} (not in the public PAS)"),
        String::from,
    );
    let done = match c {
        0x90 => parse_sys_info(t).map(|s| {
            if s.disconnected {
                let _ = write!(
                    o,
                    ": cell disconnected (mode {}), BN {} cell {}/{}, channel {}",
                    s.mode, s.bn_id, s.bs_id, s.rsw_id, s.channel_id
                );
            } else {
                let _ = write!(
                    o,
                    ": country {} system {} LA {} BN {} cell {}/{} cell BN 0x{:03x}, mux type {}, U scramble {}",
                    s.country,
                    s.system_id,
                    s.loc_area,
                    s.bn_id,
                    s.bs_id,
                    s.rsw_id,
                    s.cell_bn,
                    s.mux_type(),
                    s.u_scramble
                );
            }
        }),
        0x94 => parse_neighbours(t).map(|v| {
            let _ = write!(o, ": {} adjacent cells:", v.len());
            for n in &v {
                let _ = write!(o, " ch {} BN {}", n.channel, n.bn);
                if n.bs_id >= 0 {
                    let _ = write!(o, " cell {}/{}", n.bs_id, n.rsw_id);
                }
                o.push(';');
            }
        }),
        0x55 | 0x5b if len >= 5 => {
            let _ = write!(o, ": {}group {} coverage 0x{:02x}", mode_text(t[1]), field(&t[1..], 4, 12), t[3]);
            if c != 0x5b && len >= 9 {
                let _ = write!(o, " channel {} U scramble {} D scramble {}", field(&t[4..], 4, 12), t[6], t[7]);
                key = i32::from(t[8]);
            } else if c == 0x5b {
                key = i32::from(t[4]);
            }
            Some(())
        }
        0x3e => {
            let mut i = 1;
            while i < len {
                let iei = t[i];
                i += 1;
                if iei == IEI_KEY_REFERENCE && i < len {
                    key = i32::from(t[i]);
                    i += 1;
                } else if iei == IEI_KEY_OF_CALL && i < len {
                    o += " (a key of the call is present, never read)";
                    i += 1 + usize::from(t[i]);
                } else {
                    break;
                }
            }
            Some(())
        }
        0x34 if len >= 7 => {
            let _ = write!(
                o,
                ": call type 0x{:02x} channel {} U scramble {} D scramble {}",
                t[1],
                field(&t[2..], 4, 12),
                t[4],
                t[5]
            );
            key = i32::from(t[6]);
            Some(())
        }
        0x60 if len >= 6 => {
            let _ = write!(o, ": channel {} U scramble {} D scramble {}", field(&t[2..], 4, 12), t[4], t[5]);
            Some(())
        }
        0x31 => Some(()),
        0x32 | 0x53 | 0x23 => {
            if len >= 2 {
                let (a, _) = address_text(&t[1..]);
                o += &format!(": from {a}");
            }
            Some(())
        }
        0x59 if len >= 5 => {
            let _ = write!(o, ": {}group {} coverage 0x{:02x} cause {}", mode_text(t[1]), field(&t[1..], 4, 12), t[3], t[4]);
            Some(())
        }
        0x49 | 0x4a if len >= 5 => {
            let _ = write!(o, ": priority {} message ref {}", (t[1] >> 4) & 15, (u32::from(t[2]) << 8) | u32::from(t[3]));
            key = i32::from(t[4]);
            if c == 0x4a {
                if t[4] & 15 == 0 {
                    o += &format!(", data {}", hex(&t[5..]));
                } else {
                    let _ = write!(o, ", {} data bytes (encrypted, not shown)", len - 5);
                }
                // the key text is added below
            }
            Some(())
        }
        0x46 | 0x45 | 0x42 | 0x4b | 0x77 | 0x67 => {
            if len > 1 {
                o += &format!(": {}", hex(&t[1..]));
            }
            Some(())
        }
        0x0c | 0x08 | 0x09 | 0x10 | 0x0f | 0x58 | 0x48 => {
            if len >= 2 {
                let _ = write!(o, ": cause {}", t[1]);
            }
            Some(())
        }
        0x22 if len >= 9 => {
            o += &format!(": {}", address_text(&t[4..]).0);
            Some(())
        }
        _ => None,
    };
    if done.is_none() && len > 1 {
        o += &format!(": {}", hex(&t[1..len.min(41)]));
    }
    if key >= 0 {
        o += &format!(" {}", key_text(key));
    }
    (o, key)
}

pub fn describe_vch(d: &[u8]) -> String {
    let Some(&c) = d.first() else {
        return String::new();
    };
    const N: [&str; 5] = [
        "D_CHANNEL_FREE",
        "D_FORCED_LISTENING",
        "D_VOICE_STUFFING",
        "D_START_SPEECH",
        "D_VOICE_STUFFING_2",
    ];
    let mut o = match c {
        0..=4 => N[usize::from(c)].to_string(),
        0x10 => "U_START_SPEECH".into(),
        0x11 => "U_END_SPEECH_1".into(),
        0x12 => "U_END_SPEECH_2".into(),
        0x13 => "U_END_SPEECH_3".into(),
        _ => format!("VCH codop 0x{c:02x}"),
    };
    if (c == 2 || c == 3) && d.len() >= 3 {
        let _ = write!(o, ": transmit priority {}", d[2]);
    }
    o
}

/// A UI_CD LSDU as text, and the talking party when it names one.
pub fn describe_cd(d: &[u8]) -> (String, Option<String>) {
    let Some(&c) = d.first() else {
        return (String::new(), None);
    };
    const N: [&str; 7] = [
        "",
        "TP_ADDRESS",
        "TP_ALIAS",
        "AMBIENCE_LISTENING",
        "TP_ADDRESS_CHIF",
        "TP_ADDRESS_INHIB",
        "TP_ADDRESS_CHIF_INHIB",
    ];
    let mut o = if (1..=6).contains(&c) {
        N[usize::from(c)].to_string()
    } else {
        format!("CD codop 0x{c:02x}")
    };
    let n = d.len();
    let mut who = None;
    if matches!(c, 1 | 4 | 5 | 6) && n >= 7 {
        let (a, _) = address_text(&d[2..]);
        let _ = write!(o, ": talking party {a} (modifier {})", d[1] >> 4);
        who = Some(a);
    } else if c == 2 && n >= 3 {
        let al: String = d[2..n.min(11)]
            .iter()
            .map(|&b| {
                if (32..127).contains(&b) {
                    char::from(b)
                } else {
                    '.'
                }
            })
            .collect();
        o += &format!(": alias {al}");
        who = Some(al);
    } else if n > 1 {
        o += &format!(": {}", hex(&d[1..]));
    }
    (o, who)
}

pub fn is_stuffing(b: &[u8]) -> bool {
    b.len() == 8 && b[0] == 0x70 && b[1] == 0x00 && b[2] == CMD_UI && !fcs_ok(b)
}

pub fn describe_pch(b: &[u8]) -> String {
    if b.len() != 16 {
        return String::new();
    }
    let mut paged = Vec::new();
    for i in 0..4 {
        let a = &b[8 + 2 * i..];
        let (y, x) = (field(a, 1, 3), field(a, 4, 12));
        if y == 7 && x == 0 {
            continue;
        }
        paged.push(rti_text(field(a, 0, 1), y, x));
    }
    let any = b[..8].iter().any(|&v| v != 0);
    if paged.is_empty() && !any {
        return String::new();
    }
    let mut o = format!("PCH: activation bitmap {}", hex(&b[..8]));
    if !paged.is_empty() {
        o += &format!(", paged {}", paged.join(", "));
    }
    o
}

pub fn describe_rch(b: &[u8]) -> Option<String> {
    if b.len() != 8 || !fcs_ok(b) {
        return None;
    }
    let mut v = Vec::new();
    for i in 0..3 {
        let a = &b[2 * i..];
        let (z, y, x) = (field(a, 0, 1), field(a, 1, 3), field(a, 4, 12));
        if z == 0 && y == 7 && x == 0 {
            continue;
        }
        if z == 1 {
            v.push(match y {
                4 => "NACK (noise)".to_string(),
                5 => "NACK (collision)".to_string(),
                _ => "NACK".to_string(),
            });
        } else {
            v.push(format!("ACK {}", rti_text(z, y, x)));
        }
    }
    Some(if v.is_empty() {
        String::new()
    } else {
        format!("RCH: {}", v.join(", "))
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn blocks_and_hdlc() {
        let si = SysInfo {
            country: 33,
            system_id: 7,
            loc_area: 101,
            bn_id: 2,
            bs_id: 18,
            rsw_id: 3,
            u_scramble: 5,
            ..SysInfo::default()
        };
        let t = build_sys_info(&si);
        let nb = ui_block_bytes(t.len());
        let b = build_hdlc(0, 7, 0xfff, CMD_UI, &ui_info(&t, nb), nb);
        assert!(fcs_ok(&b));
        let fr = block_frames(&b, 5, 0);
        assert_eq!(fr.len(), 4);
        let mut a = BlockAssembler::default();
        let mut got = None;
        for (i, f) in fr.iter().enumerate() {
            // lose the second frame: the parity frame repairs it
            if let Some(x) = a.push(f, i != 1) {
                got = Some(x);
            }
        }
        let got = got.unwrap();
        assert_eq!(got, b);
        let h = parse_hdlc(&got).unwrap();
        let ts = tsdu_of(&h).unwrap();
        let p = parse_sys_info(&ts).unwrap();
        assert_eq!(
            (p.country, p.system_id, p.bs_id, p.rsw_id, p.loc_area),
            (33, 7, 18, 3, 101)
        );
    }
}
