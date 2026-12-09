// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! 3G-ALE traffic bursts BW1 to BW4: the TM, HDL and LDL PDU readers, the receivers and the test generators (port of
//! core/src/hfutil/hfu_ale3gbw.cpp). Clean-room from the text of MIL-STD-188-141B Appendix C: C.4.12, C.5.1.2,
//! C.5.1.4 (BW1: 48 bits, tail-biting K = 9 rate 1/3, 16 x 9 interleaver, 16-ary Walsh x 4), C.5.1.5 (BW2: HDL_DATA,
//! 3 to 24 packets of 1881 bits with a CRC-32, K = 8 rate 1/4 of which one quarter is sent per forward transmission,
//! 32 data + 16 known 8-PSK symbols, a 2^16 PN generator read from figure C-12), C.5.1.6 (BW3: LDL_DATA, K = 7 rate
//! 1/2 of which one half is sent per forward transmission, table C-XVI interleavers, 16-ary Walsh), C.5.1.7 (BW4:
//! LDL_ACK / LDL_EOM, 4-ary Walsh x 80), C.5.3.4, C.5.4.4 and C.5.5.4. Receive only, nothing is decrypted.

use super::bw0::Pdu;
use super::common::*;
use super::tables::{GRAY, PN, PN3, PN4, PRE1, PRE3, TLC};
use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::sync::OnceLock;

const N_TLC: usize = 256;
const N_PRE1: usize = 576;
const N_DATA1: usize = 2304;
const N_TLC2: usize = 240;
const N_PRE2: usize = 64;
const N_PRE3: usize = 640;
const N_DATA4: usize = 1280;
const BW3_N: [usize; 4] = [64, 128, 256, 512];
pub const HDL_PAYLOAD_BYTES: usize = 233;

// ---- BW1 PDUs ----

const PRIORITY: [&str; 4] = ["highest", "high", "routine", "low"];

fn traffic_type(a: u64) -> &'static str {
    const T: [&str; 17] = [
        "HDL 24 packets",
        "HDL 12 packets",
        "HDL 6 packets",
        "HDL 3 packets",
        "LDL 512 bytes",
        "LDL 256 bytes",
        "LDL 128 bytes",
        "LDL 64 bytes",
        "ANDVT voice",
        "digital voice",
        "analog voice",
        "MIL-STD-188-110 serial",
        "high quality 9600",
        "high quality 6400",
        "high quality 4800",
        "high quality 3200",
        "STANAG 4285",
    ];
    match a {
        0..=16 => T[a as usize],
        61 => "packet",
        62 => "circuit",
        63 => "no traffic",
        _ => "reserved",
    }
}

fn term_reason(a: u64) -> &'static str {
    const T: [&str; 7] = [
        "abort",
        "relink",
        "sign off",
        "unlink",
        "unlink acknowledged",
        "unlink, not all received",
        "suspend",
    ];
    T.get(a as usize).copied().unwrap_or("reserved")
}

fn addr_text(a: u64) -> String {
    format!("{a} (member {}, group {})", a >> 5, a & 31)
}

/// C.5.3.4, CRC-12 added; type 0 REQUEST, 1 CONFIRM, 2 TERM.
pub fn tm_pdu(typ: u32, priority: u32, dest: u32, src: u32, arg: u32) -> u64 {
    let mut b = Vec::new();
    put_bits(&mut b, 1, 3);
    put_bits(&mut b, (priority & 3) as u64, 2);
    put_bits(&mut b, (dest & 0x7FF) as u64, 11);
    put_bits(&mut b, (src & 0x7FF) as u64, 11);
    put_bits(&mut b, (typ & 7) as u64, 3);
    put_bits(&mut b, (arg & 63) as u64, 6);
    let c = crc_bits(&b, CRC12, 12);
    put_bits(&mut b, c as u64, 12);
    get_bits(&b, 0, 48)
}

/// C.5.4.4.2: the first ack bit is for the first packet.
pub fn hdl_ack_pdu(mask: u32) -> u64 {
    let mut tm = Vec::new();
    put_bits(&mut tm, 0, 1);
    put_bits(&mut tm, (mask & 0xFF_FFFF) as u64, 24);
    let mut b = Vec::new();
    put_bits(&mut b, 0, 3);
    b.extend_from_slice(&tm);
    put_bits(&mut b, 0, 4);
    put_bits(&mut b, crc_bits(&tm, CRC16, 16) as u64, 16);
    get_bits(&b, 0, 48)
}

/// C.5.4.4.3.
pub fn hdl_eom_pdu() -> u64 {
    (1u64 << 44) | 0xA5A_5A5A_5A5A
}

pub fn bw1_parse(v: u64) -> Pdu {
    let bits = v & 0xFFFF_FFFF_FFFF;
    let b = bits_of(bits, 48);
    let mut p = Pdu {
        bits,
        waveform: 1,
        ..Pdu::default()
    };
    let proto = get_bits(&b, 0, 3);
    if proto == 1 {
        p.crc_ok = crc_bits(&b[..36], CRC12, 12) as u64 == get_bits(&b, 36, 12);
        let pri = get_bits(&b, 3, 2) as usize;
        let dest = get_bits(&b, 5, 11);
        let src = get_bits(&b, 16, 11);
        let typ = get_bits(&b, 27, 3);
        let arg = get_bits(&b, 30, 6);
        let d = if dest == 0x7FF {
            "all (broadcast)".to_string()
        } else {
            addr_text(dest)
        };
        let s = addr_text(src);
        (p.typ, p.text) = match typ {
            0 => (
                "TM_REQUEST".into(),
                format!(
                    "{s} asks {d} for a traffic link: {}, priority {}",
                    traffic_type(arg),
                    PRIORITY[pri]
                ),
            ),
            1 => (
                "TM_CONFIRM".into(),
                format!("{s} confirms to {d}: {}", traffic_type(arg)),
            ),
            2 => (
                "TM_TERM".into(),
                format!("{s} to {d}: link terminated, {}", term_reason(arg)),
            ),
            _ => (
                "TM PDU".into(),
                format!("{s} to {d}: reserved type {typ}, argument {arg}"),
            ),
        };
    } else if proto == 0 && b[3] == 0 {
        p.crc_ok = crc_bits(&b[3..28], CRC16, 16) as u64 == get_bits(&b, 32, 16);
        p.typ = "HDL_ACK".into();
        let list: Vec<String> = (0..24)
            .filter(|&i| b[4 + i] != 0)
            .map(|i| (i + 1).to_string())
            .collect();
        p.text = format!(
            "{} of 24 packets received{}{}",
            list.len(),
            if list.is_empty() { "" } else { ": " },
            list.join(" ")
        );
    } else if proto == 0 {
        p.crc_ok = (bits & 0xFFF_FFFF_FFFF) == 0xA5A_5A5A_5A5A;
        p.typ = "HDL_EOM".into();
        p.text = format!(
            "end of the datagram (no more HDL_DATA){}",
            if p.crc_ok {
                ""
            } else {
                ", check pattern wrong"
            }
        );
    } else {
        p.typ = "BW1 PDU".into();
        p.text = format!("protocol {proto}, bits {bits:012X}");
    }
    p
}

fn bw1_order() -> &'static [i32] {
    static O: OnceLock<Vec<i32>> = OnceLock::new();
    O.get_or_init(|| ilv_order(16, 9, 0, 1, 1, 0, 1, 0, 0, 1))
}

pub fn bw1_encode(bits48: u64) -> Vec<u8> {
    let coded = conv_encode(&CODE9, &bits_of(bits48 & 0xFFFF_FFFF_FFFF, 48), true);
    bw1_order().iter().map(|&o| coded[o as usize]).collect()
}

pub fn bw1_decode(soft: &[f32]) -> u64 {
    if soft.len() != 144 {
        return 0;
    }
    let mut c = vec![0.0f32; 144];
    for (f, &o) in bw1_order().iter().enumerate() {
        c[o as usize] = soft[f];
    }
    let d = viterbi(&CODE9, &c, true);
    if d.len() == 48 {
        get_bits(&d, 0, 48)
    } else {
        0
    }
}

// ---- BW2 / BW3 packets ----

fn with_crc32(mut b: Vec<u8>) -> Vec<u8> {
    let c = crc_bits(&b, CRC32, 32);
    put_bits(&mut b, c as u64, 32);
    b
}

/// One HDL packet: 233 payload bytes (zero filled), the 17-bit sequence number, CRC-32: 1913 bits.
pub fn hdl_packet(data: &[u8], seq: u32) -> Vec<u8> {
    let mut b = Vec::new();
    for i in 0..HDL_PAYLOAD_BYTES {
        put_bits(&mut b, data.get(i).copied().unwrap_or(0) as u64, 8);
    }
    put_bits(&mut b, (seq & 0x1FFFF) as u64, 17);
    with_crc32(b)
}

/// One LDL packet: n payload bytes, the sequence number and the control byte: 8n + 25 bits.
pub fn ldl_packet(data: &[u8], n: usize, seq: u32) -> Vec<u8> {
    let mut b = Vec::new();
    for i in 0..n {
        put_bits(&mut b, data.get(i).copied().unwrap_or(0) as u64, 8);
    }
    put_bits(&mut b, (seq & 0x1FFFF) as u64, 17);
    put_bits(&mut b, 0, 8);
    b
}

pub fn seq_only(bytes: u32) -> u32 {
    (1 << 16) | (1 << 15) | (bytes & 0x7FFF)
}
pub fn seq_first(packets: u32) -> u32 {
    (1 << 15) | (packets.saturating_sub(1) & 0x7FFF)
}
pub fn seq_interior(following: u32) -> u32 {
    following & 0x7FFF
}
pub fn seq_last(bytes: u32) -> u32 {
    (1 << 16) | (bytes & 0x7FFF)
}

pub fn seq_text(s: u32) -> String {
    let eom = (s >> 16) & 1 == 1;
    let som = (s >> 15) & 1 == 1;
    let v = s & 0x7FFF;
    match (eom, som) {
        (true, true) => format!("only packet of the datagram, {v} bytes"),
        (true, false) => format!("last packet of the datagram, {v} bytes"),
        (false, true) => format!("first packet of a datagram of {} packets", v + 1),
        _ => format!("packet with {v} more to follow"),
    }
}

/// C.5.1.5.8 (figure C-12 as drawn): spreading tribits for an FTcount.
pub fn bw2_pn(ft: u32, n: usize) -> Vec<u8> {
    let mut s = (0xAB91 + ft) & 0xFFFF;
    (0..n)
        .map(|_| {
            for _ in 0..3 {
                let nb = ((s >> 15) ^ (s >> 14) ^ (s >> 5) ^ s) & 1;
                s = (s >> 1) | (nb << 15);
            }
            (s & 7) as u8
        })
        .collect()
}

fn bw2_rot(mut m: u32, ft: u32) -> u32 {
    for _ in 0..ft % 3 {
        m = ((m & 1) << 2) | (m >> 1);
    }
    m
}

/// The 640 gray-coded modulation symbols of one packet.
fn bw2_symbols(packet: &[u8], ft: u32) -> Vec<u8> {
    let mut e = packet.to_vec();
    e.resize(1920, 0);
    let c = conv_encode(&CODE8, &e, false);
    let blk = (ft % 4) as usize;
    (0..640)
        .map(|i| {
            let m = ((c[4 * (3 * i) + blk] as u32) << 2)
                | ((c[4 * (3 * i + 1) + blk] as u32) << 1)
                | c[4 * (3 * i + 2) + blk] as u32;
            GRAY[bw2_rot(m, ft) as usize]
        })
        .collect()
}

fn bw2_label(m: u32, ft: u32) -> u8 {
    GRAY[bw2_rot(m, ft) as usize]
}

fn bw3_idx(n: usize) -> Option<usize> {
    BW3_N.iter().position(|&v| v == n)
}

fn bw3_order(n: usize) -> &'static [i32] {
    static O: OnceLock<Vec<Vec<i32>>> = OnceLock::new();
    let o = O.get_or_init(|| {
        [(24, 24), (32, 34), (44, 48), (64, 65)]
            .iter()
            .map(|&(r, c)| ilv_order(r, c, 7, 0, 0, 1, 1, -7, 0, -7))
            .collect()
    });
    &o[bw3_idx(n).unwrap_or(0)]
}

/// The fetch of table C-XVI reads every cell once for n = 64 and 128; for 256 and 512 the printed parameters read
/// some cells twice.
fn bw3_decodable(n: usize) -> bool {
    let o = bw3_order(n);
    let mut seen = vec![false; o.len()];
    for &v in o {
        if v < 0 || seen[v as usize] {
            return false;
        }
        seen[v as usize] = true;
    }
    true
}

// ---- generators ----

pub fn gen_bw1(bits48: u64, lead: f64, tail: f64) -> Vec<Cf> {
    let mut sy: Vec<u8> = TLC.to_vec();
    sy.extend_from_slice(&PRE1);
    let c = bw1_encode(bits48);
    for g in 0..36 {
        let n = ((c[4 * g] as u32) << 3)
            | ((c[4 * g + 1] as u32) << 2)
            | ((c[4 * g + 2] as u32) << 1)
            | c[4 * g + 3] as u32;
        for i in 0..64 {
            sy.push((walsh_chip(n, (i & 15) as u32) + PN[(64 * g + i) & 255]) & 7);
        }
    }
    modulate(&sy, lead, tail)
}

/// 3, 6, 12 or 24 packets of 1913 bits.
pub fn gen_bw2(packets: &[Vec<u8>], ft: u32, lead: f64, tail: f64) -> Vec<Cf> {
    let np = packets.len();
    if ![3, 6, 12, 24].contains(&np) || packets.iter().any(|p| p.len() != 1913) {
        return Vec::new();
    }
    let mut sy: Vec<u8> = TLC[..N_TLC2].to_vec();
    let pn = bw2_pn(ft, N_PRE2 + 960 * np);
    sy.extend_from_slice(&pn[..N_PRE2]);
    let mut k = N_PRE2;
    for p in packets {
        let ms = bw2_symbols(p, ft);
        for f in 0..20 {
            for i in 0..32 {
                sy.push((ms[32 * f + i] + pn[k]) & 7);
                k += 1;
            }
            for _ in 0..16 {
                sy.push(pn[k]);
                k += 1;
            }
        }
    }
    modulate(&sy, lead, tail)
}

pub fn gen_bw3(packet: &[u8], n: usize, ft: u32, lead: f64, tail: f64) -> Vec<Cf> {
    if bw3_idx(n).is_none() || !bw3_decodable(n) || packet.len() != 8 * n + 25 {
        return Vec::new();
    }
    let mut e = with_crc32(packet.to_vec());
    e.resize(8 * n + 64, 0);
    let c = conv_encode(&CODE7, &e, false);
    let blk = (ft % 2) as usize;
    let eb: Vec<u8> = (0..e.len()).map(|i| c[2 * i + blk]).collect();
    let o = bw3_order(n);
    let fetched: Vec<u8> = (0..eb.len()).map(|f| eb[o[f].max(0) as usize]).collect();
    let mut sy: Vec<u8> = PRE3.to_vec();
    for g in 0..2 * n + 16 {
        let w = ((fetched[4 * g] as u32) << 3)
            | ((fetched[4 * g + 1] as u32) << 2)
            | ((fetched[4 * g + 2] as u32) << 1)
            | fetched[4 * g + 3] as u32;
        for i in 0..16 {
            sy.push((walsh_chip(w, i as u32) + PN3[(16 * g + i) & 31]) & 7);
        }
    }
    modulate(&sy, lead, tail)
}

/// b1 (sent first) in bit 1.
pub fn gen_bw4(two: u32, lead: f64, tail: f64) -> Vec<Cf> {
    let mut sy: Vec<u8> = TLC.to_vec();
    for i in 0..N_DATA4 {
        sy.push((walsh_chip(two & 3, (i & 3) as u32) + PN4[i]) & 7);
    }
    modulate(&sy, lead, tail)
}

// ---- receiver ----

const HYP: usize = 5;
const SEG: usize = 48;
const STRIDE: i64 = 5;
const DET_LEN: usize = 288;

struct Det {
    /// 0 the TLC/AGC sequence (BW2, BW4), 1 the BW1 preamble, 3 the BW3 preamble.
    id: i32,
    seq: &'static [u8],
    len: usize,
    full: usize,
    rh: Vec<Vec<Cf>>,
    cand_m: f64,
    cand_t: i64,
    cand_c: Cf,
    cand_h: usize,
}

#[derive(Clone)]
struct Pending {
    id: i32,
    t: f64,
    noise: f64,
    snr: f64,
    hh: Cf,
    stage: usize,
    ft: u32,
    packets: usize,
    good: usize,
    soft: Vec<f32>,
    fail_soft: [Vec<f32>; 4],
    h_track: Cf,
    h_known_prev: Cf,
    nf: usize,
    f_off: [f64; 3],
    f_h: [Cf; 3],
}

impl Default for Pending {
    fn default() -> Self {
        Pending {
            id: -1,
            t: 0.0,
            noise: 1.0,
            snr: 0.0,
            hh: Cf::default(),
            stage: 0,
            ft: 0,
            packets: 0,
            good: 0,
            soft: Vec::new(),
            fail_soft: Default::default(),
            h_track: Cf::default(),
            h_known_prev: Cf::default(),
            nf: 1,
            f_off: [0.0; 3],
            f_h: [Cf::default(); 3],
        }
    }
}

#[derive(Default)]
struct Reasm {
    total: usize,
    last_bytes: Option<usize>,
    parts: BTreeMap<usize, Vec<u8>>,
}

/// Most packets a datagram may have (bounded memory against a corrupt sequence number with a good CRC).
const REASM_MAX: usize = 4096;

pub struct TrafficRx {
    y: Vec<Cf>,
    y0: i64,
    ny: i64,
    scan: i64,
    det: [Det; 3],
    pend: Pending,
    cfo: f64,
    ph_ref: f64,
    ph_pos: f64,
    pub bursts: u64,
    pub good: u64,
    bw3_failed: [Vec<f32>; 4],
    reasm: [Reasm; 2],
    pub out: Vec<Pdu>,
}

impl Default for TrafficRx {
    fn default() -> Self {
        Self::new()
    }
}

fn mk_det(id: i32, seq: &'static [u8], len: usize, full: usize) -> Det {
    let rh = (0..HYP)
        .map(|h| {
            let f = -80.0 + 40.0 * h as f64;
            (0..len)
                .map(|k| {
                    let a = -2.0 * PI * f * k as f64 / BAUD;
                    psk8(seq[k]).conj() * Cf::new(a.cos() as f32, a.sin() as f32)
                })
                .collect()
        })
        .collect();
    Det {
        id,
        seq,
        len,
        full,
        rh,
        cand_m: 0.0,
        cand_t: -1,
        cand_c: Cf::default(),
        cand_h: 2,
    }
}

impl TrafficRx {
    pub fn new() -> Self {
        TrafficRx {
            y: Vec::new(),
            y0: 0,
            ny: 0,
            scan: 0,
            det: [
                mk_det(0, &TLC, N_TLC2, N_TLC2),
                mk_det(1, &PRE1, DET_LEN, N_PRE1),
                mk_det(3, &PRE3, DET_LEN, N_PRE3),
            ],
            pend: Pending::default(),
            cfo: 0.0,
            ph_ref: 0.0,
            ph_pos: 0.0,
            bursts: 0,
            good: 0,
            bw3_failed: Default::default(),
            reasm: Default::default(),
            out: Vec::new(),
        }
    }

    fn at(&self, pos: f64) -> Cf {
        let i = pos.floor() as i64;
        let fr = (pos - i as f64) as f32;
        let a = i - self.y0;
        if a < 0 || a + 1 >= self.y.len() as i64 {
            return Cf::default();
        }
        let v = self.y[a as usize] * (1.0 - fr) + self.y[a as usize + 1] * fr;
        let ph = self.ph_ref - 2.0 * PI * self.cfo * (pos - self.ph_pos) / FS;
        v * Cf::new(ph.cos() as f32, ph.sin() as f32)
    }

    fn set_cfo(&mut self, f: f64, pos: f64) {
        let p = self.ph_ref - 2.0 * PI * self.cfo * (pos - self.ph_pos) / FS;
        self.ph_ref = p - 2.0 * PI * (p / (2.0 * PI)).round();
        self.ph_pos = pos;
        self.cfo = f;
    }

    fn fit(&self, t: f64, seq: &[u8], lo: usize, hi: usize) -> Cf {
        (lo..hi)
            .map(|k| self.at(t + (k * SPS) as f64) * psk8(seq[k]).conj())
            .sum()
    }

    fn emit(&mut self, wf: u8, typ: &str, text: String, ok: bool, data: Vec<u8>) {
        if ok {
            self.good += 1;
        }
        self.out.push(Pdu {
            waveform: wf,
            typ: typ.into(),
            text,
            crc_ok: ok,
            data,
            snr_db: self.pend.snr,
            cfo_hz: self.cfo,
            bits: 0,
        });
    }

    /// Filtered samples from `Front`.
    pub fn push(&mut self, y: &[Cf]) {
        self.y.extend_from_slice(y);
        self.ny += y.len() as i64;
        self.work();
        let mut keep_from = (self.ny - 40_000).min(self.scan - 2000);
        if self.pend.id >= 0 {
            keep_from = keep_from.min(self.pend.t as i64 - 4000);
        }
        if keep_from > self.y0 + 40_000 {
            self.y.drain(..(keep_from - self.y0) as usize);
            self.y0 = keep_from;
        }
    }

    fn have(&self, pos: f64) -> bool {
        pos + 8.0 < self.ny as f64
    }

    fn work(&mut self) {
        let span = (DET_LEN * SPS) as i64 + 2;
        if self.scan < self.y0 + SPS as i64 {
            self.scan = self.y0 + SPS as i64;
        }
        loop {
            if self.pend.id >= 0 {
                if !self.progress() {
                    return;
                }
                continue;
            }
            if self.scan + span >= self.ny {
                return;
            }
            let base = (self.scan - self.y0) as usize;
            let mut en = 0.0f32;
            let mut q = [0.0f32; 4];
            for k in 0..DET_LEN {
                let e = self.y[base + k * SPS].norm_sqr();
                if k < N_TLC2 {
                    en += e;
                }
                q[(k / 72).min(3)] += e;
            }
            let qmax = q.iter().cloned().fold(0.0, f32::max);
            let qmin = q.iter().cloned().fold(f32::MAX, f32::min);
            let even = en > 0.0 && qmax < 2.0 * qmin;
            let scan = self.scan;
            for d in self.det.iter_mut() {
                let (mut m, mut slope, mut h_best) = (0.0f64, Cf::default(), 2);
                if even {
                    let ed: f32 = (0..d.len).map(|k| self.y[base + k * SPS].norm_sqr()).sum();
                    for (h, rh) in d.rh.iter().enumerate() {
                        let mut e = 0.0f64;
                        let (mut prev, mut sl) = (Cf::default(), Cf::default());
                        for j in 0..d.len / SEG {
                            let mut sj = Cf::default();
                            for k in j * SEG..(j + 1) * SEG {
                                sj += self.y[base + k * SPS] * rh[k];
                            }
                            e += sj.norm_sqr() as f64;
                            if j > 0 {
                                sl += sj * prev.conj();
                            }
                            prev = sj;
                        }
                        let mh = e / (SEG as f64 * ed as f64);
                        if mh > m {
                            m = mh;
                            slope = sl;
                            h_best = h;
                        }
                    }
                }
                if m > 0.12 && m > d.cand_m {
                    d.cand_m = m;
                    d.cand_t = scan;
                    d.cand_c = slope;
                    d.cand_h = h_best;
                }
            }
            let mut started = false;
            for i in 0..3 {
                let d = &self.det[i];
                if d.cand_t >= 0 && self.scan > d.cand_t + (d.len * SPS) as i64 {
                    if !self.have(d.cand_t as f64 + (d.full * SPS) as f64 + 40.0) {
                        return;
                    }
                    let t = d.cand_t;
                    let f0 = -80.0
                        + 40.0 * d.cand_h as f64
                        + d.cand_c.arg() as f64 * BAUD / (2.0 * PI * SEG as f64);
                    self.det[i].cand_m = 0.0;
                    self.det[i].cand_t = -1;
                    if self.start_burst(i, t, f0) {
                        started = true;
                        break;
                    }
                }
            }
            if !started {
                self.scan += STRIDE;
            }
        }
    }

    fn start_burst(&mut self, di: usize, t: i64, f0: f64) -> bool {
        let seq = self.det[di].seq;
        let full = self.det[di].full;
        let id = self.det[di].id;
        self.ph_ref = 0.0;
        self.ph_pos = t as f64;
        self.cfo = f0;
        let (mut best_t, mut best_e) = (t as f64, -1.0f32);
        for i in 0..=24 {
            let tt = t as f64 - 3.0 + 0.25 * i as f64;
            let e = self.fit(tt, seq, 0, full).norm();
            if e > best_e {
                best_e = e;
                best_t = tt;
            }
        }
        let mut f = f0;
        let q = full / 4;
        for span in [q, 2 * q] {
            self.ph_ref = 0.0;
            self.ph_pos = best_t;
            self.cfo = f;
            let a = self.fit(best_t, seq, 0, span);
            let b = self.fit(best_t, seq, span, 2 * span);
            f += (b * a.conj()).arg() as f64 * BAUD / (2.0 * PI * span as f64);
        }
        self.ph_ref = 0.0;
        self.ph_pos = best_t;
        self.cfo = f;
        let hh = self.fit(best_t, seq, 0, full) / full as f32;
        let er: f64 = (0..full)
            .map(|k| (self.at(best_t + (k * SPS) as f64) - hh * psk8(seq[k])).norm_sqr() as f64)
            .sum();
        let mut p = Pending {
            id,
            t: best_t,
            hh,
            noise: (er / full as f64).max(1e-12),
            ..Pending::default()
        };
        p.snr = 10.0 * (hh.norm_sqr() as f64 / p.noise).log10();
        // the channel at half-symbol lags over +-6 symbols: up to three paths, at least 7 dB below the strongest
        let cv: Vec<Cf> = (0..25)
            .map(|j| self.fit(best_t + (j as f64 - 12.0) * 5.0, seq, 0, full) / full as f32)
            .collect();
        let pw: Vec<f32> = cv.iter().map(|c| c.norm_sqr()).collect();
        p.nf = 1;
        p.f_h[0] = cv[12];
        let mut used = [false; 25];
        for u in used.iter_mut().take(15).skip(10) {
            *u = true;
        }
        for fi in 1..3 {
            let mut bj: Option<usize> = None;
            for j in 0..25 {
                if !used[j]
                    && (j == 0 || pw[j] >= pw[j - 1])
                    && (j == 24 || pw[j] >= pw[j + 1])
                    && bj.is_none_or(|b| pw[j] > pw[b])
                {
                    bj = Some(j);
                }
            }
            let Some(bj) = bj else { break };
            if pw[bj] < 0.2 * pw[12] {
                break;
            }
            p.f_off[fi] = (bj as f64 - 12.0) * 5.0;
            p.f_h[fi] = cv[bj];
            p.nf += 1;
            for u in used
                .iter_mut()
                .take(bj.min(22) + 3)
                .skip(bj.saturating_sub(2))
            {
                *u = true;
            }
        }
        if p.snr < -10.0 || !p.snr.is_finite() {
            return false;
        }
        self.pend = p;
        true
    }

    fn finish(&mut self, end_pos: f64, burst: bool) {
        if burst {
            self.bursts += 1;
            self.scan = self.scan.max(end_pos as i64);
            for d in self.det.iter_mut() {
                d.cand_m = 0.0;
                d.cand_t = -1;
            }
        } else {
            self.scan += STRIDE;
        }
        self.pend.id = -1;
    }

    /// Coherent 16-ary Walsh symbols (16 chips repeated `rep` times), the channel followed from symbol to symbol;
    /// several paths are added with their gains (RAKE). Soft bits b3 first.
    fn walsh16(
        &mut self,
        t0: f64,
        n_sym: usize,
        rep: usize,
        pn: &[u8],
        hh: &mut Cf,
        soft: &mut Vec<f32>,
        g0: usize,
    ) {
        let nc = 16 * rep;
        let nf = self.pend.nf;
        let noise = self.pend.noise;
        if nf == 1 {
            self.pend.f_h[0] = *hh;
        }
        let mut z = vec![Cf::default(); nc * nf];
        for g in g0..g0 + n_sym {
            for f in 0..nf {
                for i in 0..nc {
                    z[f * nc + i] = self.at(t0 + ((nc * g + i) * SPS) as f64 + self.pend.f_off[f])
                        * psk8(pn[(nc * g + i) % pn.len()]).conj();
                }
            }
            let mut met = [0.0f32; 16];
            let mut cc = [[Cf::default(); 16]; 3];
            let mut best = 0;
            for n in 0..16u32 {
                for f in 0..nf {
                    let a: Cf = (0..nc)
                        .map(|i| {
                            let v = z[f * nc + i];
                            if walsh_chip(n, (i & 15) as u32) != 0 {
                                -v
                            } else {
                                v
                            }
                        })
                        .sum();
                    cc[f][n as usize] = a;
                    met[n as usize] += (a * self.pend.f_h[f].conj()).re;
                }
                if met[n as usize] > met[best] {
                    best = n as usize;
                }
            }
            let scale = (1.0 / (0.5 * nc as f64 * noise)) as f32;
            for k in 0..4 {
                let (mut m0, mut m1) = (-1e30f32, -1e30f32);
                for n in 0..16 {
                    if (n >> (3 - k)) & 1 == 1 {
                        m1 = m1.max(met[n]);
                    } else {
                        m0 = m0.max(met[n]);
                    }
                }
                soft.push(((m0 - m1) * scale).clamp(-50.0, 50.0));
            }
            for f in 0..nf {
                self.pend.f_h[f] = self.pend.f_h[f] * 0.5 + cc[f][best] / nc as f32 * 0.5;
            }
            *hh = self.pend.f_h[0];
        }
    }

    /// False while waiting for samples.
    fn progress(&mut self) -> bool {
        match self.pend.id {
            1 => {
                let d0 = self.pend.t + (N_PRE1 * SPS) as f64;
                if !self.have(d0 + (N_DATA1 * SPS) as f64) {
                    return false;
                }
                let mut soft = Vec::with_capacity(144);
                let mut hh = self.pend.hh;
                self.walsh16(d0, 36, 4, &PN, &mut hh, &mut soft, 0);
                let r = bw1_parse(bw1_decode(&soft));
                let show = r.crc_ok || self.pend.snr >= 3.0;
                if show {
                    self.emit(1, &r.typ.clone(), r.text.clone(), r.crc_ok, Vec::new());
                    if let Some(l) = self.out.last_mut() {
                        l.bits = r.bits;
                    }
                }
                self.finish(d0 + (N_DATA1 * SPS) as f64, show);
                true
            }
            3 => self.progress_bw3(),
            0 => self.progress_tlc(),
            2 => self.progress_bw2(),
            4 => self.progress_bw4(),
            _ => {
                self.pend.id = -1;
                true
            }
        }
    }

    fn progress_bw3(&mut self) -> bool {
        let d0 = self.pend.t + (N_PRE3 * SPS) as f64;
        while self.pend.stage < 4 {
            let n = BW3_N[self.pend.stage];
            if !bw3_decodable(n) {
                self.pend.stage = 4;
                break;
            }
            let n_sym = 2 * n + 16;
            if !self.have(d0 + (16 * n_sym * SPS) as f64) {
                return false;
            }
            let done = self.pend.soft.len() / 4;
            if done < n_sym {
                let mut hh = if self.pend.h_track == Cf::default() {
                    self.pend.hh
                } else {
                    self.pend.h_track
                };
                let mut soft = std::mem::take(&mut self.pend.soft);
                self.walsh16(d0, n_sym - done, 1, &PN3, &mut hh, &mut soft, done);
                self.pend.soft = soft;
                self.pend.h_track = hh;
            }
            let nb = 8 * n + 64;
            let o = bw3_order(n);
            let mut eb = vec![0.0f32; nb];
            for f in 0..nb {
                eb[o[f] as usize] = self.pend.soft[f];
            }
            let try_decode = |b0: &[f32], b1: &[f32]| -> Option<Vec<u8>> {
                let mut s = vec![0.0f32; 2 * nb];
                for i in 0..nb {
                    s[2 * i] = b0.get(i).copied().unwrap_or(0.0);
                    s[2 * i + 1] = b1.get(i).copied().unwrap_or(0.0);
                }
                let d = viterbi(&CODE7, &s, false);
                if d.len() != nb {
                    return None;
                }
                let pk = d[..8 * n + 25].to_vec();
                (crc_bits(&pk, CRC32, 32) as u64 == get_bits(&d, 8 * n + 25, 32)).then_some(pk)
            };
            let st = self.pend.stage;
            let prev = &self.bw3_failed[st];
            let found = try_decode(&eb, &[])
                .map(|p| (p, 0))
                .or_else(|| try_decode(&[], &eb).map(|p| (p, 1)))
                .or_else(|| {
                    if prev.len() == eb.len() {
                        try_decode(prev, &eb)
                            .or_else(|| try_decode(&eb, prev))
                            .map(|p| (p, 2))
                    } else {
                        None
                    }
                });
            if let Some((pk, how)) = found {
                self.bw3_failed[st].clear();
                self.ldl_data(&pk, n, how);
                self.finish(d0 + (16 * n_sym * SPS) as f64, true);
                return true;
            }
            self.pend.fail_soft[st] = eb;
            self.pend.stage += 1;
        }
        // no size gave a good CRC: keep the encoded blocks for the retransmission (the other half of the code)
        for i in 0..4 {
            if !self.pend.fail_soft[i].is_empty() {
                self.bw3_failed[i] = std::mem::take(&mut self.pend.fail_soft[i]);
            }
        }
        let show = self.pend.snr >= 3.0;
        if show {
            self.emit(
                3,
                "LDL_DATA",
                "BW3 burst, CRC bad for 64 and 128 bytes (256 and 512 are not decodable as printed)".into(),
                false,
                Vec::new(),
            );
        }
        self.finish(d0, show);
        true
    }

    fn ldl_data(&mut self, pk: &[u8], n: usize, how: u8) {
        let data: Vec<u8> = (0..n).map(|i| get_bits(pk, 8 * i, 8) as u8).collect();
        let seq = get_bits(pk, 8 * n, 17) as u32;
        let mut shown = data.clone();
        if (seq >> 16) & 1 == 1 {
            shown.truncate((seq & 0x3FF) as usize);
        }
        let t = format!(
            "{n}-byte packet, {}{}: {}",
            seq_text(seq),
            match how {
                2 => " (two transmissions combined)",
                1 => " (second half of the code)",
                _ => "",
            },
            bytes_text(&shown)
        );
        self.emit(3, "LDL_DATA", t, true, shown);
        self.reassemble(1, seq, data);
    }

    fn reassemble(&mut self, k: usize, seq: u32, data: Vec<u8>) {
        let eom = (seq >> 16) & 1 == 1;
        let som = (seq >> 15) & 1 == 1;
        let v = (seq & 0x7FFF) as usize;
        let r = &mut self.reasm[k];
        if eom && som {
            return;
        }
        if som {
            *r = Reasm::default();
            if v + 1 > REASM_MAX {
                return;
            }
            r.total = v + 1;
            r.parts.insert(0, data);
        } else if r.total == 0 {
            return;
        } else if eom {
            r.last_bytes = Some(v);
            r.parts.insert(r.total - 1, data);
        } else if v < r.total {
            r.parts.insert(r.total - 1 - v, data);
        }
        let Some(lb) = r.last_bytes else { return };
        if r.parts.len() != r.total {
            return;
        }
        let total = r.total;
        let mut all = Vec::new();
        for (&i, p) in &r.parts {
            if i == total - 1 {
                all.extend_from_slice(&p[..p.len().min(lb)]);
            } else {
                all.extend_from_slice(p);
            }
        }
        *r = Reasm::default();
        let t = format!(
            "{} datagram complete, {total} packets, {} bytes: {}",
            if k == 1 { "LDL" } else { "HDL" },
            all.len(),
            bytes_text(&all)
        );
        self.emit(if k == 1 { 3 } else { 2 }, "datagram", t, true, all);
    }

    /// After the TLC/AGC sequence: a BW2 preamble (its FTcount found from the PN sequence), else the BW4 data.
    fn progress_tlc(&mut self) -> bool {
        let pre = self.pend.t + (N_TLC2 * SPS) as f64;
        if self.pend.stage == 0 {
            if !self.have(pre + (N_PRE2 * SPS) as f64) {
                return false;
            }
            let z: Vec<Cf> = (0..N_PRE2)
                .map(|k| self.at(pre + (k * SPS) as f64))
                .collect();
            let e: f32 = z.iter().map(|v| v.norm()).sum();
            let (mut best, mut second, mut best_ft, mut best_c) =
                (0.0f32, 0.0f32, 0u32, Cf::default());
            for ft in 0..128 {
                let pn = bw2_pn(ft, N_PRE2);
                let c: Cf = z.iter().zip(&pn).map(|(v, &q)| v * psk8(q).conj()).sum();
                let m = if e > 0.0 { c.norm() / e } else { 0.0 };
                if m > best {
                    second = best;
                    best = m;
                    best_ft = ft;
                    best_c = c;
                } else if m > second {
                    second = m;
                }
            }
            if best > 0.55 && best > 1.6 * second {
                self.pend.id = 2;
                self.pend.ft = best_ft;
                self.pend.stage = 0;
                self.pend.h_known_prev = best_c / N_PRE2 as f32;
                return true;
            }
            self.pend.stage = 1;
        }
        let d0 = self.pend.t + (N_TLC * SPS) as f64;
        if !self.have(d0 + (N_DATA4 * SPS) as f64) {
            return false;
        }
        self.pend.id = 4;
        true
    }

    fn progress_bw4(&mut self) -> bool {
        let d0 = self.pend.t + (N_TLC * SPS) as f64;
        let mut met = [0.0f64; 4];
        let mut en = 0.0f64;
        for s in 0..20 {
            for f in 0..self.pend.nf {
                let mut a = [Cf::default(); 4];
                for i in 64 * s..64 * (s + 1) {
                    let z =
                        self.at(d0 + (i * SPS) as f64 + self.pend.f_off[f]) * psk8(PN4[i]).conj();
                    en += z.norm_sqr() as f64;
                    for (h, ah) in a.iter_mut().enumerate() {
                        *ah += if walsh_chip(h as u32, (i & 3) as u32) != 0 {
                            -z
                        } else {
                            z
                        };
                    }
                }
                for h in 0..4 {
                    met[h] += a[h].norm_sqr() as f64;
                }
            }
        }
        let mut b = 0;
        for h in 1..4 {
            if met[h] > met[b] {
                b = h;
            }
        }
        let second = (0..4)
            .filter(|&h| h != b)
            .map(|h| met[h])
            .fold(0.0, f64::max);
        let m = if en > 0.0 { met[b] / (64.0 * en) } else { 0.0 };
        // noise alone gives about 1/64; below this a wrong word becomes likely
        if m > 0.1 && met[b] > 4.0 * second {
            const T: [&str; 4] = [
                "NAK, datagram not complete",
                "NAK, datagram complete",
                "ACK, datagram not complete",
                "ACK, datagram complete",
            ];
            let s = format!(
                "bits {}{}: {}{}",
                (b >> 1) & 1,
                b & 1,
                T[b],
                if b == 3 {
                    " (from the data sender: LDL_EOM, end of the datagram)"
                } else {
                    ""
                }
            );
            self.emit(4, "LDL_ACK", s, true, Vec::new());
            self.finish(d0 + (N_DATA4 * SPS) as f64, true);
        } else {
            // a TLC/AGC sequence of another burst (BW0, BW1), or noise
            self.finish(0.0, false);
        }
        true
    }

    fn progress_bw2(&mut self) -> bool {
        let d0 = self.pend.t + ((N_TLC2 + N_PRE2) * SPS) as f64;
        let ft = self.pend.ft;
        let pn = bw2_pn(ft, N_PRE2 + 960 * 24);
        loop {
            if self.pend.stage == 1 {
                // after 3, 6 or 12 packets: the end of the forward transmission, or known symbols go on
                let np = self.pend.packets;
                let nx = d0 + (960 * np * SPS) as f64;
                if !self.have(nx + 48.0 * SPS as f64) {
                    return false;
                }
                let (mut c, mut e) = (Cf::default(), 0.0f64);
                for i in 32..48 {
                    let v = self.at(nx + (i * SPS) as f64);
                    c += v * psk8(pn[N_PRE2 + 960 * np + i]).conj();
                    e += v.norm_sqr() as f64;
                }
                self.pend.stage = 0;
                if e <= 0.0 || c.norm_sqr() as f64 / (16.0 * e) < 0.3 {
                    break;
                }
            }
            let k = self.pend.packets;
            let p_end = d0 + (960 * (k + 1) * SPS) as f64;
            if !self.have(p_end) {
                return false;
            }
            // the channel from the 16 known symbols of each frame, interpolated over the 32 data symbols
            let mut soft = Vec::with_capacity(1920);
            for fr in 0..20 {
                let i0 = 960 * k + 48 * fr;
                let fp = d0 + (i0 * SPS) as f64;
                let mut hk = Cf::default();
                for i in 32..48 {
                    hk += self.at(fp + (i * SPS) as f64) * psk8(pn[N_PRE2 + i0 + i]).conj();
                }
                hk /= 16.0;
                // the frequency from the phase change between known blocks (20 ms)
                let dph = (hk * self.pend.h_known_prev.conj()).arg() as f64;
                let here = fp + 40.0 * SPS as f64;
                let h_prev = self.pend.h_known_prev;
                self.set_cfo(self.cfo + 0.2 * dph / (2.0 * PI * 0.02), here);
                let nz: f64 = (32..48)
                    .map(|i| {
                        (self.at(fp + (i * SPS) as f64) - hk * psk8(pn[N_PRE2 + i0 + i])).norm_sqr()
                            as f64
                    })
                    .sum();
                self.pend.noise = 0.8 * self.pend.noise + 0.2 * (nz / 16.0).max(1e-9);
                for i in 0..32 {
                    let u = (i as f32 + 8.5) / 48.0;
                    let hc = h_prev * (1.0 - u) + hk * u;
                    let z = self.at(fp + (i * SPS) as f64) * psk8(pn[N_PRE2 + i0 + i]).conj();
                    let mut b0 = [1e30f32; 3];
                    let mut b1 = [1e30f32; 3];
                    for mm in 0..8u32 {
                        let dd = (z - hc * psk8(bw2_label(mm, ft))).norm_sqr();
                        for j in 0..3 {
                            if (mm >> (2 - j)) & 1 == 1 {
                                b1[j] = b1[j].min(dd);
                            } else {
                                b0[j] = b0[j].min(dd);
                            }
                        }
                    }
                    for j in 0..3 {
                        soft.push(((b1[j] - b0[j]) / self.pend.noise as f32).clamp(-50.0, 50.0));
                    }
                }
                self.pend.h_known_prev = hk;
            }
            let mut s4 = vec![0.0f32; 4 * 1920];
            for i in 0..1920 {
                s4[4 * i + (ft % 4) as usize] = soft[i];
            }
            let d = viterbi(&CODE8, &s4, false);
            let ok =
                d.len() == 1920 && crc_bits(&d[..1881], CRC32, 32) as u64 == get_bits(&d, 1881, 32);
            self.pend.packets += 1;
            let np = self.pend.packets;
            if ok {
                self.pend.good += 1;
                let data: Vec<u8> = (0..HDL_PAYLOAD_BYTES)
                    .map(|i| get_bits(&d, 8 * i, 8) as u8)
                    .collect();
                let seq = get_bits(&d, 1864, 17) as u32;
                let mut shown = data.clone();
                if (seq >> 16) & 1 == 1 {
                    shown.truncate((seq & 0x1FF) as usize);
                }
                let t = format!(
                    "packet {np} (forward transmission {ft}), {}: {}",
                    seq_text(seq),
                    bytes_text(&shown)
                );
                self.emit(2, "HDL_DATA", t, true, shown);
                self.reassemble(0, seq, data);
            } else if self.pend.snr >= 3.0 {
                self.emit(
                    2,
                    "HDL_DATA",
                    format!("packet {np} (forward transmission {ft}): CRC bad"),
                    false,
                    Vec::new(),
                );
            }
            if np == 24 {
                break;
            }
            if np == 3 || np == 6 || np == 12 {
                self.pend.stage = 1;
            }
        }
        let (np, good) = (self.pend.packets, self.pend.good);
        let t = format!("forward transmission {ft}: {np} packets, {good} with a good CRC");
        self.emit(2, "HDL_DATA", t, good > 0, Vec::new());
        if good > 0 {
            self.good -= 1; // the summary is not a PDU of its own
        }
        self.finish(d0 + (960 * np * SPS) as f64, true);
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bw1_pdus() {
        let v = tm_pdu(0, 2, (5 << 5) | 3, (17 << 5) | 3, 7);
        let p = bw1_parse(v);
        assert!(p.crc_ok && p.typ == "TM_REQUEST", "{p:?}");
        assert!(p.text.contains("LDL 64 bytes"), "{}", p.text);
        assert!(bw1_parse(hdl_ack_pdu(0b101)).crc_ok);
        assert!(bw1_parse(hdl_eom_pdu()).crc_ok);
        let mut s: Vec<f32> = bw1_encode(v)
            .iter()
            .map(|&b| if b != 0 { -1.0 } else { 1.0 })
            .collect();
        s[10] = -s[10];
        s[90] = -s[90];
        assert_eq!(bw1_decode(&s), v);
        assert!(bw3_decodable(64) && bw3_decodable(128));
    }
}
