// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! NFC / RFID physical layer and receiver. Reader (PCD) frames: the field envelope is tracked and a pause is a sharp dip; Type A
//! pauses sit on a half-etu grid (modified Miller), ISO/IEC 15693 pauses are sparse (1 of 4 pulse position). Tag (PICC)
//! answers: the 847.5 kHz (14443) or 423.75 kHz (15693) subcarrier is mixed down, low-passed and Manchester-decoded. Then the
//! protocol layer, a tag table and NDEF. Receive only. Port of core/src/nfc/nfc_rx.cpp and nfc_engine.cpp.

use super::proto::{self, AKind};
use onair_core::{
    Complex32, Decode, Error, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use std::f64::consts::PI;

pub const FC: f64 = 13.56e6;
/// Type A / B load-modulation subcarrier.
pub const SUB_A: f64 = FC / 16.0;
/// ISO 15693 single subcarrier.
pub const SUB_V: f64 = FC / 32.0;
/// One bit (elementary time unit), seconds.
pub const ETU: f64 = 128.0 / FC;

/// A gap of this many etu ends a burst (more than an ISO 15693 Manchester gap).
const IDLE_ETU: f64 = 6.0;
/// The same for an ISO 15693 reader frame (pauses up to 14 etu apart).
const IDLE_ETU_SPARSE: f64 = 18.0;
/// Below this the carrier is not there.
const MIN_FIELD: f32 = 0.003;
/// Envelope below this fraction of the field: a pause.
const PAUSE_FRAC: f32 = 0.4;
const TAG_MAX: usize = 64;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Proto {
    TypeA,
    V15693,
}

/// One recovered frame as bytes, before the protocol layer names it.
#[derive(Clone, Debug, PartialEq)]
pub struct RawFrame {
    pub proto: Proto,
    pub from_reader: bool,
    pub bits: usize,
    pub parity_ok: bool,
    pub bytes: Vec<u8>,
    pub time_sec: f64,
    pub level_db: f32,
}

/// Bits, least significant first, with an odd parity bit after each byte (a 7-bit short frame has none).
pub fn bytes_to_bits(bytes: &[u8], bits: usize) -> Vec<u8> {
    if bits == 7 && bytes.len() == 1 {
        return (0..7).map(|i| (bytes[0] >> i) & 1).collect();
    }
    let mut out = Vec::with_capacity(bytes.len() * 9);
    for &b in bytes {
        for i in 0..8 {
            out.push((b >> i) & 1);
        }
        out.push(u8::from(b.count_ones() % 2 == 0));
    }
    out
}

/// Bytes from 9-bit groups (or one 7-bit short frame); the bit count and whether every parity bit was right.
pub fn bits_to_bytes(bits: &[u8]) -> (Vec<u8>, usize, bool) {
    if bits.len() == 7 {
        let b = bits.iter().enumerate().fold(0u8, |a, (i, &x)| a | (x << i));
        return (vec![b], 7, true);
    }
    let mut ok = true;
    let mut out = Vec::with_capacity(bits.len() / 9);
    for g in bits.chunks_exact(9) {
        let b = g[..8]
            .iter()
            .enumerate()
            .fold(0u8, |a, (i, &x)| a | (x << i));
        if (b.count_ones() + g[8] as u32).is_multiple_of(2) {
            ok = false;
        }
        out.push(b);
    }
    let n = out.len() * 8;
    (out, n, ok)
}

/// Modified Miller symbols (0 = Y, 1 = X, 2 = Z) of a reader frame, with the start and the end of communication.
pub fn bytes_to_miller(bytes: &[u8], bits: usize) -> Vec<u8> {
    let mut seq = vec![2];
    let mut prev = 0;
    for b in bytes_to_bits(bytes, bits) {
        if b == 1 {
            seq.push(1);
            prev = 1;
        } else {
            seq.push(if prev == 1 { 0 } else { 2 });
            prev = 0;
        }
    }
    seq.push(if prev == 1 { 0 } else { 2 });
    seq.push(0);
    seq
}

/// The run of a subcarrier envelope as Manchester bits (subcarrier in the first half: 1), after a full-on start etu; and how
/// clearly the halves differ (0..1).
fn manchester_bits(e: &[f32], sp_etu: f64) -> (Vec<u8>, f32) {
    let peak = e.iter().fold(0f32, |a, &v| a.max(v));
    if peak <= 0.0 || sp_etu < 2.0 {
        return (Vec::new(), 0.0);
    }
    let th = peak * 0.3;
    let sum = |a: usize, b: usize| -> f64 {
        e[a.min(e.len())..b.min(e.len())]
            .iter()
            .map(|&v| v as f64)
            .sum()
    };
    let mut start = e.iter().position(|&v| v >= th).unwrap_or(e.len());
    {
        let h = (start as f64 + sp_etu / 2.0) as usize;
        let (first, second) = (sum(start, h), sum(h, (start as f64 + sp_etu) as usize));
        let on = th as f64 * (sp_etu / 2.0) * 0.5;
        if first > on && second > on {
            start += sp_etu as usize; // the start of frame
        }
    }
    let mut bits = Vec::new();
    let (mut c_sum, mut c_n) = (0f64, 0);
    let mut c = start as f64;
    while c + sp_etu <= e.len() as f64 {
        let h = (c + sp_etu / 2.0) as usize;
        let (first, second) = (sum(c as usize, h), sum(h, (c + sp_etu) as usize));
        let low = th as f64 * sp_etu * 0.25;
        if first < low && second < low {
            break; // end of frame: no subcarrier in either half
        }
        bits.push(u8::from(first > second));
        c_sum += (first - second).abs() / (first + second + 1e-12);
        c_n += 1;
        c += sp_etu;
    }
    let contrast = if c_n > 0 {
        (c_sum / c_n as f64) as f32
    } else {
        0.0
    };
    (bits, contrast)
}

/// Does a decoded Type A tag answer have the shape of one? (Noise and pause leakage decode to a byte or two.)
fn tag_frame_plausible(b: &[u8], parity_ok: bool, parity_errors: usize) -> bool {
    match b.len() {
        0 => false,
        n if n >= 3 && proto::crc_a_ok(b) => true,
        5 => b.iter().fold(0, |a, &v| a ^ v) == 0,
        2 => parity_ok && (b[0] >> 6) != 3 && b[0] & 0x20 == 0 && b[1] & 0xF0 == 0,
        n if n <= 4 => false,
        n => parity_ok || (n >= 8 && parity_errors <= (n / 16).max(1)),
    }
}

fn db(lin: f32) -> f32 {
    if lin > 0.0 {
        20.0 * lin.log10()
    } else {
        -200.0
    }
}

/// One captured burst: the frames in it.
#[allow(clippy::too_many_arguments)]
fn decode_burst(
    fs: f64,
    env: &[f32],
    sub_a: &[f32],
    sub_v: &[f32],
    t0: f64,
    field: f32,
    noise_a: f32,
    noise_v: f32,
) -> Option<RawFrame> {
    let sp = fs * ETU;
    if sp < 4.0 || field < MIN_FIELD {
        return None;
    }
    let pk_a = sub_a.iter().fold(0f32, |a, &v| a.max(v));
    let pk_v = sub_v.iter().fold(0f32, |a, &v| a.max(v));
    let env_min = env.iter().fold(field, |a, &v| a.min(v));
    let has_pause = env_min < field * PAUSE_FRAC;
    let frame = |proto, from_reader, bits, parity_ok, bytes, level| RawFrame {
        proto,
        from_reader,
        bits,
        parity_ok,
        bytes,
        time_sec: t0,
        level_db: db(level),
    };
    if !has_pause {
        // a tag answer: it must stand clear of the detectors' own noise
        let gate_a = (field * 0.05).max(noise_a * 10.0);
        let gate_v = (field * 0.05).max(noise_v * 10.0);
        if pk_a > gate_a && pk_a >= pk_v {
            let (bits, contrast) = manchester_bits(sub_a, sp);
            let (bytes, nb, par) = bits_to_bytes(&bits);
            let perr = bits
                .chunks_exact(9)
                .filter(|g| g.iter().map(|&x| x as u32).sum::<u32>() % 2 == 0)
                .count();
            if contrast < 0.2 || !tag_frame_plausible(&bytes, par, perr) {
                return None;
            }
            return Some(frame(Proto::TypeA, false, nb, par, bytes, pk_a));
        } else if pk_v > gate_v {
            // ISO 15693 high data rate: 4 etu a bit, no parity
            let (bits, contrast) = manchester_bits(sub_v, sp * 4.0);
            let bytes: Vec<u8> = bits
                .chunks_exact(8)
                .map(|g| g.iter().enumerate().fold(0u8, |a, (k, &x)| a | (x << k)))
                .collect();
            if contrast < 0.2 || bytes.len() < 3 {
                return None;
            }
            let n = bytes.len() * 8;
            return Some(frame(Proto::V15693, false, n, true, bytes, pk_v));
        }
        return None;
    }
    // a reader burst: the pauses
    let th = field * PAUSE_FRAC;
    let mut pauses: Vec<usize> = Vec::new();
    let (mut below, mut start) = (false, 0);
    for (i, &v) in env.iter().enumerate() {
        if v < th && !below {
            below = true;
            start = i;
        } else if v >= th && below {
            below = false;
            pauses.push((start + i) / 2);
        }
    }
    if pauses.is_empty() {
        return None;
    }
    if pauses.len() >= 2 {
        let mean_gap = (pauses[pauses.len() - 1] - pauses[0]) as f64 / (pauses.len() - 1) as f64;
        if mean_gap > sp * 4.0 {
            // ISO 15693 1 of 4: a symbol is 8 etu; the pause position in it carries 2 bits. The first pause starts the grid
            // (the C++ took it as the first data symbol, which lost two bits; here it is a start pause one symbol ahead)
            let sym = sp * 8.0;
            let sof = pauses[0] as f64;
            let mut bits = Vec::new();
            let mut c = sof + sym;
            while c + sym <= env.len() as f64 {
                let mut best = -1.0;
                for &p in &pauses {
                    let p = p as f64;
                    if p >= c - sp && p < c + sym {
                        best = p - c;
                    }
                }
                if best < 0.0 {
                    break;
                }
                let slot = ((best - sp) / (sp * 2.0)).round().clamp(0.0, 3.0) as u8;
                bits.push(slot & 1);
                bits.push((slot >> 1) & 1);
                c += sym;
            }
            let bytes: Vec<u8> = bits
                .chunks_exact(8)
                .map(|g| g.iter().enumerate().fold(0u8, |a, (k, &x)| a | (x << k)))
                .collect();
            if bytes.is_empty() {
                return None;
            }
            let n = bytes.len() * 8;
            return Some(frame(Proto::V15693, true, n, true, bytes, field));
        }
    }
    // Type A: every pause sits on the half-etu grid from the first one (whole etu: Z, half: X); the last ends the frame
    let c0 = pauses[0] as f64;
    let mut half: Vec<i64> = Vec::new();
    let mut on_grid = true;
    for &p in &pauses[1..] {
        let h = 2.0 * (p as f64 - c0) / sp;
        let hi = h.round() as i64;
        if (h - hi as f64).abs() > 0.45 {
            on_grid = false;
        }
        if hi > 0 && half.last() != Some(&hi) {
            half.push(hi);
        }
    }
    let last = *half.last()?;
    if last > 2 * 4096 {
        return None;
    }
    let data_etus = if last % 2 == 0 {
        last / 2 - 1
    } else {
        (last - 1) / 2
    };
    if data_etus < 7 {
        return None;
    }
    let mut bits = vec![0u8; data_etus as usize];
    let mut legal = on_grid;
    for &h in &half {
        let etu = h / 2;
        if h % 2 == 1 {
            if (1..=data_etus).contains(&etu) {
                bits[etu as usize - 1] = 1;
            }
        } else if (2..=data_etus).contains(&etu) && bits[etu as usize - 2] == 1 {
            legal = false; // a Z straight after an X cannot happen
        }
    }
    let mut use_bits = bits.clone();
    if use_bits.len() != 7 && !use_bits.len().is_multiple_of(9) {
        use_bits.truncate(use_bits.len() / 9 * 9);
    }
    let (bytes, nb, par) = bits_to_bytes(&use_bits);
    if bytes.is_empty() || (!par && bytes.len() <= 2) {
        return None;
    }
    let ok = par && legal && use_bits.len() == bits.len();
    Some(frame(Proto::TypeA, true, nb, ok, bytes, field))
}

/// The streaming demodulator: bursts of activity (a pause or a subcarrier) are captured and decoded when they end.
#[derive(Clone, Debug)]
pub struct Demod {
    fs: f64,
    field: f64,
    noise_a: f64,
    noise_v: f64,
    ph_a: f64,
    ph_v: f64,
    lp_a: [Complex32; 3],
    lp_v: [Complex32; 3],
    alpha_a: f32,
    alpha_v: f32,
    env: Vec<f32>,
    sub_a: Vec<f32>,
    sub_v: Vec<f32>,
    in_burst: bool,
    idle_run: usize,
    burst_time: f64,
    n: u64,
    /// Pauses in this burst: the count, where the first started, whether the samples before were a pause, and whether
    /// they are sparse (ISO 15693 pulse position: up to 14 etu apart, so the burst must wait longer before it ends).
    pauses: u32,
    first_pause: usize,
    was_pause: bool,
    sparse: bool,
}

impl Demod {
    pub fn new(fs: f64) -> Demod {
        let a = |fc: f64| (1.0 - (-2.0 * PI * fc / fs).exp()) as f32;
        Demod {
            fs,
            field: 0.0,
            noise_a: 0.0,
            noise_v: 0.0,
            ph_a: 0.0,
            ph_v: 0.0,
            lp_a: [Complex32::default(); 3],
            lp_v: [Complex32::default(); 3],
            alpha_a: a(160e3),
            alpha_v: a(55e3),
            env: Vec::new(),
            sub_a: Vec::new(),
            sub_v: Vec::new(),
            in_burst: false,
            idle_run: 0,
            burst_time: 0.0,
            n: 0,
            pauses: 0,
            first_pause: 0,
            was_pause: false,
            sparse: false,
        }
    }

    pub fn field(&self) -> f32 {
        self.field as f32
    }

    pub fn time(&self) -> f64 {
        self.n as f64 / self.fs
    }

    fn end_burst(&mut self) -> Option<RawFrame> {
        self.in_burst = false;
        self.idle_run = 0;
        decode_burst(
            self.fs,
            &self.env,
            &self.sub_a,
            &self.sub_v,
            self.burst_time,
            self.field as f32,
            self.noise_a as f32,
            self.noise_v as f32,
        )
    }

    /// One sample; a frame when a burst ends.
    pub fn feed(&mut self, x: Complex32) -> Option<RawFrame> {
        let x = if x.re.is_finite() && x.im.is_finite() {
            x
        } else {
            Complex32::default()
        };
        let mag = x.norm();
        let m = mag as f64;
        self.field += (m - self.field) * if m > self.field { 0.05 } else { 0.0005 };
        let rot = |ph: f64| Complex32::new(ph.cos() as f32, ph.sin() as f32);
        let (ra, rv) = (rot(self.ph_a), rot(self.ph_v));
        self.ph_a -= 2.0 * PI * SUB_A / self.fs;
        if self.ph_a < -PI {
            self.ph_a += 2.0 * PI;
        }
        self.ph_v -= 2.0 * PI * SUB_V / self.fs;
        if self.ph_v < -PI {
            self.ph_v += 2.0 * PI;
        }
        let mut ya = x * ra;
        for k in 0..3 {
            self.lp_a[k] += (ya - self.lp_a[k]) * self.alpha_a;
            ya = self.lp_a[k];
        }
        let mut yv = x * rv;
        for k in 0..3 {
            self.lp_v[k] += (yv - self.lp_v[k]) * self.alpha_v;
            yv = self.lp_v[k];
        }
        let (sa, sv) = (ya.norm() as f64, yv.norm() as f64);
        let pause = self.field > 1e-6 && mag < self.field as f32 * PAUSE_FRAC;
        if self.field > 1e-6 {
            // the detectors' own noise: follows a fall at once and a rise slowly
            if self.noise_a == 0.0 {
                self.noise_a = sa;
                self.noise_v = sv;
            }
            self.noise_a += (sa - self.noise_a) * if sa < self.noise_a { 0.01 } else { 0.0002 };
            self.noise_v += (sv - self.noise_v) * if sv < self.noise_v { 0.01 } else { 0.0002 };
        }
        let subc = sa > (self.field * 0.05).max(self.noise_a * 4.0)
            || sv > (self.field * 0.05).max(self.noise_v * 4.0);
        let active = pause || subc;
        let t = self.time();
        self.n += 1;
        if active {
            if !self.in_burst {
                self.in_burst = true;
                self.env.clear();
                self.sub_a.clear();
                self.sub_v.clear();
                self.burst_time = t;
                self.pauses = 0;
                self.was_pause = false;
                self.sparse = false;
            }
            self.idle_run = 0;
        }
        if self.in_burst && pause && !self.was_pause {
            if self.pauses == 0 {
                self.first_pause = self.env.len();
            } else if self.pauses == 1 {
                self.sparse = (self.env.len() - self.first_pause) as f64 > 4.0 * self.fs * ETU;
            }
            self.pauses += 1;
        }
        self.was_pause = pause;
        if self.in_burst {
            self.env.push(mag);
            self.sub_a.push(sa as f32);
            self.sub_v.push(sv as f32);
            if !active {
                self.idle_run += 1;
                // one pause so far may be the start pause of an ISO 15693 frame (its first symbol is up to 14 etu on)
                let idle = if self.sparse || self.pauses == 1 {
                    IDLE_ETU_SPARSE
                } else {
                    IDLE_ETU
                };
                if self.idle_run as f64 > idle * self.fs * ETU {
                    return self.end_burst();
                }
            }
            if self.env.len() as f64 > self.fs * 0.02 {
                return self.end_burst(); // a 20 ms cap
            }
        }
        None
    }
}

#[derive(Clone, Debug, Default)]
struct Tag {
    uid: String,
    typ: String,
    atqa: Option<u16>,
    sak: Option<u8>,
    ats: String,
    ndef: String,
    seen: u64,
    last: f64,
}

pub struct NfcReceiver {
    mode: ModeId,
    rate: f64,
    demod: Demod,
    tags: Vec<Tag>,
    /// The tag being assembled from the current anticollision / select exchange.
    build: Tag,
    uid_acc: Vec<u8>,
    sel_acc: Vec<u8>,
    crypto: bool,
    ok: u64,
    bad: u64,
    level_db: f32,
    last_good: f64,
    changed: bool,
}

fn hex(b: &[u8]) -> String {
    b.iter().map(|v| format!("{v:02X}")).collect()
}

impl NfcReceiver {
    pub fn new(mode: ModeId, rate: f64) -> NfcReceiver {
        NfcReceiver {
            mode,
            rate,
            demod: Demod::new(rate),
            tags: Vec::new(),
            build: Tag::default(),
            uid_acc: Vec::new(),
            sel_acc: Vec::new(),
            crypto: false,
            ok: 0,
            bad: 0,
            level_db: -200.0,
            last_good: -1e9,
            changed: true,
        }
    }

    fn upsert(&mut self, t: Tag) {
        if t.uid.is_empty() {
            return;
        }
        if let Some(e) = self.tags.iter_mut().find(|e| e.uid == t.uid) {
            e.last = t.last;
            e.seen += 1;
            if t.atqa.is_some() {
                e.atqa = t.atqa;
            }
            if t.sak.is_some() {
                e.sak = t.sak;
            }
            if !t.typ.is_empty() {
                e.typ = t.typ;
            }
            if !t.ats.is_empty() {
                e.ats = t.ats;
            }
            if !t.ndef.is_empty() {
                e.ndef = t.ndef;
            }
        } else {
            if self.tags.len() >= TAG_MAX {
                self.tags.remove(0);
            }
            self.tags.push(Tag { seen: 1, ..t });
        }
        self.changed = true;
    }

    fn on_frame(&mut self, f: RawFrame, out: &mut RxOutput) {
        let t = f.time_sec;
        let dir = if f.from_reader { "reader" } else { "tag" };
        let mut fields: Vec<(String, String)> = Vec::new();
        let (protocol, note, good);
        let b = &f.bytes;
        let type_b = if f.proto == Proto::TypeA && b.len() >= 3 && proto::crc_b_ok(b) {
            let tb = proto::parse_type_b(b, f.from_reader);
            tb.valid.then_some(tb)
        } else {
            None
        };
        if let Some(tb) = type_b {
            // REQB / ATQB (the bytes come through the Type A physical layer, as in the C++)
            protocol = "ISO 14443-B";
            note = tb.note.clone();
            good = f.parity_ok;
            if good && tb.is_atqb && tb.pupi.len() == 4 {
                fields.push(("pupi".into(), hex(&tb.pupi)));
                fields.push(("application_data".into(), hex(&tb.app_data)));
                self.upsert(Tag {
                    uid: hex(&tb.pupi),
                    typ: "ISO 14443-B".into(),
                    last: t,
                    ..Default::default()
                });
            }
            if tb.is_reqb {
                fields.push(("afi".into(), format!("0x{:02X}", tb.afi)));
                fields.push(("slots".into(), tb.slots.to_string()));
            }
        } else if f.proto == Proto::TypeA {
            protocol = "ISO 14443-A";
            let a = proto::parse_type_a(b, f.bits, f.from_reader);
            let wake = matches!(
                a.kind,
                AKind::Reqa | AKind::Wupa | AKind::Hlta | AKind::AnticollReq | AKind::SelectReq
            );
            if wake {
                self.crypto = false;
            }
            let mut n = a.note.clone();
            let mut ok = f.parity_ok && (!a.crc_present || a.crc_ok);
            if matches!(a.kind, AKind::AnticollResp | AKind::SelectReq) && !a.bcc_ok {
                ok = false;
            }
            if f.from_reader && b.len() == 4 && (b[0] == 0x60 || b[0] == 0x61) && a.crc_ok {
                self.crypto = true;
            } else if self.crypto && !wake && !(a.crc_present && a.crc_ok) {
                // MIFARE Classic Crypto1: named, never decoded
                n = "encrypted (MIFARE Classic Crypto1), not decoded".into();
            }
            good = ok;
            if good {
                self.handle_a(&a, t, &mut fields);
            }
            note = n;
        } else {
            protocol = "ISO 15693";
            let v = proto::parse_vicinity(b, f.from_reader);
            note = if v.note.is_empty() {
                "ISO 15693 frame".into()
            } else {
                v.note.clone()
            };
            good = v.crc_ok;
            if good && !f.from_reader && v.uid.len() == 8 {
                let mf = proto::vicinity_manufacturer(v.manufacturer);
                fields.push(("uid".into(), hex(&v.uid)));
                if !mf.is_empty() {
                    fields.push(("manufacturer".into(), mf.into()));
                }
                if let Some(d) = v.dsfid {
                    fields.push(("dsfid".into(), format!("0x{d:02X}")));
                }
                self.upsert(Tag {
                    uid: hex(&v.uid),
                    typ: if mf.is_empty() {
                        "ISO 15693".into()
                    } else {
                        format!("ISO 15693 ({mf})")
                    },
                    last: t,
                    ..Default::default()
                });
            }
        }
        if !good {
            self.bad += 1;
            return;
        }
        self.ok += 1;
        self.last_good = t;
        self.level_db = f.level_db;
        let mut d = Decode::new(self.mode, format!("{protocol} {dir}: {note}: {}", hex(b)))
            .field("protocol", protocol)
            .field("direction", dir)
            .field("frame", &note)
            .field("bits", f.bits);
        for (k, v) in &fields {
            d = d.field(k, v);
        }
        d = d
            .field("level_db", format!("{:.1}", f.level_db))
            .field("time_s", format!("{t:.6}"))
            .field("hex", hex(b));
        out.decodes.push(d);
        self.changed = true;
    }

    fn handle_a(&mut self, a: &proto::TypeA, t: f64, fields: &mut Vec<(String, String)>) {
        if a.from_reader {
            if matches!(a.kind, AKind::Reqa | AKind::Wupa) {
                self.build = Tag {
                    ..Default::default()
                };
                self.uid_acc.clear();
                self.sel_acc.clear();
            }
            // the reader's SELECT names the tag too
            if a.kind == AKind::SelectReq && a.crc_ok && a.uid_part.len() == 4 {
                if a.cascade_level == 1 {
                    self.sel_acc.clear();
                }
                if a.cascade_tag {
                    self.sel_acc.extend_from_slice(&a.uid_part[1..]);
                } else {
                    self.sel_acc.extend_from_slice(&a.uid_part);
                    let uid = hex(&self.sel_acc);
                    fields.push(("uid".into(), uid.clone()));
                    self.upsert(Tag {
                        uid,
                        typ: "ISO 14443-A".into(),
                        last: t,
                        ..Default::default()
                    });
                    self.sel_acc.clear();
                }
            }
            return;
        }
        match a.kind {
            AKind::Atqa => {
                self.build.atqa = Some(a.atqa);
                fields.push(("atqa".into(), format!("0x{:04X}", a.atqa)));
                fields.push((
                    "uid_bytes".into(),
                    proto::atqa_uid_bytes(a.atqa).to_string(),
                ));
            }
            AKind::AnticollResp => {
                if a.cascade_tag {
                    self.uid_acc.extend_from_slice(&a.uid_part[1..]);
                } else {
                    self.uid_acc.extend_from_slice(&a.uid_part);
                }
                self.uid_acc.truncate(10);
                fields.push(("uid_part".into(), hex(&a.uid_part)));
            }
            AKind::Sak => {
                self.build.sak = Some(a.sak);
                self.build.typ = if a.iso14443_4 {
                    "ISO 14443-A (ISO 14443-4)"
                } else {
                    "ISO 14443-A"
                }
                .into();
                self.build.uid = hex(&self.uid_acc);
                self.build.last = t;
                fields.push(("sak".into(), format!("0x{:02X}", a.sak)));
                if !self.build.uid.is_empty() {
                    fields.push(("uid".into(), self.build.uid.clone()));
                    self.upsert(self.build.clone());
                }
            }
            AKind::Ats => {
                self.build.ats = hex(&a.historical);
                fields.push(("ats".into(), self.build.ats.clone()));
                if !self.build.uid.is_empty() {
                    self.upsert(self.build.clone());
                }
            }
            AKind::Apdu if a.raw.len() >= 16 => {
                // a Type 2 READ answer: 16 bytes of tag memory, maybe an NDEF message
                let mem = &a.raw[..a.raw.len() - if a.crc_present { 2 } else { 0 }];
                if let Some(recs) = proto::parse_type2_ndef(mem) {
                    let mut text = Vec::new();
                    for (i, r) in recs.iter().enumerate() {
                        let v = if !r.uri.is_empty() {
                            fields.push((format!("ndef_{}_uri", i + 1), r.uri.clone()));
                            r.uri.clone()
                        } else if r.typ == "T" {
                            fields.push((format!("ndef_{}_text", i + 1), r.text.clone()));
                            fields.push((format!("ndef_{}_lang", i + 1), r.lang.clone()));
                            r.text.clone()
                        } else {
                            fields.push((format!("ndef_{}_type", i + 1), r.typ.clone()));
                            format!("type {}", r.typ)
                        };
                        text.push(v);
                    }
                    self.build.ndef = text.join("; ");
                    self.build.last = t;
                    if !self.build.uid.is_empty() {
                        self.upsert(self.build.clone());
                    }
                }
            }
            _ => {}
        }
    }

    fn tables(&self, out: &mut RxOutput) {
        let col = |v: &[&str]| v.iter().map(|s| s.to_string()).collect::<Vec<_>>();
        out.tables.push(TableOut {
            key: "tags".into(),
            title: "NFC / RFID tags".into(),
            columns: col(&[
                "UID", "Type", "ATQA", "SAK", "ATS", "NDEF", "Seen", "Last s",
            ]),
            rows: self
                .tags
                .iter()
                .map(|t| {
                    vec![
                        t.uid.clone(),
                        t.typ.clone(),
                        t.atqa.map_or(String::new(), |v| format!("0x{v:04X}")),
                        t.sak.map_or(String::new(), |v| format!("0x{v:02X}")),
                        t.ats.clone(),
                        t.ndef.clone(),
                        t.seen.to_string(),
                        format!("{:.3}", t.last),
                    ]
                })
                .collect(),
        });
    }
}

impl Receiver for NfcReceiver {
    fn mode(&self) -> ModeId {
        self.mode
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if self.rate.is_nan() || self.rate < super::MIN_RATE {
            return;
        }
        for &x in iq {
            if let Some(f) = self.demod.feed(x) {
                self.on_frame(f, out);
            }
        }
        if self.changed {
            self.changed = false;
            self.tables(out);
        }
    }

    fn status(&self) -> RxStatus {
        let field = self.demod.field();
        RxStatus {
            locked: self.demod.time() - self.last_good < 2.0,
            level_db: if self.ok > 0 {
                self.level_db
            } else {
                db(field)
            },
            snr_db: None,
            text: if self.rate.is_nan() || self.rate < super::MIN_RATE {
                "needs at least 2 Msps".into()
            } else if field < MIN_FIELD {
                "no 13.56 MHz field".into()
            } else {
                format!(
                    "field {:.1} dB; {} frames, {} failed checks, {} tags",
                    db(field),
                    self.ok,
                    self.bad,
                    self.tags.len()
                )
            },
            decodes: self.ok,
        }
    }

    fn reset(&mut self) {
        self.demod = Demod::new(self.rate);
        self.build = Tag::default();
        self.uid_acc.clear();
        self.sel_acc.clear();
        self.crypto = false;
        self.changed = true;
    }

    fn params(&self) -> Vec<Param> {
        vec![Param::bool("clear", "Clear the tag list", false)]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match (key, value) {
            ("clear", "true") => {
                self.tags.clear();
                self.ok = 0;
                self.bad = 0;
                self.changed = true;
                Ok(())
            }
            ("clear", "false") => Ok(()),
            ("clear", _) => Err(Error::Format(format!("\"{value}\": not true or false"))),
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }

    fn set_tuning(&mut self, _center: f64, _offset: f64) {}
}
