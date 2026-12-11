// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Lightning position: the packet format between stations, its HMAC-SHA256 authentication and the replay guard.
//! Port of core/src/sferics/ltpos_net.cpp.
//!
//! `[4 "OALP"][u8 version 1][u8 type][u32 station][u32 seq][i64 send ns][station header][body][16 bytes HMAC-SHA256]`,
//! little endian. Station header: i32 lat 1e-7 deg, i32 lon, i16 alt m, u8 time source, u8 flags, u32 clock sigma ns.
//! Type 1 detections (u8 count, 32-byte records), 2 reference, 3 hello (name, at most 24 bytes). The key is SHA-256
//! of the network key text.

use super::time::TimeSrc;
use hmac::{Hmac, KeyInit, Mac};
use sha2::{Digest, Sha256};
use std::collections::BTreeMap;

pub const MAX_PACKET: usize = 1200;
pub const MAX_DET_PER_PACKET: usize = 32;
const MAGIC: [u8; 4] = *b"OALP";
const VERSION: u8 = 1;
const MAC_LEN: usize = 16;
const HEAD: usize = 4 + 1 + 1 + 4 + 4 + 8;
const ST_HDR: usize = 4 + 4 + 2 + 1 + 1 + 4;
const DET_REC: usize = 32;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum PktType {
    #[default]
    Detections = 1,
    Reference = 2,
    Hello = 3,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct StationHdr {
    pub lat: f64,
    pub lon: f64,
    pub alt_m: f64,
    pub src: TimeSrc,
    /// Bit 0 position set by the user, bit 1 common-view clock in use.
    pub flags: u8,
    pub clock_sigma_ns: f64,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DetRec {
    pub utc_ns: i64,
    pub sigma_ns: f64,
    pub peak_db: f32,
    pub amp: f32,
    pub width_us: f32,
    pub rise_us: f32,
    pub freq_hz: f32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RefRec {
    pub ref_id: i32,
    pub anchor_ns: i64,
    pub sigma_ns: f64,
    pub snr_db: f32,
    pub baud: f64,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Packet {
    pub kind: PktType,
    pub station: u32,
    pub seq: u32,
    pub send_ns: i64,
    pub hdr: StationHdr,
    pub dets: Vec<DetRec>,
    pub reference: RefRec,
    pub name: String,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PktErr {
    Short,
    Magic,
    Version,
    Auth,
    Malformed,
}

/// SHA-256 of the key text.
pub fn network_key(text: &str) -> [u8; 32] {
    let mut o = [0u8; 32];
    o.copy_from_slice(&Sha256::digest(text.as_bytes()));
    o
}

/// FNV-1a of the name, never 0.
pub fn station_id_of(name: &str) -> u32 {
    let mut h: u32 = 2_166_136_261;
    for &c in name.as_bytes() {
        h ^= c as u32;
        h = h.wrapping_mul(16_777_619);
    }
    if h == 0 { 1 } else { h }
}

fn mac(key: &[u8], d: &[u8]) -> [u8; 32] {
    let mut o = [0u8; 32];
    if let Ok(mut m) = <Hmac<Sha256> as KeyInit>::new_from_slice(key) {
        m.update(d);
        o.copy_from_slice(&m.finalize().into_bytes());
    }
    o
}

fn sat32(v: f64) -> u32 {
    if !(v > 0.0) {
        0
    } else if v >= 4_294_967_295.0 {
        u32::MAX
    } else {
        v.round() as u32
    }
}
fn sat16(v: f64) -> i16 {
    if v.is_finite() {
        v.round().clamp(-32768.0, 32767.0) as i16
    } else {
        0
    }
}
fn satu16(v: f64) -> u16 {
    if v.is_finite() {
        v.round().clamp(0.0, 65535.0) as u16
    } else {
        0
    }
}

fn put_hdr(w: &mut Vec<u8>, h: &StationHdr) {
    let deg = |v: f64, lim: f64| {
        if v.is_finite() {
            (v.clamp(-lim, lim) * 1e7).round() as i32
        } else {
            0
        }
    };
    w.extend_from_slice(&deg(h.lat, 90.0).to_le_bytes());
    w.extend_from_slice(&deg(h.lon, 180.0).to_le_bytes());
    w.extend_from_slice(&sat16(h.alt_m).to_le_bytes());
    w.push(h.src as u8);
    w.push(h.flags);
    w.extend_from_slice(&sat32(h.clock_sigma_ns).to_le_bytes());
}

pub fn encode_packet(p: &Packet, key: &[u8]) -> Vec<u8> {
    let mut w = Vec::with_capacity(64);
    w.extend_from_slice(&MAGIC);
    w.push(VERSION);
    w.push(p.kind as u8);
    w.extend_from_slice(&p.station.to_le_bytes());
    w.extend_from_slice(&p.seq.to_le_bytes());
    w.extend_from_slice(&p.send_ns.to_le_bytes());
    put_hdr(&mut w, &p.hdr);
    match p.kind {
        PktType::Detections => {
            let n = p.dets.len().min(MAX_DET_PER_PACKET);
            w.push(n as u8);
            for d in &p.dets[..n] {
                w.extend_from_slice(&d.utc_ns.to_le_bytes());
                w.extend_from_slice(&sat32(d.sigma_ns).to_le_bytes());
                w.extend_from_slice(&sat16(d.peak_db as f64 * 100.0).to_le_bytes());
                w.extend_from_slice(&d.amp.to_le_bytes());
                w.extend_from_slice(&satu16(d.width_us as f64 * 10.0).to_le_bytes());
                w.extend_from_slice(&satu16(d.rise_us as f64 * 10.0).to_le_bytes());
                w.extend_from_slice(&sat16(d.freq_hz as f64 / 10.0).to_le_bytes());
                w.extend_from_slice(&[0u8; 8]);
            }
        }
        PktType::Reference => {
            w.push(p.reference.ref_id.clamp(0, 255) as u8);
            w.extend_from_slice(&p.reference.anchor_ns.to_le_bytes());
            w.extend_from_slice(&sat32(p.reference.sigma_ns).to_le_bytes());
            w.extend_from_slice(&sat16(p.reference.snr_db as f64 * 100.0).to_le_bytes());
            w.extend_from_slice(&(p.reference.baud as f32).to_le_bytes());
        }
        PktType::Hello => {
            let nm: Vec<u8> = p
                .name
                .bytes()
                .filter(|c| (0x20..=0x7e).contains(c))
                .take(24)
                .collect();
            w.push(nm.len() as u8);
            w.extend_from_slice(&nm);
        }
    }
    let m = mac(key, &w);
    w.extend_from_slice(&m[..MAC_LEN]);
    w
}

struct R<'a> {
    p: &'a [u8],
    i: usize,
    bad: bool,
}

impl R<'_> {
    fn take<const N: usize>(&mut self) -> [u8; N] {
        let mut o = [0u8; N];
        if self.i + N > self.p.len() {
            self.bad = true;
            return o;
        }
        o.copy_from_slice(&self.p[self.i..self.i + N]);
        self.i += N;
        o
    }
    fn u8(&mut self) -> u8 {
        self.take::<1>()[0]
    }
    fn u16(&mut self) -> u16 {
        u16::from_le_bytes(self.take())
    }
    fn i16(&mut self) -> i16 {
        i16::from_le_bytes(self.take())
    }
    fn u32(&mut self) -> u32 {
        u32::from_le_bytes(self.take())
    }
    fn i32(&mut self) -> i32 {
        i32::from_le_bytes(self.take())
    }
    fn i64(&mut self) -> i64 {
        i64::from_le_bytes(self.take())
    }
    fn f32(&mut self) -> f32 {
        f32::from_le_bytes(self.take())
    }
    fn left(&self) -> usize {
        self.p.len().saturating_sub(self.i)
    }
}

pub fn decode_packet(d: &[u8], key: &[u8]) -> Result<Packet, PktErr> {
    let n = d.len();
    if n < HEAD + ST_HDR + 1 + MAC_LEN {
        return Err(PktErr::Short);
    }
    if n > MAX_PACKET {
        return Err(PktErr::Malformed);
    }
    if d[..4] != MAGIC {
        return Err(PktErr::Magic);
    }
    if d[4] != VERSION {
        return Err(PktErr::Version);
    }
    let m = mac(key, &d[..n - MAC_LEN]);
    let diff = m[..MAC_LEN]
        .iter()
        .zip(&d[n - MAC_LEN..])
        .fold(0u8, |a, (x, y)| a | (x ^ y));
    if diff != 0 {
        return Err(PktErr::Auth);
    }
    let mut r = R {
        p: &d[..n - MAC_LEN],
        i: 5,
        bad: false,
    };
    let kind = match r.u8() {
        1 => PktType::Detections,
        2 => PktType::Reference,
        3 => PktType::Hello,
        _ => return Err(PktErr::Malformed),
    };
    let mut p = Packet {
        kind,
        station: r.u32(),
        seq: r.u32(),
        send_ns: r.i64(),
        ..Default::default()
    };
    p.hdr.lat = r.i32() as f64 * 1e-7;
    p.hdr.lon = r.i32() as f64 * 1e-7;
    p.hdr.alt_m = r.i16() as f64;
    p.hdr.src = TimeSrc::from_u8(r.u8());
    p.hdr.flags = r.u8();
    p.hdr.clock_sigma_ns = r.u32() as f64;
    if p.hdr.lat.abs() > 90.0 || p.hdr.lon.abs() > 180.0 {
        return Err(PktErr::Malformed);
    }
    match kind {
        PktType::Detections => {
            let c = r.u8() as usize;
            if c > MAX_DET_PER_PACKET || r.left() != c * DET_REC {
                return Err(PktErr::Malformed);
            }
            for _ in 0..c {
                let x = DetRec {
                    utc_ns: r.i64(),
                    sigma_ns: r.u32() as f64,
                    peak_db: r.i16() as f32 / 100.0,
                    amp: r.f32(),
                    width_us: r.u16() as f32 / 10.0,
                    rise_us: r.u16() as f32 / 10.0,
                    freq_hz: r.i16() as f32 * 10.0,
                };
                r.u32();
                r.u32();
                if !x.amp.is_finite() {
                    return Err(PktErr::Malformed);
                }
                p.dets.push(x);
            }
        }
        PktType::Reference => {
            p.reference = RefRec {
                ref_id: r.u8() as i32,
                anchor_ns: r.i64(),
                sigma_ns: r.u32() as f64,
                snr_db: r.i16() as f32 / 100.0,
                baud: r.f32() as f64,
            };
            let b = p.reference.baud;
            if !b.is_finite() || b <= 0.0 || b > 1e5 || p.reference.ref_id == 0 {
                return Err(PktErr::Malformed);
            }
        }
        PktType::Hello => {
            let k = r.u8() as usize;
            if k > 24 || r.left() != k {
                return Err(PktErr::Malformed);
            }
            for _ in 0..k {
                let c = r.u8();
                if !(0x20..=0x7e).contains(&c) {
                    return Err(PktErr::Malformed);
                }
                p.name.push(c as char);
            }
        }
    }
    if r.bad || r.left() != 0 || p.station == 0 {
        return Err(PktErr::Malformed);
    }
    Ok(p)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Guard {
    Fresh,
    Replay,
    Stale,
    Full,
}

#[derive(Clone, Copy, Debug, Default)]
struct Win {
    top: u32,
    bits: u64,
    last_send: i64,
}

/// Replays and stale packets: per station, a sequence window of 64 and a send time within max skew of the server.
#[derive(Clone, Debug)]
pub struct ReplayGuard {
    skew_ns: i64,
    max: usize,
    w: BTreeMap<u32, Win>,
}

impl Default for ReplayGuard {
    fn default() -> Self {
        ReplayGuard::new(600.0, 256)
    }
}

impl ReplayGuard {
    pub fn new(max_skew_s: f64, max_stations: usize) -> ReplayGuard {
        ReplayGuard {
            skew_ns: (max_skew_s * 1e9) as i64,
            max: max_stations,
            w: BTreeMap::new(),
        }
    }
    pub fn check(&mut self, station: u32, seq: u32, send_ns: i64, now_ns: i64) -> Guard {
        if send_ns.saturating_sub(now_ns).unsigned_abs() > self.skew_ns as u64 {
            return Guard::Stale;
        }
        let full = self.w.len() >= self.max;
        let Some(w) = self.w.get_mut(&station) else {
            if full {
                return Guard::Full;
            }
            self.w.insert(
                station,
                Win {
                    top: seq,
                    bits: 1,
                    last_send: send_ns,
                },
            );
            return Guard::Fresh;
        };
        if seq > w.top {
            let sh = seq - w.top;
            w.bits = if sh >= 64 { 0 } else { w.bits << sh };
            w.bits |= 1;
            w.top = seq;
            w.last_send = w.last_send.max(send_ns);
            return Guard::Fresh;
        }
        let back = w.top - seq;
        if back >= 64 {
            if send_ns > w.last_send.saturating_add(1_000_000_000) {
                *w = Win {
                    top: seq,
                    bits: 1,
                    last_send: send_ns,
                };
                return Guard::Fresh;
            }
            return Guard::Stale;
        }
        if w.bits & (1u64 << back) != 0 {
            return Guard::Replay;
        }
        w.bits |= 1u64 << back;
        w.last_send = w.last_send.max(send_ns);
        Guard::Fresh
    }
}
