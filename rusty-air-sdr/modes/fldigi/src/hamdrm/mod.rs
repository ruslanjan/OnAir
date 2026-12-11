// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! HamDRM / EasyPal style digital SSTV: files (pictures) as data groups over DRM-style OFDM in 2.3 or 2.5 kHz of the upper
//! sideband. Port of core/src/hfdig/hfdig_hamdrm.cpp (receiver), hfdig_hamdrm_gen.cpp (transmitter), hfdig_hamdrm_int.h
//! (geometry, frame layout, frame information, data groups) and hfdig_hamdrm_pic.cpp (test picture).
//!
//! The guard interval correlation finds the mode, the symbol timing and the fine frequency; the reference symbol finds the frame
//! and the coarse frequency. Each frame: the channel from the reference symbol corrected per symbol by the scattered pilots, the
//! frame information (CRC-8), the data cells through the DRM multilevel decoder, and the data group (CRC-16) into its file.

pub mod fec;
pub mod pic;

use crate::common::kaiser_lowpass;
use fec::{
    MlcCode, MlcParams, Rate, crc8, crc16_bytes, interleave_perm, msc_rate, prbs, qam_demap_hard,
    qam_map,
};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Generator, ImageOut, ModeId, Param, Receiver, Result, RxOutput,
    RxStatus, TextOut,
};
use std::collections::{BTreeMap, HashMap, VecDeque};
use std::f64::consts::PI;
use std::sync::{Arc, OnceLock};

pub const ID: ModeId = ModeId("hamdrm");

const RATE: f64 = 12000.0;
const CENTRE_HZ: f64 = 1600.0;
const MODES: usize = 3;
const QAMS: usize = 3;
const FAC_CELLS: usize = 38;
const GROUP_HEADER: usize = 9;
const GROUP_CRC: usize = 2;
/// Body segments of one file at most (the C++ took any count up to 65536: unbounded memory).
const MAX_SEGMENTS: usize = 4096;
/// Files being collected at once.
const MAX_FILES: usize = 8;

/// Tu, Tg (samples at 12 kHz) and symbols per frame of DRM robustness modes A, B and C (HamDRM modes A, B and E).
const MODE_PARAMS: [(usize, usize, usize); MODES] = [(288, 32, 15), (256, 64, 15), (176, 64, 20)];

pub fn mode_name(m: usize) -> &'static str {
    ["A", "B", "E"].get(m).copied().unwrap_or("?")
}
pub fn qam_points(q: usize) -> usize {
    [4, 16, 64].get(q).copied().unwrap_or(0)
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Geometry {
    pub mode: usize,
    pub occ: usize,
    pub tu: usize,
    pub tg: usize,
    pub ns: usize,
    pub kmin: i32,
    pub kmax: i32,
    /// Carriers of the 2.3 kHz set: the frame information is in them.
    pub fmin: i32,
    pub fmax: i32,
    pub spacing: f64,
}

impl Geometry {
    pub fn new(mode: usize, occ: usize) -> Self {
        let (tu, tg, ns) = MODE_PARAMS[mode.min(MODES - 1)];
        let spacing = RATE / tu as f64;
        let h = ((if occ != 0 { 2500.0 } else { 2300.0 }) * 0.5 / spacing).floor() as i32;
        let h23 = (2300.0 * 0.5 / spacing).floor() as i32;
        Geometry {
            mode,
            occ,
            tu,
            tg,
            ns,
            kmin: -h,
            kmax: h,
            fmin: -h23,
            fmax: h23,
            spacing,
        }
    }
    /// Samples of one symbol, guard interval included.
    pub fn symbol_len(&self) -> usize {
        self.tu + self.tg
    }
    fn width(&self) -> usize {
        (self.kmax - self.kmin + 1) as usize
    }
}

/// The reference symbol (symbol 0 of each frame): 4-QAM of a fixed pseudo-random sequence on every carrier, amplitude 1.
fn ref_cell(k: i32) -> Complex32 {
    static T: OnceLock<Vec<Complex32>> = OnceLock::new();
    let t = T.get_or_init(|| {
        let mut b = vec![0u8; 512];
        prbs(&mut b);
        let a = std::f32::consts::FRAC_1_SQRT_2;
        (0..128)
            .map(|i| {
                Complex32::new(
                    if b[2 * i + 7] != 0 { -a } else { a },
                    if b[2 * i + 100] != 0 { -a } else { a },
                )
            })
            .collect()
    });
    t[((k + 64) & 127) as usize]
}

/// Scattered pilots in the data symbols: every 6th carrier, moved by 3 every other symbol; amplitude sqrt 2.
fn is_pilot(s: usize, k: i32) -> bool {
    s > 0 && (k + 120 - 3 * (s as i32 & 1)).rem_euclid(6) == 0
}
fn pilot_value(s: usize, k: i32) -> Complex32 {
    ref_cell(k + 17 * s as i32) * std::f32::consts::SQRT_2
}

pub struct Layout {
    pub g: Geometry,
    pub fac: Vec<(usize, i32)>,
    pub msc: Vec<(usize, i32)>,
    pub qam: usize,
    pub prot: usize,
    pub code: MlcCode,
    /// Bytes per frame (one data group).
    pub payload: usize,
    pub perm: Arc<Vec<usize>>,
}

fn msc_params(qam: usize, prot: usize, cells: usize) -> MlcParams {
    let levels = qam + 1;
    let mut rate = [Rate { rx: 1, ry: 2 }; 3];
    for (l, r) in rate.iter_mut().enumerate().take(levels) {
        *r = match qam {
            0 => msc_rate(true, 2, if prot != 0 { 3 } else { 1 }, 0),
            1 => msc_rate(false, 4, prot.min(1), l),
            _ => msc_rate(false, 6, prot.min(1), l),
        };
    }
    MlcParams {
        levels,
        rate,
        n2: cells,
        fac: false,
    }
}

impl Layout {
    pub fn new(mode: usize, occ: usize, qam: usize, prot: usize) -> Self {
        let g = Geometry::new(mode, occ);
        let mut fac = Vec::new();
        'f: for s in 1..g.ns {
            for k in g.fmin..=g.fmax {
                if fac.len() >= FAC_CELLS {
                    break 'f;
                }
                if !is_pilot(s, k) {
                    fac.push((s, k));
                }
            }
        }
        let mut msc = Vec::new();
        for s in 1..g.ns {
            for k in g.kmin..=g.kmax {
                if !is_pilot(s, k) && !fac.contains(&(s, k)) {
                    msc.push((s, k));
                }
            }
        }
        let code = MlcCode::new(&msc_params(qam, prot, msc.len()));
        let payload = code.info_bits() / 8;
        let perm = interleave_perm(msc.len(), 5);
        Layout {
            g,
            fac,
            msc,
            qam,
            prot,
            code,
            payload,
            perm,
        }
    }
}

fn fac_code() -> &'static MlcCode {
    static C: OnceLock<MlcCode> = OnceLock::new();
    C.get_or_init(|| {
        MlcCode::new(&MlcParams {
            levels: 1,
            rate: [Rate { rx: 1, ry: 2 }; 3],
            n2: FAC_CELLS,
            fac: true,
        })
    })
}

/// Frame information: 24 bits + CRC-8.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Fac {
    pub mode: usize,
    pub occ: usize,
    pub qam: usize,
    pub prot: usize,
    pub count: usize,
}

fn fac_bits(f: &Fac) -> [u8; 32] {
    let v = ((f.mode & 3) << 22
        | (f.occ & 1) << 21
        | (f.qam & 3) << 19
        | (f.prot & 1) << 18
        | (f.count & 15) << 14
        | 0x2A5) as u32;
    let mut b = [0u8; 32];
    for (i, x) in b.iter_mut().enumerate().take(24) {
        *x = ((v >> (23 - i)) & 1) as u8;
    }
    let c = crc8(&b[..24]);
    for i in 0..8 {
        b[24 + i] = ((c >> (7 - i)) & 1) as u8;
    }
    b
}

fn fac_parse(b: &[u8]) -> Option<Fac> {
    let c = b[24..32].iter().fold(0u32, |a, &x| (a << 1) | x as u32);
    if crc8(&b[..24]) != c {
        return None;
    }
    let v = b[..24].iter().fold(0u32, |a, &x| (a << 1) | x as u32) as usize;
    if v & 0x3FFF != 0x2A5 {
        return None;
    }
    let f = Fac {
        mode: (v >> 22) & 3,
        occ: (v >> 21) & 1,
        qam: (v >> 19) & 3,
        prot: (v >> 18) & 1,
        count: (v >> 14) & 15,
    };
    (f.mode < MODES && f.qam < QAMS).then_some(f)
}

/// Energy dispersal of the data group bits.
fn scramble(bits: &mut [u8]) {
    static P: OnceLock<Vec<u8>> = OnceLock::new();
    let p = P.get_or_init(|| {
        let mut v = vec![0u8; 8192];
        prbs(&mut v);
        v
    });
    if bits.len() > p.len() {
        let mut v = vec![0u8; bits.len()];
        prbs(&mut v);
        bits.iter_mut().zip(v).for_each(|(b, x)| *b ^= x);
    } else {
        bits.iter_mut().zip(p).for_each(|(b, x)| *b ^= x);
    }
}

const GROUP_IDLE: u8 = 0;
const GROUP_HEADER_SEG: u8 = 3;
const GROUP_BODY: u8 = 4;

/// Data group: type, transport id, segment, last segment, length, the segment, zeros, CRC-16 over the rest.
#[derive(Clone, Debug, Default)]
pub struct Group {
    pub kind: u8,
    pub tid: u16,
    pub seg: usize,
    pub last: usize,
    pub data: Vec<u8>,
}

fn pack_group(g: &Group, payload: usize) -> Vec<u8> {
    let mut b = vec![0u8; payload.max(GROUP_HEADER + GROUP_CRC)];
    let p = b.len();
    b[0] = g.kind;
    b[1..3].copy_from_slice(&g.tid.to_be_bytes());
    b[3..5].copy_from_slice(&(g.seg as u16).to_be_bytes());
    b[5..7].copy_from_slice(&(g.last as u16).to_be_bytes());
    let n = g.data.len().min(p - GROUP_HEADER - GROUP_CRC);
    b[7..9].copy_from_slice(&(n as u16).to_be_bytes());
    b[GROUP_HEADER..GROUP_HEADER + n].copy_from_slice(&g.data[..n]);
    let c = crc16_bytes(&b[..p - 2]);
    b[p - 2] = (c >> 8) as u8;
    b[p - 1] = c as u8;
    b
}

fn parse_group(b: &[u8]) -> Option<Group> {
    let p = b.len();
    if p < GROUP_HEADER + GROUP_CRC {
        return None;
    }
    if crc16_bytes(&b[..p - 2]) != ((b[p - 2] as u32) << 8 | b[p - 1] as u32) {
        return None;
    }
    let be = |i: usize| (b[i] as usize) << 8 | b[i + 1] as usize;
    let g = Group {
        kind: b[0],
        tid: be(1) as u16,
        seg: be(3),
        last: be(5),
        data: Vec::new(),
    };
    let n = be(7);
    if n > p - GROUP_HEADER - GROUP_CRC || g.seg > g.last {
        return None;
    }
    Some(Group {
        data: b[GROUP_HEADER..GROUP_HEADER + n].to_vec(),
        ..g
    })
}

fn mime_subtype(m: &str) -> u8 {
    match m {
        "image/png" => 3,
        "image/gif" => 0,
        _ => 1,
    }
}
fn subtype_mime(t: u8) -> &'static str {
    match t {
        3 => "image/png",
        0 => "image/gif",
        _ => "image/jpeg",
    }
}

/// The header segment: body size (4), content type (1, 2 = image), subtype (1: MOT 1 JPEG, 3 PNG), then parameters id, length,
/// bytes: 12 the file name, 0x40 the callsign.
fn header_data(body: usize, mime: &str, name: &str, call: &str) -> Vec<u8> {
    let mut h = (body as u32).to_be_bytes().to_vec();
    h.extend_from_slice(&[2, mime_subtype(mime)]);
    for (id, s) in [(12u8, name), (0x40, call)] {
        let n = s.len().min(64);
        h.push(id);
        h.push(n as u8);
        h.extend_from_slice(&s.as_bytes()[..n]);
    }
    h
}

#[derive(Clone, Debug, Default)]
struct Header {
    body: usize,
    mime: &'static str,
    name: String,
    callsign: String,
}

fn parse_header(h: &[u8]) -> Option<Header> {
    if h.len() < 6 {
        return None;
    }
    let mut o = Header {
        body: u32::from_be_bytes([h[0], h[1], h[2], h[3]]) as usize,
        mime: subtype_mime(h[5]),
        ..Default::default()
    };
    let mut i = 6;
    while i + 2 <= h.len() {
        let (id, n) = (h[i], h[i + 1] as usize);
        if i + 2 + n > h.len() {
            return None;
        }
        let s: String = h[i + 2..i + 2 + n]
            .iter()
            .map(|&c| {
                if (32..=126).contains(&c) {
                    c as char
                } else {
                    '_'
                }
            })
            .collect();
        match id {
            12 => o.name = s,
            0x40 => o.callsign = s,
            _ => {}
        }
        i += 2 + n;
    }
    Some(o)
}

// ---------------------------------------------------------------- transmitter

/// Settings of the test transmitter (`HamdrmTxConfig`).
#[derive(Clone, Debug)]
pub struct TxConfig {
    /// 0 A, 1 B, 2 E.
    pub mode: usize,
    /// 0: 2.3 kHz, 1: 2.5 kHz.
    pub occ: usize,
    /// 0 4-QAM, 1 16-QAM, 2 64-QAM.
    pub qam: usize,
    /// 0 high protection, 1 normal.
    pub prot: usize,
    pub name: String,
    pub callsign: String,
    pub mime: String,
    pub transport_id: u16,
    /// Transmissions in one round.
    pub repeats: usize,
    /// > 0: the first transmission of a round leaves out body segments n-1, 2n-1, ...
    pub drop_every: usize,
    pub offset_hz: f64,
    pub pause_sec: f64,
    pub lead_sec: f64,
}

impl Default for TxConfig {
    fn default() -> Self {
        TxConfig {
            mode: 1,
            occ: 1,
            qam: 1,
            prot: 1,
            name: "rusty-air-sdr-test.jpg".into(),
            callsign: "LY0AIR".into(),
            mime: "image/jpeg".into(),
            transport_id: 1,
            repeats: 2,
            drop_every: 0,
            offset_hz: 0.0,
            pause_sec: 2.0,
            lead_sec: 0.3,
        }
    }
}

/// File bytes one body segment carries.
pub fn segment_bytes(mode: usize, occ: usize, qam: usize, prot: usize) -> usize {
    Layout::new(mode.min(2), occ.min(1), qam.min(2), prot.min(1))
        .payload
        .saturating_sub(GROUP_HEADER + GROUP_CRC)
}

pub struct HamdrmGen {
    c: TxConfig,
    file: Vec<u8>,
    l: Layout,
    fft: crate::common::FftC,
    seg_bytes: usize,
    n_seg: usize,
    amp: f32,
    pending_silence: usize,
    queue: VecDeque<Group>,
    tx_in_round: usize,
    round: usize,
    count: usize,
    n12: u64,
    buf: VecDeque<Complex32>,
}

impl Default for HamdrmGen {
    fn default() -> Self {
        Self::new(TxConfig::default(), pic::TEST_JPEG.to_vec())
    }
}

#[cfg(test)]
mod tests;

mod decoder;
mod decoder_decode_frame;
mod gen_impl;

pub use decoder_decode_frame::*;
pub use gen_impl::*;
