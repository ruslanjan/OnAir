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
use onair_core::{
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
            name: "onair-test.jpg".into(),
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

impl HamdrmGen {
    pub fn new(mut c: TxConfig, file: Vec<u8>) -> Self {
        c.mode = c.mode.min(2);
        c.occ = c.occ.min(1);
        c.qam = c.qam.min(2);
        c.prot = c.prot.min(1);
        c.repeats = c.repeats.max(1);
        let l = Layout::new(c.mode, c.occ, c.qam, c.prot);
        let seg_bytes = l.payload.saturating_sub(GROUP_HEADER + GROUP_CRC).max(1);
        let n_seg = file.len().div_ceil(seg_bytes).min(MAX_SEGMENTS);
        let k = l.g.width();
        HamdrmGen {
            fft: crate::common::FftC::new(l.g.tu),
            amp: (0.35 * (2.0 / k as f64).sqrt()) as f32,
            pending_silence: (c.lead_sec.max(0.0) * RATE) as usize,
            c,
            file,
            l,
            seg_bytes,
            n_seg,
            queue: VecDeque::new(),
            tx_in_round: 0,
            round: 0,
            count: 0,
            n12: 0,
            buf: VecDeque::new(),
        }
    }

    /// The groups of one transmission: the header twice (a receiver may still be locking on), the body, the header again.
    fn plan(&mut self) {
        let drop = self.c.drop_every > 0 && self.round == 0;
        let h = Group {
            kind: GROUP_HEADER_SEG,
            tid: self.c.transport_id,
            seg: 0,
            last: 0,
            data: header_data(
                self.file.len(),
                &self.c.mime,
                &self.c.name,
                &self.c.callsign,
            ),
        };
        self.queue.push_back(h.clone());
        self.queue.push_back(h.clone());
        for i in 0..self.n_seg {
            if drop && i % self.c.drop_every == self.c.drop_every - 1 {
                continue;
            }
            let a = i * self.seg_bytes;
            let e = self.file.len().min(a + self.seg_bytes);
            self.queue.push_back(Group {
                kind: GROUP_BODY,
                tid: self.c.transport_id,
                seg: i,
                last: self.n_seg - 1,
                data: self.file[a..e].to_vec(),
            });
        }
        self.queue.push_back(h);
    }

    fn next(&mut self) {
        let mut bb = Vec::new();
        if self.pending_silence > 0 {
            let n = self.pending_silence.min(1200);
            bb.resize(n, Complex32::default());
            self.pending_silence -= n;
        } else {
            if self.queue.is_empty() {
                self.plan();
            }
            if let Some(g) = self.queue.pop_front() {
                self.frame(&g, &mut bb);
            }
            if self.queue.is_empty() {
                self.pending_silence = (self.c.pause_sec.max(0.0) * RATE) as usize + 1;
                self.tx_in_round += 1;
                if self.tx_in_round >= self.c.repeats {
                    self.tx_in_round = 0;
                    self.round += 1;
                }
            }
        }
        // up to the audio frequency (the upper sideband as complex baseband)
        let w = 2.0 * PI * (CENTRE_HZ + self.c.offset_hz) / RATE;
        for v in bb {
            let ph = (w * self.n12 as f64) % (2.0 * PI);
            self.n12 += 1;
            self.buf
                .push_back(v * Complex32::new(ph.cos() as f32, ph.sin() as f32));
        }
    }

    fn frame(&mut self, grp: &Group, bb: &mut Vec<Complex32>) {
        let g = self.l.g;
        let w = g.width();
        let mut cells = vec![Complex32::default(); g.ns * w];
        let idx = |s: usize, k: i32| s * w + (k - g.kmin) as usize;
        for k in g.kmin..=g.kmax {
            cells[idx(0, k)] = ref_cell(k);
        }
        for s in 1..g.ns {
            for k in g.kmin..=g.kmax {
                if is_pilot(s, k) {
                    cells[idx(s, k)] = pilot_value(s, k);
                }
            }
        }
        let f = Fac {
            mode: self.c.mode,
            occ: self.c.occ,
            qam: self.c.qam,
            prot: self.c.prot,
            count: self.count & 15,
        };
        self.count += 1;
        let mut fc = vec![Complex32::default(); FAC_CELLS];
        fac_code().encode(&fac_bits(&f), &mut fc);
        for (i, &(s, k)) in self.l.fac.iter().enumerate() {
            cells[idx(s, k)] = fc[i];
        }
        let bytes = pack_group(grp, self.l.payload);
        let mut u = vec![0u8; self.l.code.info_bits()];
        for (i, x) in u.iter_mut().enumerate().take(bytes.len() * 8) {
            *x = (bytes[i / 8] >> (7 - i % 8)) & 1;
        }
        scramble(&mut u);
        let n = self.l.msc.len();
        let mut coded = vec![Complex32::default(); n];
        self.l.code.encode(&u, &mut coded);
        for (i, &(s, k)) in self.l.msc.iter().enumerate() {
            cells[idx(s, k)] = coded[self.l.perm[i]];
        }
        let mut x = vec![Complex32::default(); g.tu];
        for s in 0..g.ns {
            x.fill(Complex32::default());
            for k in g.kmin..=g.kmax {
                x[(k + g.tu as i32) as usize % g.tu] = cells[idx(s, k)];
            }
            self.fft.inverse(&mut x);
            bb.extend(x[g.tu - g.tg..].iter().map(|v| v * self.amp));
            bb.extend(x.iter().map(|v| v * self.amp));
        }
    }
}

impl Generator for HamdrmGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        while self.buf.len() < out.len() {
            self.next();
        }
        for o in out {
            *o = self.buf.pop_front().unwrap_or_default();
        }
    }
}

// ---------------------------------------------------------------- receiver

const SEARCH_SYMBOLS: usize = 8;
/// Guard interval correlation that counts as a signal (noise: about 0.15).
const SEARCH_MIN: f32 = 0.45;
/// The reference symbol found (data symbols: about 0.15) ...
const REF_MIN: f32 = 0.6;
/// ... and kept while locked.
const REF_KEEP: f32 = 0.35;
const LP_TAPS: usize = 127;

#[derive(Default)]
struct FileRx {
    header: Option<Header>,
    last: Option<usize>,
    segs: Vec<Option<Vec<u8>>>,
    have_n: usize,
    transmissions: usize,
    heard_in: u64,
    done: bool,
    order: u64,
}

/// A received file.
#[derive(Clone, Debug)]
pub struct HamdrmFile {
    pub id: u64,
    pub name: String,
    pub callsign: String,
    pub mime: &'static str,
    pub data: Vec<u8>,
    pub transmissions: usize,
}

#[derive(Default, Clone, Copy)]
struct Tel {
    state: u8,
    mode: Option<usize>,
    fac: Option<Fac>,
    snr_db: f32,
    offset_hz: f64,
    frames_ok: u64,
    frames_bad: u64,
    files_done: u64,
}

pub struct HamdrmDecoder {
    lp: Vec<f32>,
    lp_hist: Vec<Complex32>,
    lp_pos: usize,
    n_mix: u64,
    bb: Vec<Complex32>,
    bb_base: i64,
    state: u8,
    mode: usize,
    g: Geometry,
    ffts: Vec<crate::common::FftC>,
    sym_start: i64,
    cfo: f64,
    sym_idx: usize,
    sync_tries: usize,
    misses: usize,
    frame: Vec<Vec<Complex32>>,
    cp_acc: [Complex32; 5],
    lock_no: u64,
    heard_this_lock: bool,
    layouts: HashMap<usize, Arc<Layout>>,
    tel: Tel,
    files: BTreeMap<u16, FileRx>,
    cur: Option<u16>,
    order: u64,
    next_file_id: u64,
    /// Messages for the running text.
    pub log: Vec<String>,
    /// Files received since the last look.
    pub finished: Vec<HamdrmFile>,
}

impl Default for HamdrmDecoder {
    fn default() -> Self {
        Self::new()
    }
}

impl HamdrmDecoder {
    pub fn new() -> Self {
        let lp = kaiser_lowpass(LP_TAPS, 1450.0 / RATE, 7.0)
            .into_iter()
            .map(|v| v as f32)
            .collect();
        let mut d = HamdrmDecoder {
            lp,
            lp_hist: Vec::new(),
            lp_pos: 0,
            n_mix: 0,
            bb: Vec::new(),
            bb_base: 0,
            state: 0,
            mode: 0,
            g: Geometry::new(1, 1),
            ffts: (0..MODES)
                .map(|m| crate::common::FftC::new(Geometry::new(m, 1).tu))
                .collect(),
            sym_start: 0,
            cfo: 0.0,
            sym_idx: 0,
            sync_tries: 0,
            misses: 0,
            frame: Vec::new(),
            cp_acc: [Complex32::default(); 5],
            lock_no: 0,
            heard_this_lock: false,
            layouts: HashMap::new(),
            tel: Tel::default(),
            files: BTreeMap::new(),
            cur: None,
            order: 0,
            next_file_id: 1,
            log: Vec::new(),
            finished: Vec::new(),
        };
        d.reset_signal();
        d
    }

    fn reset_signal(&mut self) {
        self.lp_hist = vec![Complex32::default(); 2 * LP_TAPS];
        self.lp_pos = 0;
        self.n_mix = 0;
        self.bb.clear();
        self.bb_base = 0;
        self.state = 0;
        self.misses = 0;
    }

    pub fn reset(&mut self) {
        self.reset_signal();
        self.tel.state = 0;
        self.heard_this_lock = false;
    }

    fn layout_of(&mut self, m: usize, occ: usize, qam: usize, prot: usize) -> Arc<Layout> {
        let key = ((m * 2 + occ) * 3 + qam) * 2 + prot;
        self.layouts
            .entry(key)
            .or_insert_with(|| Arc::new(Layout::new(m, occ, qam, prot)))
            .clone()
    }

    /// Complex baseband at 12 kHz, the dial frequency at 0 Hz.
    pub fn feed(&mut self, iq: &[Complex32]) {
        let w = 2.0 * PI * CENTRE_HZ / RATE;
        for &v in iq {
            let v = if v.re.is_finite() && v.im.is_finite() && v.norm_sqr() < 1e12 {
                v
            } else {
                Complex32::default()
            };
            let ph = (w * self.n_mix as f64) % (2.0 * PI);
            self.n_mix += 1;
            let m = v * Complex32::new(ph.cos() as f32, -ph.sin() as f32);
            self.lp_hist[self.lp_pos] = m;
            self.lp_hist[self.lp_pos + LP_TAPS] = m;
            self.lp_pos += 1;
            if self.lp_pos >= LP_TAPS {
                self.lp_pos = 0;
            }
            let hv = &self.lp_hist[self.lp_pos..self.lp_pos + LP_TAPS];
            let mut s = Complex32::default();
            for (x, &t) in hv.iter().zip(self.lp.iter().rev()) {
                s += x * t;
            }
            self.bb.push(s);
        }
        self.run();
        let keep = if self.state == 0 {
            0
        } else {
            self.sym_start - self.bb_base - 400
        };
        if keep > 8192 {
            self.bb.drain(..keep as usize);
            self.bb_base += keep;
        }
    }

    fn at(&self, a: i64) -> Complex32 {
        self.bb
            .get((a - self.bb_base) as usize)
            .copied()
            .unwrap_or_default()
    }
    fn bb_end(&self) -> i64 {
        self.bb_base + self.bb.len() as i64
    }

    fn cp_corr(&self, a: i64) -> Complex32 {
        let g = self.g;
        (0..g.tg as i64)
            .map(|i| self.at(a + i) * self.at(a + i + g.tu as i64).conj())
            .sum()
    }

    /// False when there is not enough signal buffered to look.
    fn search(&mut self) -> bool {
        let max_l = (0..MODES)
            .map(|m| Geometry::new(m, 1).symbol_len())
            .max()
            .unwrap_or(320);
        let need = (SEARCH_SYMBOLS + 1) * max_l + 8;
        if self.bb.len() < need {
            return false;
        }
        let mut best = 0f32;
        let mut found: Option<(usize, usize, Complex32)> = None;
        let (mut p, mut e) = (Vec::new(), Vec::new());
        for m in 0..MODES {
            let gg = Geometry::new(m, 1);
            let lm = gg.symbol_len();
            let span = SEARCH_SYMBOLS * lm + gg.tg;
            p.clear();
            e.clear();
            p.push(Complex32::default());
            e.push(0f32);
            for i in 0..span {
                let (a, b) = (self.bb[i], self.bb[i + gg.tu]);
                p.push(p[i] + a * b.conj());
                e.push(e[i] + 0.5 * (a.norm_sqr() + b.norm_sqr()));
            }
            for d in 0..lm {
                let mut s = Complex32::default();
                let mut en = 0f32;
                for k in 0..SEARCH_SYMBOLS - 1 {
                    let a = d + k * lm;
                    s += p[a + gg.tg] - p[a];
                    en += e[a + gg.tg] - e[a];
                }
                if en.is_nan() || en <= 1e-12 {
                    continue;
                }
                let c = s.norm() / en;
                if c > best {
                    best = c;
                    found = Some((m, d, s));
                }
            }
        }
        if let Some((m, d, s)) = found.filter(|_| best > SEARCH_MIN) {
            self.mode = m;
            self.g = Geometry::new(m, 1);
            self.sym_start = self.bb_base + d as i64;
            self.cfo = -s.arg() as f64 * RATE / (2.0 * PI * self.g.tu as f64);
            self.state = 1;
            self.sync_tries = 0;
            self.frame = vec![Vec::new(); self.g.ns];
            return true;
        }
        let drop = (4 * max_l).min(self.bb.len());
        self.bb.drain(..drop);
        self.bb_base += drop as i64;
        true
    }

    /// Carriers kmin .. kmax of the symbol starting at `a`, the frequency error taken out.
    fn symbol(&mut self, a: i64) -> Vec<Complex32> {
        let g = self.g;
        let back = g.tg / 4;
        let w0 = a + (g.tg - back) as i64;
        let dw = -2.0 * PI * self.cfo / RATE;
        let mut x: Vec<Complex32> = (0..g.tu as i64)
            .map(|i| {
                let ph = (dw * (w0 + i) as f64) % (2.0 * PI);
                self.at(w0 + i) * Complex32::new(ph.cos() as f32, ph.sin() as f32)
            })
            .collect();
        self.ffts[self.mode].forward(&mut x);
        (g.kmin..=g.kmax)
            .map(|k| {
                // the window starts `back` samples early: undo its phase slope
                let sp = 2.0 * PI * k as f64 * back as f64 / g.tu as f64;
                x[(k + g.tu as i32) as usize % g.tu]
                    * Complex32::new(sp.cos() as f32, sp.sin() as f32)
            })
            .collect()
    }

    /// How well the symbol matches the reference symbol moved by q carriers (differential: a timing slope does not matter).
    fn ref_corr(&self, y: &[Complex32], q: i32) -> f32 {
        let g = self.g;
        let mut s = Complex32::default();
        let mut e = 0f32;
        for k in g.fmin..g.fmax {
            let i0 = k + q - g.kmin;
            let i1 = i0 + 1;
            if i0 < 0 || i1 as usize >= y.len() {
                continue;
            }
            let d = y[i0 as usize] * y[i1 as usize].conj();
            s += d * (ref_cell(k) * ref_cell(k + 1).conj()).conj();
            e += d.norm();
        }
        if e > 1e-20 { s.norm() / e } else { 0.0 }
    }

    fn lost(&mut self) {
        if self.heard_this_lock
            && let Some(f) = self.cur.and_then(|c| self.files.get(&c))
            && !f.done
        {
            if f.last.is_some_and(|l| f.have_n == l + 1) && f.header.is_none() {
                // the header never came: the body alone
                let c = self.cur.unwrap_or(0);
                self.finish(c);
            } else {
                let mut miss = Vec::new();
                for (i, s) in f.segs.iter().enumerate() {
                    if s.is_none() {
                        miss.push(i.to_string());
                    }
                }
                let listed = miss.len();
                miss.truncate(24);
                let name = f
                    .header
                    .as_ref()
                    .map(|h| h.name.as_str())
                    .filter(|n| !n.is_empty())
                    .unwrap_or("file");
                let mut m = format!(
                    "transmission ended, {name}: {} of {} segments",
                    f.have_n,
                    f.last.map_or("?".to_string(), |l| (l + 1).to_string())
                );
                if listed > 0 {
                    m += &format!(
                        ", missing {}{} (a repeat fills them in)",
                        miss.join(", "),
                        if listed > 24 { ", ..." } else { "" }
                    );
                }
                self.log.push(m);
            }
        }
        self.state = 0;
        // the search goes on from here (the C++ searched the buffer from its start again, found the frame it had just
        // decoded and decoded it again, for ever)
        let drop = (self.sym_start - self.bb_base).clamp(0, self.bb.len() as i64);
        self.bb.drain(..drop as usize);
        self.bb_base += drop;
        self.tel.state = if self.heard_this_lock || self.tel.state == 2 {
            2
        } else {
            0
        };
        self.heard_this_lock = false;
    }

    fn run(&mut self) {
        loop {
            if self.state == 0 {
                if !self.search() {
                    return;
                }
                if self.state == 0 {
                    continue;
                }
            }
            let l = self.g.symbol_len() as i64;
            if self.sym_start + l + 4 > self.bb_end() || self.sym_start - 4 < self.bb_base {
                if self.sym_start - 4 < self.bb_base {
                    self.sym_start += l; // only at the very start of the buffer
                    continue;
                }
                return;
            }
            if self.state == 1 {
                let y = self.symbol(self.sym_start);
                let (mut best, mut bq) = (0f32, 0);
                for q in -3..=3 {
                    let c = self.ref_corr(&y, q);
                    if c > best {
                        best = c;
                        bq = q;
                    }
                }
                if best > REF_MIN {
                    self.cfo += bq as f64 * self.g.spacing;
                    let y = self.symbol(self.sym_start);
                    self.state = 2;
                    self.sym_idx = 0;
                    self.misses = 0;
                    self.frame[0] = y;
                    self.cp_acc = [Complex32::default(); 5];
                    self.lock_no += 1;
                    self.tel.state = 1;
                    self.tel.mode = Some(self.mode);
                } else {
                    self.sync_tries += 1;
                    if self.sync_tries > 2 * self.g.ns + 4 {
                        // the search starts again from here
                        self.state = 0;
                        let drop = (self.sym_start - self.bb_base).clamp(0, self.bb.len() as i64);
                        self.bb.drain(..drop as usize);
                        self.bb_base += drop;
                        continue;
                    }
                }
                self.sym_start += l;
                continue;
            }
            // locked
            if self.sym_idx + 1 == self.g.ns {
                // the next symbol should be the reference symbol: first the timing and the frequency from the frame just done
                let mut bd = 2;
                for d in 0..5 {
                    if self.cp_acc[d].norm() > self.cp_acc[bd].norm() * 1.05 {
                        bd = d;
                    }
                }
                let meas = -self.cp_acc[2].arg() as f64 * RATE / (2.0 * PI * self.g.tu as f64);
                let sp = self.g.spacing;
                let mut r = meas - self.cfo;
                r -= sp * (r / sp).round();
                if self.cp_acc[2].norm() > 0.0 && r.is_finite() {
                    self.cfo += 0.5 * r;
                }
                if bd != 2 {
                    self.sym_start += if bd < 2 { -1 } else { 1 };
                }
                self.cp_acc = [Complex32::default(); 5];
                if self.sym_start + l + 4 > self.bb_end() {
                    return;
                }
                let y = self.symbol(self.sym_start);
                if self.ref_corr(&y, 0) < REF_KEEP {
                    self.misses += 1;
                    if self.misses >= 2 {
                        self.lost();
                        continue;
                    }
                } else {
                    self.misses = 0;
                }
                self.sym_idx = 0;
                self.frame[0] = y;
            } else {
                let y = self.symbol(self.sym_start);
                self.sym_idx += 1;
                self.frame[self.sym_idx] = y;
                for d in 0..5 {
                    self.cp_acc[d] += self.cp_corr(self.sym_start + d as i64 - 2);
                }
                if self.sym_idx + 1 == self.g.ns {
                    self.decode_frame();
                }
            }
            self.sym_start += l;
        }
    }

    /// The channel of symbol s on carriers lo .. hi: the reference symbol's estimate times the pilot correction.
    fn channel(&self, h: &[Complex32], s: usize, lo: i32, hi: i32, out: &mut Vec<Complex32>) {
        let g = self.g;
        let y = &self.frame[s];
        let mut pk = Vec::new();
        let mut pg = Vec::new();
        for k in lo..=hi {
            if !is_pilot(s, k) {
                continue;
            }
            let i = (k - g.kmin) as usize;
            let r = h[i] * pilot_value(s, k);
            let n = r.norm_sqr();
            pk.push(k);
            pg.push(if n > 1e-20 {
                y[i] * r.conj() / n
            } else {
                Complex32::new(1.0, 0.0)
            });
        }
        out.clear();
        out.resize(g.width(), Complex32::default());
        let mut j = 0;
        for k in lo..=hi {
            let c = if pk.is_empty() {
                Complex32::new(1.0, 0.0)
            } else {
                while j < pk.len() && pk[j] < k {
                    j += 1;
                }
                if j == 0 {
                    pg[0]
                } else if j == pk.len() {
                    pg[pk.len() - 1]
                } else {
                    let t = (k - pk[j - 1]) as f32 / (pk[j] - pk[j - 1]) as f32;
                    pg[j - 1] * (1.0 - t) + pg[j] * t
                }
            };
            let i = (k - g.kmin) as usize;
            out[i] = h[i] * c;
        }
    }

    fn equalised(&self, hs: &[Complex32], s: usize, k: i32) -> (Complex32, f32) {
        let i = (k - self.g.kmin) as usize;
        let h = hs[i];
        let n = h.norm_sqr();
        if n > 1e-20 && n.is_finite() {
            (self.frame[s][i] * h.conj() / n, n)
        } else {
            (Complex32::default(), 0.0)
        }
    }

    fn decode_frame(&mut self) {
        let g = self.g;
        let w = g.width();
        // the reference symbol's channel, smoothed over three carriers
        let h0: Vec<Complex32> = (g.kmin..=g.kmax)
            .map(|k| self.frame[0][(k - g.kmin) as usize] * ref_cell(k).conj())
            .collect();
        let h: Vec<Complex32> = (0..w)
            .map(|i| {
                let mut s = h0[i] * 2.0;
                let mut n = 2.0;
                if i > 0 {
                    s += h0[i - 1];
                    n += 1.0;
                }
                if i + 1 < w {
                    s += h0[i + 1];
                    n += 1.0;
                }
                s / n
            })
            .collect();
        // the frame information (in the 2.3 kHz carriers)
        let l0 = self.layout_of(self.mode, 0, 0, 0);
        let mut fz = vec![Complex32::default(); FAC_CELLS];
        let mut fw = vec![0f32; FAC_CELLS];
        let mut hs = Vec::new();
        let mut last_s = usize::MAX;
        for (i, &(s, k)) in l0.fac.iter().enumerate() {
            if s != last_s {
                self.channel(&h, s, g.fmin, g.fmax, &mut hs);
                last_s = s;
            }
            (fz[i], fw[i]) = self.equalised(&hs, s, k);
        }
        normalise(&mut fw);
        let mut fb = [0u8; 32];
        fac_code().decode(&fz, &fw, &mut fb, 1);
        let f = match fac_parse(&fb) {
            Some(f) if f.mode == self.mode => f,
            _ => {
                self.tel.frames_bad += 1;
                return;
            }
        };
        // the data cells
        let lc = self.layout_of(f.mode, f.occ, f.qam, f.prot);
        let n = lc.msc.len();
        let mut z = vec![Complex32::default(); n];
        let mut wt = vec![0f32; n];
        last_s = usize::MAX;
        for (i, &(s, k)) in lc.msc.iter().enumerate() {
            if s != last_s {
                self.channel(&h, s, lc.g.kmin, lc.g.kmax, &mut hs);
                last_s = s;
            }
            let p = lc.perm[i];
            (z[p], wt[p]) = self.equalised(&hs, s, k);
        }
        normalise(&mut wt);
        // signal to noise from the distance to the nearest point
        let lv = f.qam + 1;
        let mut bits = [0u8; 6];
        let mut e = 0f64;
        for &c in &z {
            qam_demap_hard(lv, c, &mut bits);
            e += (c - qam_map(lv, &bits)).norm_sqr() as f64;
        }
        e /= n.max(1) as f64;
        let snr = (10.0 * (1.0 / e.max(1e-6)).log10()) as f32;
        self.tel.snr_db = if self.tel.frames_ok + self.tel.frames_bad == 0 {
            snr
        } else {
            0.7 * self.tel.snr_db + 0.3 * snr
        };
        let mut u = vec![0u8; lc.code.info_bits()];
        lc.code
            .decode(&z, &wt, &mut u, if f.qam > 0 { 2 } else { 1 });
        scramble(&mut u);
        let mut bytes = vec![0u8; lc.payload];
        for i in 0..lc.payload * 8 {
            bytes[i / 8] |= u[i] << (7 - i % 8);
        }
        self.tel.fac = Some(f);
        self.tel.offset_hz = self.cfo;
        match parse_group(&bytes) {
            Some(grp) => {
                self.tel.frames_ok += 1;
                self.handle(grp);
            }
            None => self.tel.frames_bad += 1,
        }
    }

    fn handle(&mut self, grp: Group) {
        if grp.kind != GROUP_HEADER_SEG && grp.kind != GROUP_BODY {
            let _ = GROUP_IDLE;
            return;
        }
        if grp.kind == GROUP_BODY && grp.last >= MAX_SEGMENTS {
            return;
        }
        if !self.files.contains_key(&grp.tid) && self.files.len() >= MAX_FILES {
            // the oldest goes
            if let Some(old) = self
                .files
                .iter()
                .min_by_key(|(_, f)| f.order)
                .map(|(k, _)| *k)
            {
                self.files.remove(&old);
            }
        }
        self.order += 1;
        let (order, lock_no) = (self.order, self.lock_no);
        let f = self.files.entry(grp.tid).or_default();
        f.order = order;
        self.cur = Some(grp.tid);
        self.heard_this_lock = true;
        if f.heard_in != lock_no {
            f.heard_in = lock_no;
            f.transmissions += 1;
        }
        if f.done {
            return;
        }
        if grp.kind == GROUP_HEADER_SEG {
            if let Some(h) = parse_header(&grp.data) {
                if f.header.is_none() {
                    let what = if h.name.is_empty() {
                        "a file".to_string()
                    } else {
                        h.name.clone()
                    };
                    let from = if h.callsign.is_empty() {
                        String::new()
                    } else {
                        format!(" from {}", h.callsign)
                    };
                    self.log
                        .push(format!("receiving {what}{from}, {} bytes", h.body));
                }
                f.header = Some(h);
            }
        } else {
            if f.last.is_none() {
                f.last = Some(grp.last);
                f.segs = vec![None; grp.last + 1];
            }
            if f.last == Some(grp.last) && f.segs[grp.seg].is_none() {
                f.segs[grp.seg] = Some(grp.data);
                f.have_n += 1;
            }
        }
        if f.header.is_some() && f.last.is_some_and(|l| f.have_n == l + 1) {
            self.finish(grp.tid);
        }
    }

    fn finish(&mut self, tid: u16) {
        let Some(f) = self.files.get_mut(&tid) else {
            return;
        };
        let mut data: Vec<u8> = f.segs.iter().flatten().flatten().copied().collect();
        if let Some(h) = &f.header
            && h.body > 0
            && h.body < data.len()
        {
            data.truncate(h.body);
        }
        f.done = true;
        f.segs = Vec::new();
        let h = f.header.clone().unwrap_or_default();
        let mime = if f.header.is_some() {
            h.mime
        } else if data.first() == Some(&0x89) {
            "image/png"
        } else {
            "image/jpeg"
        };
        let out = HamdrmFile {
            id: self.next_file_id,
            name: h.name,
            callsign: h.callsign,
            mime,
            data,
            transmissions: f.transmissions,
        };
        self.next_file_id += 1;
        self.tel.files_done += 1;
        self.log.push(format!(
            "received {}{}{}, {} bytes, after {} transmission{}",
            if out.name.is_empty() {
                "a file"
            } else {
                &out.name
            },
            if out.callsign.is_empty() {
                ""
            } else {
                " from "
            },
            out.callsign,
            out.data.len(),
            out.transmissions,
            if out.transmissions == 1 { "" } else { "s" }
        ));
        self.finished.push(out);
    }

    /// (segments received, segments in all, name) of the file being received.
    fn progress(&self) -> Option<(usize, Option<usize>, String)> {
        let f = self.files.get(&self.cur?)?;
        if f.done {
            return None;
        }
        Some((
            f.have_n,
            f.last.map(|l| l + 1),
            f.header
                .as_ref()
                .map(|h| h.name.clone())
                .unwrap_or_default(),
        ))
    }
}

fn normalise(w: &mut [f32]) {
    let m = w.iter().map(|&v| v as f64).sum::<f64>() / w.len().max(1) as f64;
    if m > 0.0 && m.is_finite() {
        w.iter_mut().for_each(|v| *v = (*v as f64 / m) as f32);
    }
}

/// The picture of a received JPEG file as RGBA (None: not a JPEG, or not one this decoder reads).
pub fn jpeg_rgba(data: &[u8]) -> Option<(u32, u32, Vec<u8>)> {
    if data.len() < 4 || data[0] != 0xFF || data[1] != 0xD8 {
        return None;
    }
    let mut d = jpeg_decoder::Decoder::new(data);
    d.set_max_decoding_buffer_size(16 << 20);
    let px = d.decode().ok()?;
    let info = d.info()?;
    let (w, h) = (info.width as usize, info.height as usize);
    let mut rgba = Vec::with_capacity(w * h * 4);
    match info.pixel_format {
        jpeg_decoder::PixelFormat::RGB24 => px
            .chunks_exact(3)
            .for_each(|p| rgba.extend_from_slice(&[p[0], p[1], p[2], 255])),
        jpeg_decoder::PixelFormat::L8 => px
            .iter()
            .for_each(|&v| rgba.extend_from_slice(&[v, v, v, 255])),
        jpeg_decoder::PixelFormat::L16 => px
            .chunks_exact(2)
            .for_each(|p| rgba.extend_from_slice(&[p[0], p[0], p[0], 255])),
        jpeg_decoder::PixelFormat::CMYK32 => px.chunks_exact(4).for_each(|p| {
            let k = 255 - p[3] as u32;
            let c = |v: u8| ((255 - v as u32) * k / 255) as u8;
            rgba.extend_from_slice(&[c(p[0]), c(p[1]), c(p[2]), 255]);
        }),
    }
    (rgba.len() == w * h * 4).then_some((w as u32, h as u32, rgba))
}

pub struct HamdrmReceiver {
    pub dec: HamdrmDecoder,
    level: f32,
}

impl Default for HamdrmReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl HamdrmReceiver {
    pub fn new() -> Self {
        HamdrmReceiver {
            dec: HamdrmDecoder::new(),
            level: -200.0,
        }
    }
}

impl Receiver for HamdrmReceiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if !iq.is_empty() {
            let p: f64 = iq
                .iter()
                .map(|v| v.norm_sqr() as f64)
                .filter(|v| v.is_finite())
                .sum::<f64>()
                / iq.len() as f64;
            self.level = (10.0 * p.max(1e-20).log10()) as f32;
        }
        self.dec.feed(iq);
        for m in std::mem::take(&mut self.dec.log) {
            out.text.push(TextOut {
                channel: "log".into(),
                text: format!("{m}\n"),
            });
        }
        for f in std::mem::take(&mut self.dec.finished) {
            let name = if f.name.is_empty() {
                format!("file {}", f.id)
            } else {
                f.name.clone()
            };
            let mut d = Decode::new(
                ID,
                format!(
                    "{name}{}{}, {} bytes, {}",
                    if f.callsign.is_empty() { "" } else { " from " },
                    f.callsign,
                    f.data.len(),
                    f.mime
                ),
            )
            .field("name", &f.name)
            .field("mime", f.mime)
            .field("bytes", f.data.len())
            .field("transmissions", f.transmissions);
            if !f.callsign.is_empty() {
                d = d.field("callsign", &f.callsign);
            }
            if f.mime == "image/jpeg"
                && let Some((w, h, rgba)) = jpeg_rgba(&f.data)
            {
                d = d.field("width", w).field("height", h);
                out.images.push(ImageOut {
                    key: format!("hamdrm-{}", f.id),
                    title: format!("HamDRM: {name}"),
                    width: w,
                    height: h,
                    rgba,
                    partial: false,
                });
            }
            out.decodes.push(d);
        }
    }
    fn status(&self) -> RxStatus {
        let t = &self.dec.tel;
        let mut text = match (self.dec.state, t.fac) {
            (0, _) => "searching".to_string(),
            (1, _) => format!("mode {}: finding the frame", mode_name(self.dec.mode)),
            (_, Some(f)) => format!(
                "mode {}, {} kHz, {}-QAM, {} protection, offset {:.0} Hz, frames {} ok / {} bad",
                mode_name(f.mode),
                if f.occ == 0 { "2.3" } else { "2.5" },
                qam_points(f.qam),
                if f.prot == 0 { "high" } else { "normal" },
                t.offset_hz,
                t.frames_ok,
                t.frames_bad
            ),
            (_, None) => format!("mode {}: locked", mode_name(self.dec.mode)),
        };
        if let Some((have, all, name)) = self.dec.progress() {
            text += &format!(
                "; {}: {have} of {} segments",
                if name.is_empty() { "file" } else { &name },
                all.map_or("?".into(), |a| a.to_string())
            );
        }
        RxStatus {
            locked: self.dec.state == 2,
            level_db: self.level,
            snr_db: (t.frames_ok > 0).then_some(t.snr_db),
            text,
            decodes: t.files_done,
        }
    }
    fn reset(&mut self) {
        self.dec.reset();
    }
    fn params(&self) -> Vec<Param> {
        Vec::new()
    }
    fn set_param(&mut self, key: &str, _value: &str) -> Result<()> {
        Err(Error::Unsupported(format!("no setting \"{key}\"")))
    }
}

#[cfg(test)]
mod tests;
