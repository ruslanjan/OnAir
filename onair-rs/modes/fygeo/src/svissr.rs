// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! FY-2 S-VISSR (port of the S-VISSR parts of core/src/fygeo: fygeo_proto.cpp, fygeo_rx.cpp and
//! fygeo_gen.cpp; the layout follows SatDump, GPL-3.0, see THIRD_PARTY.md).
//!
//! BPSK 660 ksym/s, differential NRZ-M (a 1 changes the level), no error correction. A frame is a 10000
//! bit PN preamble (15 bit LFSR, x^15 + x^14 + 1) and 354848 bits (44356 bytes) scrambled by the
//! continuation of the same PN sequence (odd bytes inverted). A frame is one scan line: IR1 - IR3 (8
//! bit), IR4 (10 bit) and four lines of VIS (6 bit); the line counter is at bytes 67 and 68.
//!
//! Receiver: the BPSK demodulator (demod.rs), NRZ-M bits, a free-running copy of the PN generator
//! that joins the stream when it stops agreeing with it; when it holds the sync window and the 10000
//! bits behind agree with the preamble (bit error ratio at most 0.42), the frame behind is collected,
//! descrambled and written into five pictures (IR1 .. IR4, and VIS at half resolution). The bit error
//! ratio comes from the known preamble and from the zero spare field of the frame.

use crate::demod::{Demod, Mod};
use crate::util::{PulseTable, Rng};
use onair_core::{
    Complex32, Decode, Error, Generator, ImageOut, ModeId, Param, Receiver, Result, RxOutput,
    RxStatus,
};
use std::f64::consts::PI;
use std::sync::OnceLock;

pub const ID: ModeId = ModeId("fy_2_s_vissr");
pub const RATE: f64 = 2_400_000.0;
pub const SYM_RATE: f64 = 660e3;
pub const FRAME_BYTES: usize = 44356;
pub const FRAME_BITS: usize = 354_848;
pub const PREAMBLE: usize = 10000;
pub const IR_WIDTH: usize = 2291;
pub const VIS_WIDTH: usize = 9160;
pub const MAX_LINES: usize = 2501;
pub const MARKER: u64 = 0b0100101110111011101110011001100110010101010101010111111111111111;
pub const PN_SEED: u64 = 0b011001110011111;
const IR_BLOCK_BITS: usize = 20408;
const VIS_BLOCK_BITS: usize = 57060;
const IR4_BIT: usize = 329_874;
const VIS_BASE: usize = IR_BLOCK_BITS * 4;
const SPARE: std::ops::RangeInclusive<usize> = 2114..=2292;
const MAX_SIDE: usize = 2048;
const CHANNELS: [&str; 5] = [
    "IR1 10.8 um",
    "IR2 12 um",
    "IR3 6.75 um",
    "IR4 3.75 um",
    "VIS 0.725 um (half resolution)",
];

fn pn_bits(from: usize, n: usize) -> Vec<u8> {
    let mut out = Vec::with_capacity(n);
    let mut sh = PN_SEED;
    for i in 0..from + n {
        let b = ((sh >> 14) ^ (sh >> 13)) as u8 & 1;
        sh = sh << 1 | b as u64;
        if i >= from {
            out.push(b);
        }
    }
    out
}

/// The 44356-byte scrambling table.
pub fn pn_bytes() -> &'static [u8] {
    static T: OnceLock<Vec<u8>> = OnceLock::new();
    T.get_or_init(|| {
        let bits = pn_bits(PREAMBLE, FRAME_BITS);
        bits.chunks(8)
            .map(|c| c.iter().fold(0u8, |a, &b| a << 1 | b))
            .collect()
    })
}

/// The preamble bits (ending with the sync window `MARKER`).
pub fn preamble_bits() -> &'static [u8] {
    static T: OnceLock<Vec<u8>> = OnceLock::new();
    T.get_or_init(|| pn_bits(0, PREAMBLE))
}

/// Received frame -> clear frame.
pub fn descramble(f: &mut [u8]) {
    for (i, (v, &t)) in f.iter_mut().zip(pn_bytes()).enumerate() {
        *v = if i & 1 == 1 { 0xFF - (t ^ *v) } else { t ^ *v };
    }
}

/// Clear frame -> what is sent.
pub fn scramble(f: &mut [u8]) {
    for (i, (v, &t)) in f.iter_mut().zip(pn_bytes()).enumerate() {
        *v = if i & 1 == 1 { (0xFF - *v) ^ t } else { t ^ *v };
    }
}

pub fn line_counter(f: &[u8]) -> usize {
    ((f[67] as usize) << 8 | f[68] as usize) & 0x0FFF
}

fn bits_at(f: &[u8], bit: usize, n: usize) -> u32 {
    (0..n).fold(0u32, |v, i| {
        let b = bit + i;
        v << 1 | (f[b >> 3] >> (7 - (b & 7)) & 1) as u32
    })
}

fn set_bits_at(f: &mut [u8], bit: usize, n: usize, v: u32) {
    for i in 0..n {
        let b = bit + i;
        let m = 0x80u8 >> (b & 7);
        if v >> (n - 1 - i) & 1 != 0 {
            f[b >> 3] |= m;
        } else {
            f[b >> 3] &= !m;
        }
    }
}

/// One scan line of a clear frame: IR1 .. IR4 (8 bit, `IR_WIDTH` each) and four VIS lines.
pub struct Line {
    pub ir: [Vec<u8>; 4],
    pub vis: [Vec<u8>; 4],
}

impl Default for Line {
    fn default() -> Self {
        Line {
            ir: std::array::from_fn(|_| vec![0; IR_WIDTH]),
            vis: std::array::from_fn(|_| vec![0; VIS_WIDTH]),
        }
    }
}

pub fn unpack(f: &[u8], l: &mut Line) {
    for k in 0..3 {
        let s = &f[(IR_BLOCK_BITS / 8) * (k + 1) + 2..];
        for (d, &v) in l.ir[k].iter_mut().zip(s) {
            *d = 255 - v;
        }
    }
    for i in 0..IR_WIDTH {
        l.ir[3][i] = ((1023 - bits_at(f, IR4_BIT + i * 10, 10)) >> 2) as u8;
    }
    for r in 0..4 {
        let b0 = VIS_BASE + VIS_BLOCK_BITS * r + 24;
        for i in 0..VIS_WIDTH {
            l.vis[r][i] = (bits_at(f, b0 + i * 6, 6) << 2 | 2) as u8;
        }
    }
}

/// A clear frame with this line (spare area zero) and counter.
pub fn pack(f: &mut [u8], counter: usize, l: &Line) {
    f.fill(0);
    f[3] = 1;
    f[67] = (counter >> 8) as u8;
    f[68] = counter as u8;
    f[193] = (counter % 25) as u8;
    for k in 0..3 {
        let o = (IR_BLOCK_BITS / 8) * (k + 1) + 2;
        for (d, &v) in f[o..o + IR_WIDTH].iter_mut().zip(&l.ir[k]) {
            *d = 255 - v;
        }
    }
    for i in 0..IR_WIDTH {
        let v = 1023 - ((l.ir[3][i] as u32) << 2 | 2);
        set_bits_at(f, IR4_BIT + i * 10, 10, v);
    }
    for r in 0..4 {
        let b0 = VIS_BASE + VIS_BLOCK_BITS * r + 24;
        for i in 0..VIS_WIDTH {
            set_bits_at(f, b0 + i * 6, 6, (l.vis[r][i] >> 2) as u32);
        }
    }
}

/// Set bits in the spare area of a clear frame (sent as zero), and the bits there.
pub fn spare_errors(f: &[u8]) -> (u32, u32) {
    let e = f[SPARE].iter().map(|b| b.count_ones()).sum();
    (e, (SPARE.end() - SPARE.start() + 1) as u32 * 8)
}

/// The test scan line `line` (as the C++ test signal).
pub fn test_line(line: usize, l: &mut Line) {
    for k in 0..4 {
        for x in 0..IR_WIDTH {
            let xf = x as f64;
            let v = 128.0
                + 100.0
                    * (xf * 0.004 * (k + 1) as f64 + line as f64 * 0.09 + k as f64).sin()
                    * (xf * 0.0007 + k as f64).cos();
            l.ir[k][x] = (v as i32).clamp(1, 254) as u8;
        }
    }
    for r in 0..4 {
        for x in 0..VIS_WIDTH {
            let v = 120.0 + 100.0 * (x as f64 * 0.001 + ((line * 4 + r) as f64) * 0.02).sin();
            l.vis[r][x] = (v as i32).clamp(0, 255) as u8;
        }
    }
}

// ------------------------------------------------------------------------------- generator

/// The S-VISSR test signal: `lines` scan lines from `first_line` on, again and again.
pub struct SvissrGen {
    pulse: PulseTable,
    syms: std::collections::VecDeque<f32>,
    ring: [f32; 64],
    sym_n: i64,
    out_n: i64,
    step: f64,
    scale: f64,
    sigma: f32,
    phase: f64,
    dph: f64,
    rng: Rng,
    level: f32,
    first_line: usize,
    lines: usize,
    line: usize,
    pub frames: u64,
}

impl SvissrGen {
    pub fn new(rate: f64, snr_db: f64, cfo_hz: f64, ppm: f64, seed: u64) -> Self {
        let pulse = PulseTable::new(0.5, 8);
        let amp = 0.2;
        let sigma = if snr_db < 99.0 {
            ((amp * amp / (10f64.powf(snr_db / 10.0) * SYM_RATE)) * rate / 2.0).sqrt() as f32
        } else {
            0.0
        };
        let mut rng = Rng::new(seed);
        let phase = rng.uniform() * 2.0 * PI;
        SvissrGen {
            scale: amp / pulse.energy.sqrt(),
            pulse,
            syms: Default::default(),
            ring: [0.0; 64],
            sym_n: 0,
            out_n: 0,
            step: SYM_RATE * (1.0 + ppm * 1e-6) / rate,
            sigma,
            phase,
            dph: 2.0 * PI * cfo_hz / rate,
            rng,
            level: 1.0,
            first_line: 0,
            lines: 8,
            line: 0,
            frames: 0,
        }
    }

    pub fn set_lines(&mut self, first: usize, lines: usize) {
        self.first_line = first.min(MAX_LINES - 1);
        self.lines = lines.max(1);
        self.line = self.first_line;
    }

    fn frame(&mut self) {
        let mut l = Line::default();
        test_line(self.line, &mut l);
        let mut f = vec![0u8; FRAME_BYTES];
        pack(&mut f, self.line, &l);
        scramble(&mut f);
        self.line += 1;
        if self.line >= self.first_line + self.lines || self.line >= MAX_LINES {
            self.line = self.first_line;
        }
        let pre = preamble_bits();
        let bits = pre
            .iter()
            .copied()
            .chain((0..FRAME_BITS).map(|i| f[i >> 3] >> (7 - (i & 7)) & 1));
        for b in bits {
            if b != 0 {
                self.level = -self.level;
            }
            self.syms.push_back(self.level);
        }
        self.frames += 1;
    }
}

impl Generator for SvissrGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let span = self.pulse.span;
        for o in out.iter_mut() {
            let t = self.out_n as f64 * self.step;
            self.out_n += 1;
            let k0 = t.floor() as i64;
            while self.sym_n <= k0 + span + 1 {
                if self.syms.is_empty() {
                    self.frame();
                }
                self.ring[(self.sym_n & 63) as usize] = self.syms.pop_front().unwrap_or(1.0);
                self.sym_n += 1;
            }
            let mut acc = 0f32;
            for k in (k0 - span).max(0)..=k0 + span + 1 {
                acc += self.ring[(k & 63) as usize] * self.pulse.h(t - k as f64);
            }
            let a = acc as f64 * self.scale;
            let (s, c) = self.phase.sin_cos();
            let mut v = Complex32::new((a * c) as f32, (a * s) as f32);
            self.phase = (self.phase + self.dph) % (2.0 * PI);
            if self.sigma > 0.0 {
                v += self.rng.cgauss(self.sigma);
            }
            *o = v;
        }
    }
}

pub fn default_gen() -> Box<dyn Generator> {
    Box::new(SvissrGen::new(RATE, 15.0, 0.0, 0.0, 1))
}

// ------------------------------------------------------------------------------- receiver

/// One of the five pictures being built.
struct Pic {
    w: usize,
    h: usize,
    pix: Vec<u8>,
    rows: usize,
    max_row: Option<usize>,
    dirty: bool,
}

impl Pic {
    fn new(w: usize, h: usize) -> Self {
        Pic {
            w,
            h,
            pix: vec![0; w * h],
            rows: 0,
            max_row: None,
            dirty: false,
        }
    }
    fn set_row(&mut self, y: usize, d: &[u8]) {
        if y >= self.h {
            return;
        }
        self.pix[y * self.w..(y + 1) * self.w].copy_from_slice(&d[..self.w]);
        self.rows += 1;
        self.max_row = Some(self.max_row.map_or(y, |m| m.max(y)));
        self.dirty = true;
    }
}

pub struct SvissrReceiver {
    rate: f64,
    dem: Demod,
    syms: Vec<(f32, f32)>,
    prev_re: Option<f32>,
    hist: Vec<u8>,
    hist_pos: usize,
    pn: u64,
    raw_sh: u64,
    pn_count: i32,
    collecting: bool,
    collected: usize,
    frame: Vec<u8>,
    bits_locked: i64,
    last_pre_ber: f64,
    line_buf: Line,
    pics: Option<Vec<Pic>>,
    pic_no: u32,
    last_line: Option<usize>,
    first_line: usize,
    lines_in_pic: usize,
    pub ok: u64,
    pub bad: u64,
    pub syncs: u64,
    pub rejected: u64,
    pub usable: u64,
    ber_pre: f64,
    ber_data: f64,
    pub line: Option<usize>,
    n_in: u64,
    next_pub: u64,
    last_ok_at: u64,
    pending: Vec<Decode>,
}

impl Default for SvissrReceiver {
    fn default() -> Self {
        Self::new(RATE)
    }
}

impl SvissrReceiver {
    pub fn new(rate: f64) -> Self {
        let rate = if rate.is_finite() && rate >= 1.4 * SYM_RATE {
            rate
        } else {
            RATE
        };
        SvissrReceiver {
            rate,
            dem: Demod::new(rate, SYM_RATE, Mod::Bpsk, 0.5),
            syms: Vec::new(),
            prev_re: None,
            hist: vec![0; PREAMBLE],
            hist_pos: 0,
            pn: 0,
            raw_sh: 0,
            pn_count: 0,
            collecting: false,
            collected: 0,
            frame: vec![0; FRAME_BYTES],
            bits_locked: 0,
            last_pre_ber: 1.0,
            line_buf: Line::default(),
            pics: None,
            pic_no: 0,
            last_line: None,
            first_line: 0,
            lines_in_pic: 0,
            ok: 0,
            bad: 0,
            syncs: 0,
            rejected: 0,
            usable: 0,
            ber_pre: -1.0,
            ber_data: -1.0,
            line: None,
            n_in: 0,
            next_pub: 0,
            last_ok_at: 0,
            pending: Vec::new(),
        }
    }

    fn reset_bits(&mut self) {
        self.prev_re = None;
        self.hist.fill(0);
        self.hist_pos = 0;
        self.pn = 0;
        self.raw_sh = 0;
        self.pn_count = 0;
        self.collecting = false;
        self.collected = 0;
        self.bits_locked = 0;
    }

    fn symbol(&mut self, re: f32) {
        if !self.dem.acquired {
            self.bits_locked = -3000;
        }
        self.bits_locked += 1;
        if let Some(p) = self.prev_re {
            self.bit(((re >= 0.0) != (p >= 0.0)) as u8);
        }
        self.prev_re = Some(re);
    }

    /// One decoded bit: the PN follower, the sync window, and the frame behind it.
    fn bit(&mut self, bit: u8) {
        self.hist[self.hist_pos] = bit;
        self.hist_pos = (self.hist_pos + 1) % PREAMBLE;
        self.raw_sh = self.raw_sh << 1 | bit as u64;
        let pb = ((self.pn >> 14) ^ (self.pn >> 13)) as u8 & 1;
        self.pn = self.pn << 1 | pb as u64;
        if bit == pb {
            if self.pn_count < 25000 {
                self.pn_count += 5;
            }
        } else {
            self.pn_count -= 6;
            if self.pn_count <= 0 {
                self.pn_count = 5;
                self.pn = self.raw_sh;
            }
        }
        if self.collecting {
            let c = self.collected;
            self.frame[c >> 3] = self.frame[c >> 3] << 1 | bit;
            self.collected += 1;
            if self.collected == FRAME_BITS {
                self.collecting = false;
                self.collected = 0;
                let mut f = std::mem::take(&mut self.frame);
                self.got_frame(&mut f, false);
                self.frame = f;
            }
            return;
        }
        if self.pn != MARKER || self.pn_count <= 4000 {
            return;
        }
        // compare the bits behind the window with the known preamble (only those since the carrier
        // settled count)
        let nb = PREAMBLE.min(self.bits_locked.max(0) as usize);
        self.pn_count = 0;
        if nb < 1000 {
            return;
        }
        let pre = preamble_bits();
        let mism = (PREAMBLE - nb..PREAMBLE)
            .filter(|&i| self.hist[(self.hist_pos + i) % PREAMBLE] != pre[i])
            .count();
        let ber = mism as f64 / nb as f64;
        self.syncs += 1;
        if ber > 0.42 {
            self.rejected += 1;
            self.bad += 1;
            return;
        }
        self.ber_pre = if self.ber_pre < 0.0 {
            ber
        } else {
            0.7 * self.ber_pre + 0.3 * ber
        };
        self.last_pre_ber = ber;
        self.collecting = true;
        self.collected = 0;
        self.frame.fill(0);
    }

    fn got_frame(&mut self, f: &mut [u8], descrambled: bool) {
        if !descrambled {
            descramble(f);
        }
        let c = line_counter(f);
        let (se, tot) = spare_errors(f);
        let dber = se as f64 / tot as f64;
        self.ber_data = if self.ber_data < 0.0 {
            dber
        } else {
            0.8 * self.ber_data + 0.2 * dber
        };
        if c >= MAX_LINES || (!descrambled && self.last_pre_ber > 0.42) {
            self.bad += 1;
            return;
        }
        self.ok += 1;
        self.last_ok_at = self.n_in;
        if descrambled || self.last_pre_ber < 0.02 {
            self.usable += 1;
        }
        self.line = Some(c);
        // above this the line counter is noise and the picture would get lines at random places
        if descrambled || self.last_pre_ber < 0.25 {
            self.write_line(f, c);
        }
    }

    fn picture_decode(&self) -> Option<Decode> {
        let pics = self.pics.as_ref()?;
        if pics[0].rows == 0 {
            return None;
        }
        Some(
            Decode::new(
                ID,
                format!(
                    "FY-2 S-VISSR picture {}: {} lines ({} .. {})",
                    self.pic_no,
                    self.lines_in_pic,
                    self.first_line,
                    self.last_line.unwrap_or(0)
                ),
            )
            .field("picture", self.pic_no)
            .field("lines", self.lines_in_pic)
            .field("first_line", self.first_line)
            .field("last_line", self.last_line.unwrap_or(0))
            .field("preamble_ber", format!("{:.2e}", self.ber_pre.max(0.0)))
            .field("data_ber", format!("{:.2e}", self.ber_data.max(0.0))),
        )
    }

    fn start_picture(&mut self, c: usize) {
        if let Some(d) = self.picture_decode() {
            self.pending.push(d);
        }
        self.pic_no += 1;
        self.first_line = c;
        self.lines_in_pic = 0;
        self.pics = Some(
            (0..5)
                .map(|k| {
                    if k == 4 {
                        Pic::new(VIS_WIDTH / 2, MAX_LINES * 2)
                    } else {
                        Pic::new(IR_WIDTH, MAX_LINES)
                    }
                })
                .collect(),
        );
    }

    fn write_line(&mut self, f: &[u8], c: usize) {
        let newer = match self.last_line {
            None => true,
            Some(l) => c + 100 < l,
        };
        if self.pics.is_none() || newer {
            self.start_picture(c);
        }
        self.last_line = Some(c);
        self.lines_in_pic += 1;
        let mut l = std::mem::take(&mut self.line_buf);
        unpack(f, &mut l);
        let Some(pics) = self.pics.as_mut() else {
            return;
        };
        for k in 0..4 {
            pics[k].set_row(c, &l.ir[k]);
        }
        // half resolution: two lines of 2 x 2 pixel means a frame
        let mut row = vec![0u8; VIS_WIDTH / 2];
        for r in 0..2 {
            let (a, b) = (&l.vis[2 * r], &l.vis[2 * r + 1]);
            for (x, d) in row.iter_mut().enumerate() {
                *d = ((a[2 * x] as u32
                    + a[2 * x + 1] as u32
                    + b[2 * x] as u32
                    + b[2 * x + 1] as u32
                    + 2)
                    >> 2) as u8;
            }
            pics[4].set_row(2 * c + r, &row);
        }
        self.line_buf = l;
    }

    fn publish(&mut self, out: &mut RxOutput, all: bool) {
        out.decodes.append(&mut self.pending);
        let Some(pics) = self.pics.as_mut() else {
            return;
        };
        for (k, p) in pics.iter_mut().enumerate() {
            if !(p.dirty || all) {
                continue;
            }
            let Some(mr) = p.max_row else {
                continue;
            };
            p.dirty = false;
            let h = mr + 1;
            let step = p.w.max(h).div_ceil(MAX_SIDE).max(1);
            let (ow, oh) = (p.w.div_ceil(step), h.div_ceil(step));
            let mut rgba = Vec::with_capacity(ow * oh * 4);
            for y in 0..oh {
                for x in 0..ow {
                    let v = p.pix[y * step * p.w + x * step];
                    rgba.extend_from_slice(&[v, v, v, 255]);
                }
            }
            out.images.push(ImageOut {
                key: format!("fy2_svissr_{k}"),
                title: format!(
                    "FY-2 S-VISSR picture {}: {}{}",
                    self.pic_no,
                    CHANNELS[k],
                    if step > 1 {
                        format!(" (1:{step})")
                    } else {
                        String::new()
                    }
                ),
                width: ow as u32,
                height: oh as u32,
                rgba,
                partial: true,
            });
        }
    }

    /// The picture so far: channel `k` (0 .. 3 IR, 4 VIS half resolution), width, its pixels.
    pub fn picture(&self, k: usize) -> Option<(usize, &[u8])> {
        let p = self.pics.as_ref()?.get(k)?;
        Some((p.w, &p.pix))
    }

    pub fn flush(&mut self, out: &mut RxOutput) {
        if let Some(d) = self.picture_decode() {
            self.pending.push(d);
        }
        self.publish(out, true);
    }
}

impl Receiver for SvissrReceiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let mut syms = std::mem::take(&mut self.syms);
        for chunk in iq.chunks(8192) {
            syms.clear();
            let was = self.dem.acquired;
            self.dem.feed(chunk, &mut |i, q| syms.push((i, q)));
            if was && !self.dem.acquired {
                self.reset_bits();
            }
            for &(i, _) in &syms {
                self.symbol(i);
            }
            self.n_in += chunk.len() as u64;
            if self.n_in >= self.next_pub {
                self.next_pub = self.n_in + self.rate as u64;
                // a carrier without frames for a long time: look again
                if self.dem.acquired && self.n_in - self.last_ok_at > (6.0 * self.rate) as u64 {
                    self.dem.reacquire();
                    self.reset_bits();
                    self.last_ok_at = self.n_in;
                }
                self.publish(out, false);
            }
        }
        self.syms = syms;
    }
    fn status(&self) -> RxStatus {
        let locked = self.ok > 0 && self.n_in - self.last_ok_at < (4.0 * self.rate) as u64;
        let state = if locked {
            "decoding"
        } else if self.collecting || self.syncs > self.rejected {
            "frames found"
        } else if self.dem.acquired {
            "carrier, looking for frames"
        } else {
            "searching for the 660 ksym/s carrier"
        };
        let mut text = format!(
            "FY-2 S-VISSR {state}: {} lines ({} usable), {} bad, {} syncs ({} rejected), carrier {:+.0} Hz",
            self.ok,
            self.usable,
            self.bad,
            self.syncs,
            self.rejected,
            self.dem.current_cfo()
        );
        if let Some(l) = self.line {
            text.push_str(&format!(
                ", line {l}, BER {:.1e} (preamble) {:.1e} (spare)",
                self.ber_pre.max(0.0),
                self.ber_data.max(0.0)
            ));
        }
        RxStatus {
            locked,
            level_db: 10.0
                * self
                    .dem
                    .agc
                    .max(1e-10)
                    .recip()
                    .powi(2)
                    .log10()
                    .clamp(-200.0, 100.0),
            snr_db: Some(self.dem.snr_db()),
            text,
            decodes: self.ok,
        }
    }
    fn reset(&mut self) {
        let pics = self.pics.take();
        let (no, last, first, n) = (
            self.pic_no,
            self.last_line,
            self.first_line,
            self.lines_in_pic,
        );
        *self = SvissrReceiver::new(self.rate);
        self.pics = pics;
        self.pic_no = no;
        self.last_line = last;
        self.first_line = first;
        self.lines_in_pic = n;
    }
    fn params(&self) -> Vec<Param> {
        vec![Param::bool("clear", "Clear pictures", false)]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "clear" => {
                if crate::parse_bool(value)? {
                    self.pics = None;
                    self.last_line = None;
                    self.lines_in_pic = 0;
                }
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn frame_layout_round_trip() {
        let mut l = Line::default();
        test_line(17, &mut l);
        let mut f = vec![0u8; FRAME_BYTES];
        pack(&mut f, 17, &l);
        let clear = f.clone();
        scramble(&mut f);
        assert_ne!(f, clear);
        descramble(&mut f);
        assert_eq!(f, clear);
        assert_eq!(line_counter(&f), 17);
        assert_eq!(spare_errors(&f).0, 0);
        let mut m = Line::default();
        unpack(&f, &mut m);
        for k in 0..4 {
            assert_eq!(m.ir[k], l.ir[k], "IR{}", k + 1);
        }
        for r in 0..4 {
            let want: Vec<u8> = l.vis[r].iter().map(|v| v & !3 | 2).collect();
            assert_eq!(m.vis[r], want);
        }
        // the preamble ends with the sync window
        let pre = preamble_bits();
        let w = pre[PREAMBLE - 64..]
            .iter()
            .fold(0u64, |a, &b| a << 1 | b as u64);
        assert_eq!(w, MARKER);
    }

    fn run(g: &mut SvissrGen, rx: &mut SvissrReceiver, sec: f64, block: usize) -> RxOutput {
        let mut out = RxOutput::default();
        let mut buf = vec![Complex32::default(); block];
        let mut left = (sec * RATE) as usize;
        while left > 0 {
            let n = left.min(block);
            g.generate(&mut buf[..n]);
            rx.process(&buf[..n], &mut out);
            left -= n;
        }
        rx.flush(&mut out);
        out
    }

    #[test]
    fn clean_lines_exact() {
        let mut g = SvissrGen::new(RATE, 14.0, 12_000.0, 30.0, 3);
        g.set_lines(100, 8);
        let mut rx = SvissrReceiver::new(RATE);
        let out = run(&mut g, &mut rx, 3.0, 8192);
        assert!(rx.ok >= 3, "{}", rx.status().text);
        assert_eq!(rx.bad, 0, "{}", rx.status().text);
        let mut l = Line::default();
        let (w, ir1) = rx.picture(0).unwrap();
        let mut seen = 0;
        for line in 100..108 {
            test_line(line, &mut l);
            let row = &ir1[line * w..(line + 1) * w];
            if row.iter().all(|&v| v == 0) {
                continue;
            }
            seen += 1;
            assert_eq!(row, &l.ir[0][..], "line {line}");
        }
        assert!(seen >= 3);
        assert_eq!(out.decodes.len(), 1);
        assert!(out.decodes[0].summary.contains("FY-2 S-VISSR picture 1"));
        assert!(out.images.len() >= 5);
        assert!(out.images.iter().all(|i| i.is_valid()));
    }

    #[test]
    fn noisy_lines_found() {
        // uncoded: at 7 dB the bit error ratio is about 1e-3 (NRZ-M doubles it), the frames are still found
        let mut g = SvissrGen::new(RATE, 7.0, -8000.0, -30.0, 4);
        let mut rx = SvissrReceiver::new(RATE);
        run(&mut g, &mut rx, 3.0, 4096);
        assert!(rx.ok >= 3, "{}", rx.status().text);
        assert!(rx.ber_pre < 0.01, "{}", rx.status().text);
        assert!(rx.line.is_some_and(|l| l < 8));
    }

    #[test]
    fn block_sizes_agree() {
        let mut res = Vec::new();
        for block in [1usize, 37, 4096] {
            let mut g = SvissrGen::new(RATE, 12.0, 0.0, 0.0, 6);
            let mut rx = SvissrReceiver::new(RATE);
            let out = run(&mut g, &mut rx, 2.0, block);
            res.push((
                rx.ok,
                rx.line,
                out.decodes.len(),
                rx.picture(0).map(|p| p.1.to_vec()),
            ));
        }
        assert!(res[0].0 >= 2);
        assert_eq!(res[0], res[1]);
        assert_eq!(res[0], res[2]);
    }

    #[test]
    fn junk_does_not_panic() {
        let mut rx = SvissrReceiver::new(RATE);
        let mut out = RxOutput::default();
        let mut r = Rng::new(9);
        let mut v: Vec<Complex32> = (0..300_000).map(|_| r.cgauss(1.0)).collect();
        v[3] = Complex32::new(f32::NAN, f32::INFINITY);
        rx.process(&v, &mut out);
        rx.process(&[], &mut out);
        rx.flush(&mut out);
        assert!(out.decodes.is_empty());
        let _ = rx.status();
    }
}
