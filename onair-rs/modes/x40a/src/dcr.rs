// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DCR, Japan's digital convenience radio (ARIB STD-T98 volume 3), port of `core/src/x40/x40_dcr.cpp` and `dcr_plan.h`. The
//! physical layer is NXDN48's (2400 symbols/s 4-level FSK, sync 0xCDF59, PN9, the K = 5 code and CRCs, see `nxdn.rs`) at
//! ±315 / ±945 Hz; above it the 8-symbol RICH, the SACCH message (user code, manufacturer, call type), the PICH call sign
//! and the TCH data blocks. The channel is filtered, FM-demodulated, resampled to 48 kHz, matched-filtered and the sync
//! word found by correlation. When the span holds two or more channels of the 351 MHz plan and the tuning is known, every
//! channel is watched for energy and a decoder is started on each active one (scan). Receive only; voice is counted, not played.

use crate::common::*;
use crate::nxdn::{self, Ch, FRAME_SYM, FSW, FSW_SYM, PAYLOAD_SYM};
use onair_core::{Generator, ModeId, Receiver};
use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::sync::OnceLock;

pub const ID: ModeId = ModeId("dcr");
pub const RATE: f64 = 250_000.0;

const KFS: f64 = 48_000.0;
const YMASK: i64 = 32767;
const UNIT_HZ: f64 = 315.0;
const SPS: i64 = 20;
const SD: i64 = 2 * SPS;

// ---- the channel plan ----

#[derive(Clone, Debug)]
pub struct Channel {
    pub label: String,
    pub hz: f64,
    pub band: u32,
    pub sky: bool,
    pub data_only: bool,
    pub calling: bool,
}

/// Every channel of the plan (351 MHz registered, 467 / 465 MHz and 154 MHz licensed, the relay pairs).
pub fn plan() -> &'static [Channel] {
    static P: OnceLock<Vec<Channel>> = OnceLock::new();
    P.get_or_init(|| {
        let mut v = Vec::new();
        let mut add = |label: String, hz: f64, band: u32, sky: bool, data: bool, calling: bool| {
            v.push(Channel {
                label,
                hz,
                band,
                sky,
                data_only: data,
                calling,
            })
        };
        for n in 1..=82 {
            let hz = if n <= 70 {
                351.2e6 + (n - 1) as f64 * 6250.0
            } else {
                351.03125e6 + (n - 71) as f64 * 6250.0
            };
            add(format!("351 MHz ch {n}"), hz, 351, false, false, n == 15);
        }
        for n in 1..=5 {
            add(
                format!("351 MHz S{n}"),
                351.16875e6 + (n - 1) as f64 * 6250.0,
                351,
                true,
                false,
                false,
            );
        }
        for n in 6..=15 {
            add(
                format!("351 MHz S{n}"),
                351.10625e6 + (n - 6) as f64 * 6250.0,
                351,
                true,
                false,
                false,
            );
        }
        for n in 1..=75 {
            let hz = if n <= 65 {
                467.0e6 + (n - 1) as f64 * 6250.0
            } else {
                465.096875e6 + (n - 66) as f64 * 6250.0
            };
            add(format!("467 MHz ch {n}"), hz, 467, false, false, false);
        }
        for n in 1..=28 {
            let l = if n >= 20 {
                format!("154 MHz ch {n} (data)")
            } else {
                format!("154 MHz ch {n}")
            };
            add(
                l,
                154.44375e6 + (n - 1) as f64 * 6250.0,
                154,
                false,
                n >= 20,
                false,
            );
        }
        for n in 1..=10 {
            add(
                format!("relay D{n} input"),
                465.034375e6 + (n - 1) as f64 * 6250.0,
                467,
                false,
                false,
                false,
            );
            add(
                format!("relay D{n} output"),
                468.796875e6 + (n - 1) as f64 * 6250.0,
                468,
                false,
                false,
                false,
            );
        }
        v
    })
}

/// The plan channel within 1.5 kHz of `hz`.
pub fn find_channel(hz: f64) -> Option<&'static Channel> {
    let mut best = None;
    let mut bd = 1500.0;
    for c in plan() {
        let d = (c.hz - hz).abs();
        if d <= bd {
            bd = d;
            best = Some(c);
        }
    }
    best
}

// ---- helpers ----

fn pearson(v: &[f32], s: &[i32]) -> f32 {
    let n = v.len() as f64;
    let mv = v.iter().map(|&x| x as f64).sum::<f64>() / n;
    let ms = s.iter().map(|&x| x as f64).sum::<f64>() / n;
    let (mut c, mut a, mut b) = (0.0, 0.0, 0.0);
    for (x, y) in v.iter().zip(s) {
        let (x, y) = (*x as f64 - mv, *y as f64 - ms);
        c += x * y;
        a += x * x;
        b += y * y;
    }
    if a > 0.0 && b > 0.0 {
        (c / (a * b).sqrt()) as f32
    } else {
        0.0
    }
}

/// v = g * s + d
fn ls_fit(v: &[f32], s: &[i32]) -> (f64, f64) {
    let n = v.len() as f64;
    let mv = v.iter().map(|&x| x as f64).sum::<f64>() / n;
    let ms = s.iter().map(|&x| x as f64).sum::<f64>() / n;
    let (mut c, mut a) = (0.0, 0.0);
    for (x, y) in v.iter().zip(s) {
        c += (*y as f64 - ms) * (*x as f64 - mv);
        a += (*y as f64 - ms).powi(2);
    }
    let g = if a > 0.0 { c / a } else { 0.0 };
    (g, mv - g * ms)
}

fn nearest_level(v: f64) -> i32 {
    if v >= 2.0 {
        3
    } else if v >= 0.0 {
        1
    } else if v >= -2.0 {
        -1
    } else {
        -3
    }
}

fn hex_of(bits: &[u8]) -> String {
    bits.chunks(8)
        .map(|c| {
            let v = (0..8).fold(0u8, |v, k| v << 1 | c.get(k).copied().unwrap_or(0));
            format!("{v:02X}")
        })
        .collect()
}

// ---- one channel ----

#[derive(Clone, Copy, Default)]
pub struct Stats {
    frames: u64,
    sacch_ok: u64,
    sacch_bad: u64,
    rich_bad: u64,
    pich_ok: u64,
    data_ok: u64,
    data_bad: u64,
    voice_frames: u64,
    calls: u64,
    syncs: u64,
    bursts: u64,
    ber_pct: f64,
    snr_db: f64,
    cfo_hz: f64,
    dev_hz: f64,
    inverted: bool,
}

#[derive(Clone, Default)]
struct Call {
    active: bool,
    uc: u32,
    mfr: u32,
    comm: u32,
    start: f64,
    last: f64,
    frames: u32,
    voice: u32,
    err_bits: f64,
    all_bits: f64,
    csm: String,
}

#[derive(PartialEq, Clone, Copy)]
enum Mode {
    Search,
    Track,
}

struct Chain {
    y: Vec<f32>,
    yn: i64,
    mode: Mode,
    cand_n: i64,
    cand_r: f32,
    fs: i64,
    decoded: bool,
    g: f64,
    d: f64,
    miss: u32,
    bad: u32,
    sh: Vec<f32>,
    shist: Vec<f32>,
    sh_pos: usize,
}

impl Chain {
    fn new() -> Self {
        let n = (2 * SD + 1) as usize;
        let lpf = 0.625 * 2400.0;
        let mut sh = vec![0f32; n];
        let mut sum = 0.0;
        for (k, v) in sh.iter_mut().enumerate() {
            let t = k as f64 - SD as f64;
            let x = 2.0 * lpf / KFS * t;
            let sc = if t == 0.0 {
                1.0
            } else {
                (PI * x).sin() / (PI * x)
            };
            let w = 0.42
                + 0.5 * (PI * t / (SD + 1) as f64).cos()
                + 0.08 * (2.0 * PI * t / (SD + 1) as f64).cos();
            *v = (sc * w) as f32;
            sum += *v as f64;
        }
        sh.iter_mut().for_each(|v| *v /= sum as f32);
        Chain {
            y: vec![0.0; (YMASK + 1) as usize],
            yn: 0,
            mode: Mode::Search,
            cand_n: -1,
            cand_r: 0.0,
            fs: 0,
            decoded: false,
            g: 1.0,
            d: 0.0,
            miss: 0,
            bad: 0,
            sh,
            shist: vec![0.0; 2 * n],
            sh_pos: 0,
        }
    }
    fn init(&mut self) {
        self.shist.fill(0.0);
        self.sh_pos = 0;
        self.y.fill(0.0);
        self.yn = 0;
        self.mode = Mode::Search;
        self.cand_n = -1;
        self.cand_r = 0.0;
        self.miss = 0;
        self.bad = 0;
        self.decoded = false;
    }
    fn push(&mut self, f: f32) {
        let n = self.sh.len();
        self.shist[self.sh_pos] = f;
        self.shist[self.sh_pos + n] = f;
        self.sh_pos = (self.sh_pos + 1) % n;
        let x = &self.shist[self.sh_pos..self.sh_pos + n];
        let acc: f32 = x.iter().zip(self.sh.iter().rev()).map(|(a, b)| a * b).sum();
        self.y[(self.yn & YMASK) as usize] = acc;
        self.yn += 1;
    }
    fn at(&self, i: i64) -> f32 {
        self.y[((i + SD) & YMASK) as usize]
    }
    fn fsw_at(&self, e: i64) -> [f32; FSW_SYM] {
        let mut v = [0f32; FSW_SYM];
        for (k, x) in v.iter_mut().enumerate() {
            *x = self.at(e - (FSW_SYM - 1 - k) as i64 * SPS);
        }
        v
    }
}

struct DcrChan {
    tag: String,
    fs: f64,
    off: f64,
    ph: f64,
    fd: f64,
    step: f64,
    t0: f64,
    nd: u64,
    dec: Decimator,
    nh: Vec<f32>,
    nhist: Vec<C32>,
    n_pos: usize,
    afc_hz: f64,
    rot: (f64, f64),
    rot_step: (f64, f64),
    rot_n: u32,
    prev_z: C32,
    have_f: bool,
    f_prev: f32,
    in_idx: i64,
    pos: f64,
    lvl: f64,
    chain: Chain,
    st: Stats,
    last_good: f64,
    err_bits: f64,
    all_bits: f64,
    rich: u8,
    have_rich: bool,
    asm_bits: [u8; 72],
    asm_type: u32,
    asm_got: usize,
    asm_rem: u32,
    asm_on: bool,
    call: Call,
    last_uc: i64,
    last_csm: String,
    pending_csm: String,
    shown_csm: String,
    last_mfr_key: String,
    last_data: String,
    conf_key: String,
    conf_sec: f64,
    shown_csm_sec: f64,
    last_idle_sec: f64,
    last_mfr_sec: f64,
    last_data_sec: f64,
}

impl DcrChan {
    fn new(tag: &str, fs: f64, off: f64, t0: f64) -> Option<Self> {
        let d = ((fs / 48000.0).floor() as usize).max(1);
        let mut dec = Decimator::default();
        if !dec.configure(fs, d, 8000.0) {
            return None;
        }
        let fd = dec.out_rate();
        // the narrow channel filter: Blackman sinc, -6 dB at 5 kHz
        let nt = (((1.1 * fd / 1000.0).round() as usize) | 1).max(31);
        let fcn = 5000.0 / fd;
        let mut nh = vec![0f32; nt];
        let mut sum = 0.0;
        for (i, v) in nh.iter_mut().enumerate() {
            let m = i as f64 - (nt - 1) as f64 / 2.0;
            let sc = if m == 0.0 {
                2.0 * fcn
            } else {
                (2.0 * PI * fcn * m).sin() / (PI * m)
            };
            let w = 0.42 - 0.5 * (2.0 * PI * i as f64 / (nt - 1) as f64).cos()
                + 0.08 * (4.0 * PI * i as f64 / (nt - 1) as f64).cos();
            *v = (sc * w) as f32;
            sum += *v as f64;
        }
        nh.iter_mut().for_each(|v| *v /= sum as f32);
        let mut c = DcrChan {
            tag: tag.into(),
            fs,
            off,
            ph: 0.0,
            fd,
            step: fd / KFS,
            t0,
            nd: 0,
            dec,
            nhist: vec![C32::new(0.0, 0.0); 2 * nt],
            nh,
            n_pos: 0,
            afc_hz: 0.0,
            rot: (1.0, 0.0),
            rot_step: (1.0, 0.0),
            rot_n: 0,
            prev_z: C32::new(0.0, 0.0),
            have_f: false,
            f_prev: 0.0,
            in_idx: 0,
            pos: 1.0,
            lvl: 0.0,
            chain: Chain::new(),
            st: Stats::default(),
            last_good: -1e9,
            err_bits: 0.0,
            all_bits: 0.0,
            rich: 0,
            have_rich: false,
            asm_bits: [0; 72],
            asm_type: 0,
            asm_got: 0,
            asm_rem: 0,
            asm_on: false,
            call: Call::default(),
            last_uc: -1,
            last_csm: String::new(),
            pending_csm: String::new(),
            shown_csm: String::new(),
            last_mfr_key: String::new(),
            last_data: String::new(),
            conf_key: String::new(),
            conf_sec: -1e9,
            shown_csm_sec: -1e9,
            last_idle_sec: -1e9,
            last_mfr_sec: -1e9,
            last_data_sec: -1e9,
        };
        c.reset_dsp();
        Some(c)
    }

    fn now(&self) -> f64 {
        self.t0 + self.nd as f64 / self.fd
    }

    fn reset_dsp(&mut self) {
        self.dec.reset();
        self.nhist.fill(C32::new(0.0, 0.0));
        self.n_pos = 0;
        self.afc_hz = 0.0;
        self.rot = (1.0, 0.0);
        self.rot_step = (1.0, 0.0);
        self.rot_n = 0;
        self.prev_z = C32::new(0.0, 0.0);
        self.have_f = false;
        self.f_prev = 0.0;
        self.in_idx = 0;
        self.pos = 1.0;
        self.chain.init();
        self.lvl = 0.0;
    }

    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        let dp = -2.0 * PI * self.off / self.fs;
        for &s in x {
            let v = if self.off != 0.0 {
                let r = s * C32::new(self.ph.cos() as f32, self.ph.sin() as f32);
                self.ph += dp;
                if self.ph > PI {
                    self.ph -= 2.0 * PI;
                } else if self.ph < -PI {
                    self.ph += 2.0 * PI;
                }
                r
            } else {
                s
            };
            if let Some(a) = self.dec.push(v) {
                self.nd += 1;
                self.narrow(a, out);
            }
        }
        self.poll(out);
    }

    fn poll(&mut self, out: &mut Sink) {
        if self.call.active && self.now() - self.call.last > 1.5 {
            self.end_call(false, out);
        }
    }
    fn decoding(&self) -> bool {
        self.now() - self.last_good < 6.0
    }
    fn level_db(&self) -> f32 {
        if self.lvl > 0.0 {
            to_db(self.lvl as f32)
        } else {
            -120.0
        }
    }

    fn narrow(&mut self, a: C32, out: &mut Sink) {
        let r = C32::new(self.rot.0 as f32, self.rot.1 as f32);
        let (c, s) = self.rot;
        let (sc, ss) = self.rot_step;
        self.rot = (c * sc - s * ss, c * ss + s * sc);
        self.rot_n += 1;
        if self.rot_n >= 4096 {
            self.rot_n = 0;
            let m = self.rot.0.hypot(self.rot.1).max(1e-12);
            self.rot = (self.rot.0 / m, self.rot.1 / m);
        }
        let n = self.nh.len();
        let inp = a * r;
        self.nhist[self.n_pos] = inp;
        self.nhist[self.n_pos + n] = inp;
        self.n_pos = (self.n_pos + 1) % n;
        let x = &self.nhist[self.n_pos..self.n_pos + n];
        let mut acc = C32::new(0.0, 0.0);
        for (v, h) in x.iter().zip(self.nh.iter()) {
            acc += *v * *h;
        }
        self.demod(acc, out);
    }

    fn afc(&mut self, hz: f64) {
        if (self.afc_hz + hz).abs() > 3500.0 {
            return;
        }
        self.afc_hz += hz;
        let w = -2.0 * PI * self.afc_hz / self.fd;
        self.rot_step = (w.cos(), w.sin());
        self.chain.d -= hz;
    }

    fn demod(&mut self, a: C32, out: &mut Sink) {
        self.lvl = 0.999 * self.lvl + 0.001 * a.norm_sqr() as f64;
        let dz = a * self.prev_z.conj();
        self.prev_z = a;
        let f = (dz.im.atan2(dz.re) as f64 * self.fd / (2.0 * PI)) as f32;
        if !self.have_f {
            self.have_f = true;
            self.f_prev = f;
            self.in_idx = 0;
            return;
        }
        self.in_idx += 1;
        while self.pos <= self.in_idx as f64 {
            let frac = (self.pos - (self.in_idx - 1) as f64) as f32;
            self.chain.push(self.f_prev + (f - self.f_prev) * frac);
            self.pos += self.step;
            self.chain_step(out);
        }
        self.f_prev = f;
    }

    fn sync_ok(v: &[f32], g: f64, d: f64) -> bool {
        if g.abs() < 0.4 * UNIT_HZ || g.abs() > 1.8 * UNIT_HZ {
            return false;
        }
        (0..FSW_SYM).all(|k| nearest_level((v[k] as f64 - d) / g) == FSW[k])
    }

    fn chain_step(&mut self, out: &mut Sink) {
        let last = self.chain.yn - 1 - 2 * SD;
        if last < FSW_SYM as i64 * SPS {
            return;
        }
        if self.chain.mode == Mode::Search {
            let v = self.chain.fsw_at(last);
            let r = pearson(&v, &FSW);
            if r.abs() > 0.85 && r.abs() > self.chain.cand_r {
                let (g, d) = ls_fit(&v, &FSW);
                if Self::sync_ok(&v, g, d) {
                    self.chain.cand_n = last;
                    self.chain.cand_r = r.abs();
                }
            }
            if self.chain.cand_n >= 0 && last - self.chain.cand_n > SPS / 2 {
                let c = &mut self.chain;
                c.fs = c.cand_n;
                c.cand_n = -1;
                c.cand_r = 0.0;
                let v = c.fsw_at(c.fs);
                (c.g, c.d) = ls_fit(&v, &FSW);
                c.mode = Mode::Track;
                c.miss = 0;
                c.decoded = false;
                c.bad = 0;
                self.st.syncs += 1;
                out.energy();
            }
            return;
        }
        if !self.chain.decoded && last >= self.chain.fs + PAYLOAD_SYM as i64 * SPS {
            self.chain.decoded = true;
            let ok = self.decode_frame(out);
            self.chain.bad = if ok { 0 } else { self.chain.bad + 1 };
            if self.chain.bad >= 3 {
                self.chain.mode = Mode::Search;
                self.lost(out);
                return;
            }
        }
        let w = (SPS / 4).max(2);
        let nominal = self.chain.fs + FRAME_SYM as i64 * SPS;
        if last < nominal + w {
            return;
        }
        let c = &mut self.chain;
        let (mut best, mut bn) = (-2f32, nominal);
        let sgn = if c.g > 0.0 { 1.0 } else { -1.0 };
        for e in nominal - w..=nominal + w {
            let r = pearson(&c.fsw_at(e), &FSW) * sgn;
            if r > best {
                best = r;
                bn = e;
            }
        }
        let v = c.fsw_at(bn);
        let (bg, bd) = ls_fit(&v, &FSW);
        let lr = (bg / c.g).abs();
        if best > 0.6
            && bg * c.g > 0.0
            && (Self::sync_ok(&v, bg, bd) || (best > 0.8 && lr > 0.6 && lr < 1.6))
        {
            c.fs = bn;
            c.g = 0.5 * c.g + 0.5 * bg;
            c.d = 0.5 * c.d + 0.5 * bd;
            c.miss = 0;
        } else {
            c.miss += 1;
            if c.miss <= 2 {
                c.fs = nominal;
            } else {
                c.mode = Mode::Search;
                self.lost(out);
                return;
            }
        }
        self.chain.decoded = false;
    }

    fn post(&self, kind: &str, id: &str, text: String, out: &mut Sink) {
        let id = if self.tag.is_empty() {
            id.to_string()
        } else {
            format!("{} {}", self.tag, id)
        };
        out.row(kind, id, text, self.level_db());
    }

    fn decode_frame(&mut self, out: &mut Sink) -> bool {
        let mut v = [0f32; FRAME_SYM];
        let mut lv = [0i32; FRAME_SYM];
        {
            let c = &self.chain;
            for k in 0..FSW_SYM {
                v[k] = c.at(c.fs - (FSW_SYM - 1 - k) as i64 * SPS);
                lv[k] = FSW[k];
            }
            for k in 0..PAYLOAD_SYM {
                v[FSW_SYM + k] = c.at(c.fs + (k + 1) as i64 * SPS);
            }
            for k in FSW_SYM..FRAME_SYM {
                lv[k] = nearest_level((v[k] as f64 - c.d) / c.g);
            }
        }
        let (g, d) = ls_fit(&v, &lv);
        let c = &mut self.chain;
        if g * c.g > 0.0 && g.abs() > 0.5 * c.g.abs() && g.abs() < 2.0 * c.g.abs() {
            c.g = g;
            c.d = d;
        }
        let mut mse = 0.0;
        let mut s = [0f32; PAYLOAD_SYM];
        let mut pn = [0u8; PAYLOAD_SYM];
        nxdn::pn9(&mut pn);
        for k in 0..PAYLOAD_SYM {
            let x = (v[FSW_SYM + k] as f64 - c.d) / c.g;
            let e = x - nearest_level(x) as f64;
            mse += e * e;
            s[k] = (if pn[k] != 0 { -x } else { x }) as f32;
        }
        mse /= PAYLOAD_SYM as f64;
        let snr = 10.0 * (5.0 / mse.max(1e-4)).log10();
        self.st.frames += 1;

        // RICH: F, two reserved bits, M (3), D, even parity; a 0 is +3 / +1, a 1 is -1 / -3
        let mut lb = (0..8).fold(0u8, |b, k| b << 1 | (s[k] < 0.0) as u8);
        let parity_ok = |b: u8| b.count_ones().is_multiple_of(2);
        let mut rich_ok = parity_ok(lb);
        if !rich_ok {
            let mut wk = 0;
            for k in 1..8 {
                if s[k].abs() < s[wk].abs() {
                    wk = k;
                }
            }
            if s[wk].abs() < 1.0 {
                lb ^= 0x80 >> wk;
                rich_ok = parity_ok(lb);
            }
        }
        if rich_ok {
            self.rich = lb;
            self.have_rich = true;
        } else {
            self.st.rich_bad += 1;
            if !self.have_rich {
                return false;
            }
        }
        let f = (self.rich >> 7) & 1;
        let m = (self.rich >> 2) & 7;

        let mut sb = [0f32; 348];
        for k in 0..174 {
            let x = s[8 + k];
            sb[2 * k] = (-x).clamp(-3.0, 3.0);
            sb[2 * k + 1] = (x.abs() - 2.0).clamp(-1.0, 1.0) * 2.0;
        }
        let (mut any, mut sacch_ok) = (false, false);
        let mut info = [0u8; 26];
        if let Some(e) = nxdn::decode(Ch::Sacch, &sb[..60], &mut info) {
            self.st.sacch_ok += 1;
            any = true;
            sacch_ok = true;
            self.add_ber(e, 60);
            self.sacch_unit(&info, out);
        } else {
            self.st.sacch_bad += 1;
        }
        if f == 0 {
            let mut pich = [0u8; 80];
            if let Some(e) = nxdn::decode(Ch::Facch1, &sb[60..204], &mut pich) {
                self.st.pich_ok += 1;
                any = true;
                self.add_ber(e, 144);
                self.call_sign(&pich, out);
            }
            self.st.bursts += 1;
        } else if m != 5 && m != 6 && m != 7 {
            for h in 0..2 {
                let hb = &sb[60 + 144 * h..204 + 144 * h];
                let audio = m == 3 || (m == 1 && h == 1) || (m == 2 && h == 0);
                let coded = m == 4 || (m == 1 && h == 0) || (m == 2 && h == 1);
                if audio {
                    if sacch_ok {
                        self.st.voice_frames += 2;
                        if self.call.active {
                            self.call.voice += 2;
                        }
                    }
                } else if coded {
                    let mut di = [0u8; 80];
                    if let Some(e) = nxdn::decode(Ch::Facch1, hb, &mut di) {
                        self.st.data_ok += 1;
                        any = true;
                        self.add_ber(e, 144);
                        self.data_block(&di, h, out);
                    } else {
                        self.st.data_bad += 1;
                    }
                }
            }
        }
        let (cd, cg) = (self.chain.d, self.chain.g);
        if any {
            self.last_good = self.now();
            self.st.snr_db = if self.st.snr_db == 0.0 {
                snr
            } else {
                0.8 * self.st.snr_db + 0.2 * snr
            };
            self.st.cfo_hz = cd + self.afc_hz;
            self.st.dev_hz = 3.0 * cg.abs();
            self.st.inverted = cg < 0.0;
            out.good(self.st.snr_db as f32, cd + self.afc_hz);
        } else {
            out.bad();
        }
        if self.call.active && self.last_good > self.call.last {
            self.call.last = self.last_good;
        }
        if any && cd.abs() > 250.0 {
            self.afc(0.6 * cd);
        }
        any
    }

    fn add_ber(&mut self, e: u32, n: u32) {
        self.err_bits += e as f64;
        self.all_bits += n as f64;
        self.st.ber_pct = if self.all_bits > 0.0 {
            100.0 * self.err_bits / self.all_bits
        } else {
            0.0
        };
        if self.call.active {
            self.call.err_bits += e as f64;
            self.call.all_bits += n as f64;
        }
    }

    fn sacch_unit(&mut self, info: &[u8; 26], out: &mut Sink) {
        let lead = info[0];
        let wr = (info[1] << 1 | info[2]) as u32;
        let ty = info[3..8].iter().fold(0u32, |t, &b| t << 1 | b as u32);
        let pl = &info[8..26];
        if lead != 0 {
            self.asm_type = ty;
            self.asm_got = 1;
            self.asm_rem = wr;
            self.asm_bits = [0; 72];
            self.asm_bits[..18].copy_from_slice(pl);
            self.asm_on = true;
        } else if self.asm_on
            && ty == self.asm_type
            && self.asm_rem > 0
            && wr == self.asm_rem - 1
            && self.asm_got < 4
        {
            self.asm_bits[18 * self.asm_got..18 * self.asm_got + 18].copy_from_slice(pl);
            self.asm_got += 1;
            self.asm_rem = wr;
        } else {
            self.asm_on = false;
            return;
        }
        if self.asm_rem != 0 {
            return;
        }
        self.asm_on = false;
        let b = self.asm_bits;
        let comm = (b[0] << 1 | b[1]) as u32;
        let uc = b[2..11].iter().fold(0u32, |v, &x| v << 1 | x as u32);
        let mfr = b[11..18].iter().fold(0u32, |v, &x| v << 1 | x as u32);
        let n_extra = 18 * (self.asm_got - 1);
        self.message(self.asm_type, comm, uc, mfr, &b[18..18 + n_extra], out);
    }

    fn comm_name(c: u32) -> &'static str {
        match c {
            0 => "normal",
            1 => "privacy scrambled",
            _ => "reserved",
        }
    }

    /// The CRC-6 of the SACCH passes noise once in 64: a message counts when the same one comes twice in a row.
    fn confirm(&mut self, key: String) -> bool {
        let t = self.now();
        let same = key == self.conf_key && t - self.conf_sec < 1.0;
        self.conf_key = key;
        self.conf_sec = t;
        same
    }

    fn message(&mut self, ty: u32, comm: u32, uc: u32, mfr: u32, extra: &[u8], out: &mut Sink) {
        let who = format!("{uc}:{mfr}:{comm}");
        let now = self.now();
        if ty == 1 {
            let c = &mut self.call;
            if c.active && c.uc == uc && c.mfr == mfr && c.comm == comm {
                c.frames += 1;
                c.last = now;
                self.conf_key = format!("v{who}");
                self.conf_sec = now;
                return;
            }
            if !self.confirm(format!("v{who}")) {
                return;
            }
            self.touch_call(comm, uc, mfr, out);
        } else if ty == 0 {
            if !self.confirm(format!("i{who}")) || self.call.active {
                return;
            }
            if now - self.last_idle_sec > 10.0 {
                self.post(
                    "Idle",
                    &format!("UC {uc}"),
                    format!("idle, user code {uc}"),
                    out,
                );
                self.last_idle_sec = now;
            }
        } else if ty == 30 {
            if self.call.active && self.call.uc == uc && self.call.mfr == mfr {
                self.end_call(true, out);
            }
        } else if (2..=19).contains(&ty) {
            let hx = hex_of(extra);
            let key = format!("{ty}:{who}:{hx}");
            if !self.confirm(format!("m{key}")) {
                return;
            }
            if key == self.last_mfr_key && now - self.last_mfr_sec < 5.0 {
                self.last_mfr_sec = now;
                return;
            }
            self.last_mfr_key = key;
            self.last_mfr_sec = now;
            let n = extra.len();
            self.post(
                "Manufacturer message",
                &format!("UC {uc}"),
                format!(
                    "manufacturer format {}, manufacturer {mfr}, user code {uc}, {n} extra bits{}{}",
                    ty - 1,
                    if n > 0 { ": " } else { "" },
                    hx
                ),
                out,
            );
        } else {
            if !self.confirm(format!("r{ty}:{who}")) {
                return;
            }
            self.post(
                "Unknown message",
                &format!("UC {uc}"),
                format!("reserved message type {ty}, user code {uc}"),
                out,
            );
        }
    }

    fn touch_call(&mut self, comm: u32, uc: u32, mfr: u32, out: &mut Sink) {
        self.last_uc = uc as i64;
        let now = self.now();
        if self.call.active {
            self.end_call(false, out);
        }
        self.call = Call {
            active: true,
            uc,
            mfr,
            comm,
            start: now,
            last: now,
            frames: 1,
            csm: self.pending_csm.clone(),
            ..Call::default()
        };
        self.st.calls += 1;
        let text = format!(
            "user code {uc}{}, manufacturer {mfr}{}, {}{}{}",
            if uc == 0 { " (any)" } else { "" },
            if mfr == 0 { " (common)" } else { "" },
            Self::comm_name(comm),
            if comm == 1 {
                " (privacy key needed for the voice)"
            } else {
                ""
            },
            if self.call.csm.is_empty() {
                String::new()
            } else {
                format!(", call sign {}", self.call.csm)
            }
        );
        self.post("Call", &format!("UC {uc}"), text, out);
    }

    fn end_call(&mut self, released: bool, out: &mut Sink) {
        if !self.call.active {
            return;
        }
        self.call.active = false;
        let c = &self.call;
        let text = format!(
            "user code {}, {:.1} s, {} frames, {} voice frames, bit errors {:.1} %, {}",
            c.uc,
            c.last - c.start,
            c.frames,
            c.voice,
            if c.all_bits > 0.0 {
                100.0 * c.err_bits / c.all_bits
            } else {
                0.0
            },
            if released {
                "end-of-communication message"
            } else {
                "signal lost"
            }
        );
        let id = format!("UC {}", c.uc);
        self.post("Call end", &id, text, out);
        self.pending_csm.clear();
    }

    fn call_sign(&mut self, pich: &[u8; 80], out: &mut Sink) {
        let mut s = String::new();
        for i in 0..9 {
            let d = pich[4 * i..4 * i + 4]
                .iter()
                .fold(0u32, |v, &b| v << 1 | b as u32);
            if d > 9 {
                return;
            }
            s.push(char::from(b'0' + d as u8));
        }
        self.pending_csm = s.clone();
        self.last_csm = s.clone();
        if self.call.active {
            self.call.csm = s.clone();
        }
        let now = self.now();
        if s == self.shown_csm && now - self.shown_csm_sec < 10.0 {
            return;
        }
        self.shown_csm = s.clone();
        self.shown_csm_sec = now;
        self.post(
            "Call sign",
            &s,
            format!("call sign {s} (9-digit BCD, licence or registration number)"),
            out,
        );
    }

    fn data_block(&mut self, bits: &[u8; 80], half: usize, out: &mut Sink) {
        let hx = hex_of(bits);
        let now = self.now();
        if hx == self.last_data && now - self.last_data_sec < 5.0 {
            self.last_data_sec = now;
            return;
        }
        self.last_data = hx.clone();
        self.last_data_sec = now;
        self.post(
            "Data",
            &format!("TCH{}", half + 1),
            format!("80-bit data block (CRC-12 good): {hx}"),
            out,
        );
    }

    fn lost(&mut self, out: &mut Sink) {
        self.end_call(false, out);
        self.have_rich = false;
        self.asm_on = false;
    }
}

// ---- the decoder: one channel, or a scan of the plan channels in the span ----

const FFT_N: usize = 4096;

#[derive(Default)]
pub struct DcrDec {
    fs: f64,
    centre: f64,
    scan: bool,
    plan_in_span: usize,
    cand: Vec<(&'static Channel, f64)>,
    chans: Vec<DcrChan>,
    acc: Vec<f32>,
    win: Vec<f32>,
    blk: Vec<C32>,
    acc_blocks: usize,
    start_of: BTreeMap<String, f64>,
    retired_calls: u64,
    retired_voice: u64,
    retired_frames: u64,
    n_in: u64,
}

impl DcrDec {
    fn now(&self) -> f64 {
        self.n_in as f64 / self.fs.max(1.0)
    }

    fn build(&mut self) {
        self.chans.clear();
        self.start_of.clear();
        self.scan = false;
        self.cand.clear();
        self.retired_calls = 0;
        self.retired_voice = 0;
        self.retired_frames = 0;
        if self.fs <= 0.0 {
            return;
        }
        if self.centre > 0.0 {
            for c in plan().iter().filter(|c| c.band == 351) {
                let off = c.hz - self.centre;
                if off.abs() < 0.42 * self.fs {
                    self.cand.push((c, off));
                }
            }
            if self.cand.len() < 2 {
                self.cand.clear();
                for c in plan().iter().filter(|c| c.band != 351) {
                    let off = c.hz - self.centre;
                    if off.abs() < 0.42 * self.fs {
                        self.cand.push((c, off));
                    }
                }
            }
        }
        self.plan_in_span = self.cand.len();
        if self.plan_in_span >= 2 && self.fs >= 100_000.0 {
            self.scan = true;
            self.acc = vec![0.0; FFT_N];
            self.acc_blocks = 0;
            self.blk.clear();
            self.win = (0..FFT_N)
                .map(|i| (0.5 - 0.5 * (2.0 * PI * i as f64 / FFT_N as f64).cos()) as f32)
                .collect();
            return;
        }
        if let Some(c) = DcrChan::new("", self.fs, 0.0, self.now()) {
            self.chans.push(c);
        }
    }

    fn detect(&mut self, x: &[C32]) {
        for &s in x {
            self.blk.push(s);
            if self.blk.len() == FFT_N {
                for (v, w) in self.blk.iter_mut().zip(self.win.iter()) {
                    *v *= *w;
                }
                fftx(&mut self.blk);
                for (a, v) in self.acc.iter_mut().zip(self.blk.iter()) {
                    *a += v.norm_sqr();
                }
                self.blk.clear();
                self.acc_blocks += 1;
                if (self.acc_blocks * FFT_N) as f64 >= 0.25 * self.fs {
                    self.evaluate();
                    self.acc.fill(0.0);
                    self.acc_blocks = 0;
                }
            }
        }
    }

    fn evaluate(&mut self) {
        let bin = self.fs / FFT_N as f64;
        let p: Vec<f64> = self
            .cand
            .iter()
            .map(|(_, off)| {
                (0..FFT_N)
                    .filter(|&k| {
                        let f = if k < FFT_N / 2 {
                            k as f64
                        } else {
                            k as f64 - FFT_N as f64
                        } * bin;
                        (f - off).abs() <= 2500.0
                    })
                    .map(|k| self.acc[k] as f64)
                    .sum()
            })
            .collect();
        if p.is_empty() {
            return;
        }
        let mut q = p.clone();
        q.sort_by(|a, b| a.total_cmp(b));
        let floor_p = q[q.len() / 5].max(1e-18);
        let now = self.now();
        for (i, (ch, off)) in self.cand.clone().into_iter().enumerate() {
            let strong = p[i] > 10.0 * floor_p;
            let have = self.chans.iter().any(|c| c.tag == ch.label);
            let cooled = self.start_of.get(&ch.label).is_none_or(|t| now - t > 20.0);
            if strong
                && !have
                && cooled
                && self.chans.len() < 8
                && let Some(c) = DcrChan::new(&ch.label, self.fs, off, now)
            {
                self.start_of.insert(ch.label.clone(), now);
                self.chans.push(c);
            }
        }
    }

    fn prune(&mut self) {
        let now = self.now();
        let start_of = &self.start_of;
        let (mut rc, mut rv, mut rf) = (0, 0, 0);
        self.chans.retain(|c| {
            let idle =
                now - c.last_good > 8.0 && now - start_of.get(&c.tag).copied().unwrap_or(0.0) > 8.0;
            if idle && !c.call.active {
                rc += c.st.calls;
                rv += c.st.voice_frames;
                rf += c.st.frames;
                false
            } else {
                true
            }
        });
        self.retired_calls += rc;
        self.retired_voice += rv;
        self.retired_frames += rf;
    }
}

impl Decoder for DcrDec {
    fn configure(&mut self, fs: f64) -> bool {
        self.fs = fs;
        if DcrChan::new("", fs, 0.0, 0.0).is_none() {
            return false;
        }
        self.build();
        true
    }
    fn set_center_hz(&mut self, hz: f64) {
        if hz == self.centre {
            return;
        }
        self.centre = hz;
        if self.fs > 0.0 {
            self.build();
        }
    }
    fn reset(&mut self) {
        self.n_in = 0;
        self.build();
        self.acc.fill(0.0);
        self.acc_blocks = 0;
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        if self.scan {
            self.detect(x);
        }
        for c in self.chans.iter_mut() {
            c.feed(x, out);
        }
        self.n_in += x.len() as u64;
        if self.scan {
            self.prune();
        }
    }
    fn fill(&self, t: &mut Tel) {
        let mut sum = Stats::default();
        let mut active = 0;
        let mut best: Option<&DcrChan> = None;
        for c in &self.chans {
            if c.decoding() {
                active += 1;
            }
            let s = &c.st;
            sum.frames += s.frames;
            sum.sacch_ok += s.sacch_ok;
            sum.sacch_bad += s.sacch_bad;
            sum.rich_bad += s.rich_bad;
            sum.pich_ok += s.pich_ok;
            sum.data_ok += s.data_ok;
            sum.voice_frames += s.voice_frames;
            sum.calls += s.calls;
            if best.is_none_or(|b| c.last_good > b.last_good) {
                best = Some(c);
            }
        }
        sum.calls += self.retired_calls;
        sum.voice_frames += self.retired_voice;
        sum.frames += self.retired_frames;
        let total = self.chans.len();
        match best {
            Some(b) if sum.sacch_ok + sum.pich_ok + sum.data_ok > 0 => {
                let c = &b.call;
                t.headline = if c.active {
                    format!(
                        "{}call: user code {}, manufacturer {}, {}, {} frames",
                        if self.scan && !b.tag.is_empty() {
                            format!("{}: ", b.tag)
                        } else {
                            String::new()
                        },
                        c.uc,
                        c.mfr,
                        if c.comm == 1 {
                            "privacy scrambled"
                        } else {
                            "normal"
                        },
                        c.frames
                    )
                } else {
                    format!(
                        "DCR heard on {total} channel{}: {} calls, no call now",
                        if total == 1 { "" } else { "s" },
                        sum.calls
                    )
                };
            }
            _ => {
                t.headline = if self.scan {
                    format!(
                        "scanning {} channels of the plan, no DCR frame yet",
                        self.plan_in_span
                    )
                } else {
                    "searching for a DCR frame sync (4-level FSK, 2400 Bd)".into()
                };
            }
        }
        if self.centre > 0.0 {
            t.fact(
                "channel",
                match find_channel(self.centre) {
                    Some(c) => format!("{} ({:.5} MHz)", c.label, c.hz / 1e6),
                    None => format!("{:.5} MHz (not on the DCR plan)", self.centre / 1e6),
                },
            );
        }
        t.fact(
            "mode",
            if self.scan {
                format!(
                    "scan: {} plan channels in the span, {total} with a decoder, {active} decoding",
                    self.plan_in_span
                )
            } else {
                "single channel".into()
            },
        );
        if let Some(b) = best {
            let s = &b.st;
            if s.frames > 0 {
                t.fact(
                    "deviation / polarity",
                    format!(
                        "{:.0} Hz outer, {}",
                        s.dev_hz,
                        if s.inverted { "inverted" } else { "normal" }
                    ),
                );
                t.fact("carrier offset", format!("{:+.0} Hz", s.cfo_hz));
                t.fact("bit errors", format!("{:.2} %", s.ber_pct));
            }
            if b.last_uc >= 0 {
                t.fact("last user code", b.last_uc.to_string());
            }
            if !b.last_csm.is_empty() {
                t.fact("last call sign", b.last_csm.clone());
            }
        }
        t.fact(
            "frames",
            format!(
                "{} seen, SACCH {} good / {} bad, RICH parity bad {}",
                sum.frames, sum.sacch_ok, sum.sacch_bad, sum.rich_bad
            ),
        );
        t.fact(
            "voice frames",
            format!(
                "{} counted (AMBE+2, 20 ms each); this mode shows them, it does not play audio",
                sum.voice_frames
            ),
        );
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Decoder,
        RATE,
        Box::<DcrDec>::default(),
    ))
}

// ---- generator: frames from the field definitions, 4-level FSK with a raised-cosine pulse ----

pub type Syms = Vec<i8>;

/// Whitened frame bits in hexadecimal (the standard's test signals) to symbols.
pub fn hex_syms(hex: &str, s: &mut Syms) {
    for c in hex.chars() {
        let v = c.to_digit(16).unwrap_or(0) as u8;
        s.push(nxdn::dibit_to_sym(v >> 2));
        s.push(nxdn::dibit_to_sym(v & 3));
    }
}

/// The standard's chapter 7 test signal: SB0, `n_audio` audio frames, the end frame (user code `uc`).
pub fn spec_transmission(
    sb: &str,
    sc: &str,
    end: &str,
    tch1: &str,
    tch2: &str,
    n_audio: usize,
) -> Syms {
    let mut s = Syms::new();
    for _ in 0..3 {
        s.extend_from_slice(&[3, 3, -3, -3]);
    }
    hex_syms("5775FD", &mut s);
    hex_syms("CDF59", &mut s);
    hex_syms("5F7D", &mut s);
    hex_syms(sb, &mut s);
    hex_syms("82022028832C2AA08399EAAEF82838802E2B", &mut s);
    hex_syms("000A02822028822AAA202280A88A08A0AA02", &mut s);
    for _ in 0..n_audio {
        for h in ["CDF59", "DDDD", sc, tch1, tch2] {
            hex_syms(h, &mut s);
        }
    }
    for h in ["CDF59", "DF5D", end, tch1, tch2] {
        hex_syms(h, &mut s);
    }
    s
}

fn put(v: &mut Vec<u8>, val: u32, n: usize) {
    for i in (0..n).rev() {
        v.push(((val >> i) & 1) as u8);
    }
}

fn sacch_air(lead: u8, wr: u32, ty: u32, pl18: &[u8]) -> [u8; 60] {
    let mut info = vec![lead, ((wr >> 1) & 1) as u8, (wr & 1) as u8];
    put(&mut info, ty, 5);
    info.extend_from_slice(&pl18[..18]);
    let mut air = [0u8; 60];
    let _ = nxdn::encode(Ch::Sacch, &info, &mut air);
    air
}

fn first_unit(comm: u32, uc: u32, mfr: u32) -> Vec<u8> {
    let mut b = Vec::new();
    put(&mut b, comm, 2);
    put(&mut b, uc, 9);
    put(&mut b, mfr, 7);
    b
}

pub struct FrameGen {
    pub s: Syms,
    rng: u32,
}

impl FrameGen {
    pub fn new(seed: u32) -> Self {
        FrameGen {
            s: Syms::new(),
            rng: seed,
        }
    }
    fn rnd(&mut self) -> u32 {
        self.rng = self.rng.wrapping_mul(1664525).wrapping_add(1013904223);
        self.rng >> 16
    }
    fn voice_bits(&mut self) -> [u8; 144] {
        let mut t = [0u8; 144];
        for v in t.iter_mut() {
            *v = (self.rnd() & 1) as u8;
        }
        t
    }
    fn frame(&mut self, f: u8, m: u8, sacch: &[u8; 60], t1: &[u8; 144], t2: &[u8; 144]) {
        let v = [f, 0, 0, (m >> 2) & 1, (m >> 1) & 1, m & 1, 0];
        let mut b8 = [0u8; 8];
        b8[..7].copy_from_slice(&v);
        b8[7] = v.iter().sum::<u8>() & 1;
        let mut pay = [0i8; PAYLOAD_SYM];
        for k in 0..8 {
            pay[k] = if b8[k] != 0 { -3 } else { 3 };
        }
        let mut bits = [0u8; 348];
        bits[..60].copy_from_slice(sacch);
        bits[60..204].copy_from_slice(t1);
        bits[204..].copy_from_slice(t2);
        for k in 0..174 {
            pay[8 + k] = nxdn::dibit_to_sym(bits[2 * k] << 1 | bits[2 * k + 1]);
        }
        let mut pn = [0u8; PAYLOAD_SYM];
        nxdn::pn9(&mut pn);
        self.s.extend(FSW.iter().map(|&v| v as i8));
        for k in 0..PAYLOAD_SYM {
            self.s.push(if pn[k] != 0 { -pay[k] } else { pay[k] });
        }
    }
    fn preamble(&mut self) {
        for _ in 0..3 {
            self.s.extend_from_slice(&[3, 3, -3, -3]);
        }
        hex_syms("5775FD", &mut self.s);
    }
    /// Synchronous burst: the voice message in the SACCH, the call sign in the PICH.
    pub fn sb0(&mut self, comm: u32, uc: u32, mfr: u32, csm: &str) {
        self.preamble();
        let sa = sacch_air(1, 0, 1, &first_unit(comm, uc, mfr));
        let mut info = [0u8; 80];
        for (i, c) in csm.bytes().take(9).enumerate() {
            let d = c.wrapping_sub(b'0');
            for k in 0..4 {
                info[4 * i + k] = (d >> (3 - k)) & 1;
            }
        }
        let mut pich = [0u8; 144];
        let _ = nxdn::encode(Ch::Facch1, &info, &mut pich);
        self.frame(0, 4, &sa, &pich, &[0; 144]);
    }
    pub fn audio(&mut self, comm: u32, uc: u32, mfr: u32, n: usize) {
        let sa = sacch_air(1, 0, 1, &first_unit(comm, uc, mfr));
        for _ in 0..n {
            let (t1, t2) = (self.voice_bits(), self.voice_bits());
            self.frame(1, 3, &sa, &t1, &t2);
        }
    }
    pub fn end(&mut self, comm: u32, uc: u32, mfr: u32) {
        let sa = sacch_air(1, 0, 30, &first_unit(comm, uc, mfr));
        let (t1, t2) = (self.voice_bits(), self.voice_bits());
        self.frame(1, 5, &sa, &t1, &t2);
    }
    pub fn mfr_message(
        &mut self,
        ty: u32,
        comm: u32,
        uc: u32,
        mfr: u32,
        units: usize,
        extra: &[u8],
        reps: usize,
    ) {
        for _ in 0..reps {
            for u in 0..units {
                let pl: Vec<u8> = if u == 0 {
                    first_unit(comm, uc, mfr)
                } else {
                    (0..18)
                        .map(|i| extra.get(18 * (u - 1) + i).copied().unwrap_or(0))
                        .collect()
                };
                let sa = sacch_air((u == 0) as u8, (units - 1 - u) as u32, ty, &pl);
                let (t1, t2) = (self.voice_bits(), self.voice_bits());
                self.frame(1, 5, &sa, &t1, &t2);
            }
        }
    }
    pub fn data(&mut self, comm: u32, uc: u32, mfr: u32, a: &[u8], b: &[u8], n: usize) {
        let sa = sacch_air(1, 0, 1, &first_unit(comm, uc, mfr));
        let (mut t1, mut t2) = ([0u8; 144], [0u8; 144]);
        let _ = nxdn::encode(Ch::Facch1, a, &mut t1);
        let _ = nxdn::encode(Ch::Facch1, b, &mut t2);
        for _ in 0..n {
            self.frame(1, 4, &sa, &t1, &t2);
        }
    }
}

/// A transmission and the silence after it.
pub struct Seg {
    pub sym: Syms,
    pub gap: f64,
}

#[derive(Clone, Copy)]
pub struct Imp {
    pub fs: f64,
    pub offset_hz: f64,
    pub cfo_hz: f64,
    pub clock_ppm: f64,
    pub snr_db: f64,
    pub amp: f64,
    pub invert: bool,
    pub dev_scale: f64,
    pub seed: u64,
}
impl Default for Imp {
    fn default() -> Self {
        Imp {
            fs: RATE,
            offset_hz: 0.0,
            cfo_hz: 0.0,
            clock_ppm: 0.0,
            snr_db: 99.0,
            amp: 0.05,
            invert: false,
            dev_scale: 1.0,
            seed: 1,
        }
    }
}

/// The frequency of the transmissions at 96 kHz (NaN: no carrier), raised-cosine pulses (roll-off 0.2).
pub fn shape(segs: &[Seg], lead: f64, dev_scale: f64, invert: bool) -> Vec<f64> {
    let (rate, sps) = (96000.0, 40usize);
    let unit = 315.0 * dev_scale;
    let span = 4 * sps;
    let g: Vec<f64> = (0..=2 * span)
        .map(|j| {
            let t = (j as f64 - span as f64) / sps as f64;
            let a = 0.2;
            let sinc = if t.abs() < 1e-9 {
                1.0
            } else {
                (PI * t).sin() / (PI * t)
            };
            let d = 1.0 - 4.0 * a * a * t * t;
            let c = if d.abs() < 1e-9 {
                PI / 4.0
            } else {
                (PI * a * t).cos() / d
            };
            sinc * c
        })
        .collect();
    let mut f = vec![f64::NAN; (lead * rate) as usize];
    for sg in segs {
        let n = sg.sym.len() * sps + 2 * span;
        let mut y = vec![0.0; n];
        for (k, &s) in sg.sym.iter().enumerate() {
            for (j, gv) in g.iter().enumerate() {
                y[k * sps + j] += s as f64 * unit * gv;
            }
        }
        f.extend(
            y[span..n - span]
                .iter()
                .map(|&v| if invert { -v } else { v }),
        );
        f.extend(std::iter::repeat_n(f64::NAN, (sg.gap * rate) as usize));
    }
    f
}

/// Add the channel to `x`.
pub fn render(x: &mut [C32], f: &[f64], m: &Imp) {
    let step = 96000.0 * (1.0 + m.clock_ppm * 1e-6) / m.fs;
    let (mut pos, mut ph) = (0.0f64, 0.0f64);
    let off = m.offset_hz + m.cfo_hz;
    for v in x.iter_mut() {
        let k = pos as usize;
        if k + 1 >= f.len() {
            break;
        }
        let (a, b) = (f[k], f[k + 1]);
        if !a.is_nan() && !b.is_nan() {
            let fq = a + (b - a) * (pos - k as f64) + off;
            ph = (ph + 2.0 * PI * fq / m.fs) % (2.0 * PI);
            *v += C32::new((m.amp * ph.cos()) as f32, (m.amp * ph.sin()) as f32);
        }
        pos += step;
    }
}

/// Noise for the carrier-to-noise ratio in 6.25 kHz.
pub fn noise(x: &mut [C32], m: &Imp) {
    if m.snr_db >= 99.0 {
        return;
    }
    let nb = m.amp * m.amp / 10f64.powf(m.snr_db / 10.0);
    let sg = (nb * m.fs / 6250.0 / 2.0).sqrt();
    let mut r = Rng::new(m.seed * 7919 + 3);
    for v in x.iter_mut() {
        *v += r.cnoise(sg);
    }
}

pub fn capture(segs: &[Seg], m: &Imp, lead: f64, tail: f64) -> Vec<C32> {
    let f = shape(segs, lead, m.dev_scale, m.invert);
    let mut x = vec![
        C32::new(0.0, 0.0);
        (f.len() as f64 / 96000.0 * m.fs) as usize + (tail * m.fs) as usize
    ];
    render(&mut x, &f, m);
    noise(&mut x, m);
    x
}

/// One call: SB0 with the call sign, `n` audio frames, the end frame.
pub fn tx_syms(uc: u32, mfr: u32, comm: u32, csm: &str, n: usize) -> Syms {
    let mut g = FrameGen::new(777 + uc);
    g.sb0(comm, uc, mfr, csm);
    g.audio(comm, uc, mfr, n);
    g.end(comm, uc, mfr);
    g.s
}

pub fn generator() -> Box<dyn Generator> {
    let segs = [
        Seg {
            sym: tx_syms(1, 0, 0, "100000001", 12),
            gap: 0.6,
        },
        Seg {
            sym: tx_syms(511, 5, 1, "123456789", 12),
            gap: 0.6,
        },
    ];
    let m = Imp {
        amp: 0.5,
        ..Imp::default()
    };
    Box::new(LoopGen::new(ID, capture(&segs, &m, 0.3, 0.5), 0.005, 11))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    fn rx_at(fs: f64) -> X40Rx {
        X40Rx::new(ID, Kind::Decoder, fs, Box::<DcrDec>::default())
    }
    fn field<'a>(d: &'a onair_core::Decode, k: &str) -> &'a str {
        d.fields
            .iter()
            .find(|x| x.0 == k)
            .map(|x| x.1.as_str())
            .unwrap_or("")
    }
    fn find(o: &onair_core::RxOutput, kind: &str, id: &str, text: &str) -> bool {
        o.decodes.iter().any(|d| {
            field(d, "kind") == kind
                && field(d, "id").contains(id)
                && field(d, "text").contains(text)
        })
    }
    fn calls(o: &onair_core::RxOutput, prefix: &str) -> Vec<String> {
        o.decodes
            .iter()
            .filter(|d| field(d, "kind") == "Call" && field(d, "id").starts_with(prefix))
            .map(|d| field(d, "id").to_string())
            .collect()
    }
    struct Tx {
        uc: u32,
        mfr: u32,
        comm: u32,
        csm: String,
    }
    fn sweep(count: usize, seed: u32) -> Vec<Tx> {
        let ucs = [1, 0, 511, 256, 255, 100, 2, 384, 77, 5, 9, 33];
        let mfrs = [0, 5, 127, 64, 0, 33, 1, 0];
        let mut r = seed;
        (0..count)
            .map(|i| {
                r = r.wrapping_mul(1664525).wrapping_add(1013904223);
                let mut csm = String::new();
                for k in 0..9 {
                    csm.push(char::from(b'0' + ((r >> (k + 4)) % 10) as u8));
                    r = r.wrapping_mul(22695477).wrapping_add(1);
                }
                Tx {
                    uc: ucs[i % 12],
                    mfr: mfrs[i % 8],
                    comm: if i % 3 == 2 { 1 } else { 0 },
                    csm,
                }
            })
            .collect()
    }
    fn segs(txs: &[Tx], gap: f64) -> Vec<Seg> {
        txs.iter()
            .map(|t| Seg {
                sym: tx_syms(t.uc, t.mfr, t.comm, &t.csm, 6),
                gap,
            })
            .collect()
    }
    /// (found in order, wrong)
    fn score(o: &onair_core::RxOutput, txs: &[Tx], label: &str) -> (usize, usize) {
        let pre = if label.is_empty() {
            "UC ".to_string()
        } else {
            format!("{label} UC ")
        };
        let got = calls(o, &pre);
        let (mut found, mut gi) = (0, 0);
        for t in txs {
            let want = format!("{pre}{}", t.uc);
            if let Some(k) = (gi..got.len()).find(|&k| got[k] == want) {
                found += 1;
                gi = k + 1;
            }
        }
        (found, got.len().saturating_sub(found))
    }

    #[test]
    fn plan_table() {
        let n351 = plan().iter().filter(|c| c.band == 351).count();
        assert_eq!(n351, 97);
        let hz = |l: &str| plan().iter().find(|c| c.label == l).map_or(-1.0, |c| c.hz);
        assert!((hz("351 MHz ch 15") - 351.2875e6).abs() < 1.0);
        assert!((hz("351 MHz ch 82") - 351.1e6).abs() < 1.0);
        assert!((hz("351 MHz S15") - 351.1625e6).abs() < 1.0);
        assert!((hz("467 MHz ch 75") - 465.153125e6).abs() < 1.0);
        assert!((hz("relay D10 output") - 468.853125e6).abs() < 1.0);
        assert!(find_channel(351.2875e6 + 300.0).is_some_and(|c| c.calling));
        assert!(find_channel(100e6).is_none());
    }

    #[test]
    fn standard_test_frames() {
        // ARIB STD-T98 chapter 7: user code test 1 (UC 1) and the private communication test (UC 511, scrambled)
        let sigs = [
            (
                "C60DB46E960168D",
                "8E4DB4AD8F1D6FC",
                "4CAADE8B26E4F28288C68A7429A4ECD00822",
                "CEA2FC018CECDA0AA0EE8A7E2B26CCF88A08",
                1,
                "normal",
            ),
            (
                "FF0F705A9A1BBAB",
                "B74F70998307BDA",
                "EA8AACD526C46E1AAE6B36177F4F559B4B03",
                "C0A8A77326001E8E205EB25A2946C92D4193",
                511,
                "privacy scrambled",
            ),
        ];
        for fs in [48_000.0, RATE] {
            for (sb, end, t1, t2, uc, comm) in sigs {
                let s = Seg {
                    sym: spec_transmission(sb, sb, end, t1, t2, 24),
                    gap: 0.5,
                };
                let x = capture(
                    &[s],
                    &Imp {
                        fs,
                        ..Imp::default()
                    },
                    0.3,
                    2.0,
                );
                let o = run(&mut rx_at(fs), &x, 4096);
                let id = format!("UC {uc}");
                assert!(
                    find(&o, "Call", &id, comm),
                    "{fs} UC {uc}: {:?}",
                    o.decodes.iter().map(|d| &d.summary).collect::<Vec<_>>()
                );
                assert!(find(&o, "Call sign", "100000001", ""));
                assert!(find(&o, "Call end", &id, "end-of-communication message"));
                let vf = fact_num(&o, "voice frames");
                assert!((88.0..=100.0).contains(&vf), "{vf}");
            }
        }
    }

    #[test]
    fn impairments() {
        // (name, fs, cfo, ppm, snr, dev, inverted)
        let cases = [
            ("clean 48 ksps", 48_000.0, 0.0, 0.0, 99.0, 1.0, false),
            ("carrier -2000 Hz", 48_000.0, -2000.0, 0.0, 99.0, 1.0, false),
            (
                "carrier +2000 Hz, 250 ksps",
                RATE,
                2000.0,
                0.0,
                99.0,
                1.0,
                false,
            ),
            ("clock +150 ppm", 48_000.0, 0.0, 150.0, 99.0, 1.0, false),
            (
                "reversed, deviation x 0.85",
                48_000.0,
                0.0,
                -150.0,
                99.0,
                0.85,
                true,
            ),
            ("deviation x 1.15", 48_000.0, 300.0, 0.0, 99.0, 1.15, false),
            (
                "18 dB in 6.25 kHz, +1000 Hz",
                48_000.0,
                1000.0,
                0.0,
                18.0,
                1.0,
                false,
            ),
            (
                "20 dB, 100 ppm, reversed",
                48_000.0,
                0.0,
                100.0,
                20.0,
                1.0,
                true,
            ),
        ];
        for (name, fs, cfo, ppm, snr, dev, inv) in cases {
            let txs = sweep(8, 11);
            let m = Imp {
                fs,
                cfo_hz: cfo,
                clock_ppm: ppm,
                snr_db: snr,
                dev_scale: dev,
                invert: inv,
                seed: 5,
                ..Imp::default()
            };
            let o = run(
                &mut rx_at(fs),
                &capture(&segs(&txs, 0.6), &m, 0.3, 2.0),
                4096,
            );
            let (found, wrong) = score(&o, &txs, "");
            let noisy = snr < 99.0;
            assert!(
                found >= if noisy { 7 } else { 8 } && wrong == 0,
                "{name}: {found} of 8, {wrong} wrong"
            );
            let csm = o
                .decodes
                .iter()
                .filter(|d| field(d, "kind") == "Call sign")
                .count();
            assert!(csm >= if noisy { 6 } else { 8 }, "{name}: {csm} call signs");
            if !noisy {
                assert!(find(&o, "Call", "UC 511", "privacy scrambled"), "{name}");
            }
        }
    }

    #[test]
    fn messages_and_data() {
        let mut g = FrameGen::new(4242);
        let ex: Vec<u8> = (0..54).map(|i| ((i * 7 + 3) % 5 < 2) as u8).collect();
        g.sb0(0, 21, 3, "123456789");
        g.mfr_message(2, 0, 21, 3, 1, &[], 6);
        g.mfr_message(5, 0, 22, 4, 2, &ex, 4);
        g.mfr_message(9, 0, 23, 5, 4, &ex, 3);
        let da: Vec<u8> = (0..80).map(|i| ((i * 5 + 1) % 3 == 0) as u8).collect();
        let db: Vec<u8> = (0..80).map(|i| ((i * 3 + 2) % 7 < 3) as u8).collect();
        g.data(0, 24, 0, &da, &db, 6);
        let fs = 48_000.0;
        let m = Imp {
            fs,
            cfo_hz: 900.0,
            ..Imp::default()
        };
        let x = capture(&[Seg { sym: g.s, gap: 0.5 }], &m, 0.3, 2.5);
        let o = run(&mut rx_at(fs), &x, 4096);
        assert!(find(
            &o,
            "Manufacturer message",
            "UC 21",
            "manufacturer format 1, manufacturer 3, user code 21, 0 extra bits"
        ));
        assert!(find(
            &o,
            "Manufacturer message",
            "UC 22",
            &format!("18 extra bits: {}", hex_of(&ex[..18]))
        ));
        assert!(find(
            &o,
            "Manufacturer message",
            "UC 23",
            &format!("54 extra bits: {}", hex_of(&ex[..54]))
        ));
        assert!(find(&o, "Data", "TCH1", &hex_of(&da)) && find(&o, "Data", "TCH2", &hex_of(&db)));
        assert!(find(&o, "Call sign", "123456789", ""));
        // block sizes give the same rows
        let want = events(&o);
        for b in [1, 37] {
            assert_eq!(events(&run(&mut rx_at(fs), &x, b)), want, "block {b}");
        }
    }

    #[test]
    fn noise_false_and_scan() {
        // noise, a carrier and an FM tone: no rows
        let fs = 48_000.0;
        let mut r = Rng::new(99);
        let (mut ph, mut ph2) = (0f64, 0f64);
        for mode in 0..3 {
            let x: Vec<C32> = (0..(fs * 30.0) as usize)
                .map(|_| {
                    let mut v = r.cnoise(0.02);
                    if mode == 1 {
                        ph += 2.0 * PI * 1000.0 / fs;
                        v += C32::new(0.1 * ph.cos() as f32, 0.1 * ph.sin() as f32);
                    }
                    if mode == 2 {
                        ph2 += 2.0 * PI * 1000.0 / fs;
                        ph += 2.0 * PI * 2500.0 * ph2.sin() / fs;
                        v += C32::new(0.1 * ph.cos() as f32, 0.1 * ph.sin() as f32);
                    }
                    v
                })
                .collect();
            assert!(
                run(&mut rx_at(fs), &x, 4096).decodes.is_empty(),
                "mode {mode}"
            );
        }
        // scan: three channels of the 351 MHz plan at different levels, tuned to 351.3 MHz at 250 ksps
        let centre = 351.3e6;
        let labels = ["351 MHz ch 15", "351 MHz ch 30", "351 MHz ch 5"];
        let amps = [0.05, 0.03, 0.02];
        let mut x: Vec<C32> = Vec::new();
        let mut all = Vec::new();
        for k in 0..3 {
            let mut txs = sweep(3, 31 + k as u32);
            for (i, t) in txs.iter_mut().enumerate() {
                t.uc = 10 * (k as u32 + 1) + i as u32;
            }
            let ch = plan()
                .iter()
                .find(|c| c.label == labels[k])
                .map_or(0.0, |c| c.hz);
            let m = Imp {
                fs: RATE,
                offset_hz: ch - centre,
                amp: amps[k],
                cfo_hz: 300.0 * (k as f64 - 1.0),
                ..Imp::default()
            };
            let f = shape(
                &segs(&txs, 0.5 + 0.2 * k as f64),
                0.3 + 0.35 * k as f64,
                1.0,
                false,
            );
            if x.is_empty() {
                x = vec![
                    C32::new(0.0, 0.0);
                    (f.len() as f64 / 96000.0 * RATE) as usize + (2.5 * RATE) as usize
                ];
            }
            render(&mut x, &f, &m);
            all.push(txs);
        }
        noise(
            &mut x,
            &Imp {
                fs: RATE,
                amp: 0.05,
                snr_db: 30.0,
                seed: 9,
                ..Imp::default()
            },
        );
        let mut rx = receiver();
        rx.set_tuning(centre, 0.0);
        let o = run(rx.as_mut(), &x, 4096);
        for k in 0..3 {
            let (found, wrong) = score(&o, &all[k], labels[k]);
            assert!(
                found == 3 && wrong == 0,
                "{}: {found} of 3, {wrong} wrong",
                labels[k]
            );
        }
        assert!(
            fact(&o, "mode").starts_with("scan:"),
            "{}",
            fact(&o, "mode")
        );
        assert!(fact(&o, "channel").contains("351 MHz"));
        robustness(receiver(), RATE);
    }
}
