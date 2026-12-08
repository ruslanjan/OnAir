// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! STL link: analogue studio-to-transmitter links (port of `core/src/x40/x40_stl.cpp` and `stl_cfg.h`). The link is FM
//! carrying either the whole stereo composite (mono sum, 19 kHz pilot, 38 kHz stereo difference, RDS 57 kHz, SCA 67 / 92 kHz)
//! or plain mono programme audio. The C++ mode used the broadcast FmReceiver; this crate cannot reach the Rust one (it lives in
//! onair-modes), so it has its own: channel filter, discriminator, pilot PLL, stereo matrix, de-emphasis and 48 kHz stereo
//! audio, with Welch readings of the multiplex (pilot, RDS and SCA presence, audio SNR). On top of it the mode says what it
//! hears: composite stereo, mono, or a wide signal that is not FM (a digital link: named and measured, not decoded). The
//! channel filter follows the signal (Carson on the measured peak deviation and content, or the occupied width, plus a
//! margin) and is centred on the occupied region. Receive only.

use crate::common::*;
use onair_core::{AudioBlock, Generator, ModeId, Param, ParamKind, Receiver, Result};
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("stl");
pub const RATE: f64 = 1_000_000.0;

const FFT: usize = 1024;
const REPORT_SEC: f64 = 0.5;
const DIGITAL_RATIO_DB: f32 = 6.0;
const START_WIDTH: f64 = 400_000.0;
const MIN_WIDTH: f64 = 300_000.0;
const MPX_TARGET: f64 = 500_000.0;
const AUDIO_RATE: f64 = 48_000.0;
const MAX_AUDIO: usize = 2 * 48_000;
const MPX_HOLD: usize = 300_000;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Heard {
    None,
    Stereo,
    Mono,
    Digital,
    Other,
}

/// The pilot PLL: locks θ to the phase of a pilot P·sin(θ).
#[derive(Default)]
struct Pll {
    th: f64,
    w0: f64,
    w: f64,
    i1: f64,
    i2: f64,
    q1: f64,
    q2: f64,
    a: f64,
}

impl Pll {
    fn configure(&mut self, rate: f64) {
        self.w0 = 2.0 * PI * 19000.0 / rate;
        self.a = 1.0 - (-2.0 * PI * 150.0 / rate).exp();
        self.reset();
    }
    fn reset(&mut self) {
        self.th = 0.0;
        self.w = self.w0;
        self.i1 = 0.0;
        self.i2 = 0.0;
        self.q1 = 0.0;
        self.q2 = 0.0;
    }
    fn step(&mut self, x: f64) -> f64 {
        let (s, c) = self.th.sin_cos();
        self.i1 += self.a * (x * c - self.i1);
        self.i2 += self.a * (self.i1 - self.i2);
        self.q1 += self.a * (x * s - self.q1);
        self.q2 += self.a * (self.q1 - self.q2);
        let e = self.i2.atan2(self.q2.abs().max(1e-9));
        self.w = (self.w + 4e-9 * e).clamp(self.w0 * 0.995, self.w0 * 1.005);
        self.th += self.w + 1e-4 * e;
        if self.th > PI {
            self.th -= 2.0 * PI;
        }
        (2.0 * self.th).sin()
    }
}

pub struct StlLink {
    fs: f64,
    // settings
    dev_ref: f64,
    auto_width: bool,
    manual_width: f64,
    deemph_us: f64,
    mode: u8,
    // channel
    chan: Decimator,
    width_now: f64,
    mpx_rate: f64,
    shift: f64,
    osc: (f64, f64),
    rot: (f64, f64),
    prev: C32,
    // composite
    pll: Pll,
    stereo_on: bool,
    aud: Decimator,
    de_m: f64,
    de_s: f64,
    de_a: f64,
    res_pos: f64,
    res_prev: (f32, f32),
    audio: Vec<f32>,
    mpx: Vec<f32>,
    wl: RealWelch,
    wl_n: usize,
    run_mean: f32,
    top3: [f32; 3],
    block_n: usize,
    peak_hz: f32,
    lvl_acc: f64,
    lvl_n: u64,
    // sound meters
    sum_sq: f64,
    sum_n: u64,
    peak_l: f32,
    peak_r: f32,
    rms_db: f32,
    peak_db: f32,
    // spectrum of the capture
    win: Vec<f32>,
    psd: Vec<f64>,
    blk: Vec<C32>,
    n_seg: usize,
    skip: u64,
    samples: u64,
    // readings
    carrier: bool,
    dev_khz: f32,
    cfo_hz: f64,
    snr_db: f32,
    pilot_khz: f32,
    pilot_on: bool,
    rds_khz: f32,
    rds_on: bool,
    sca67_db: f32,
    sca92_db: f32,
    sca67: bool,
    sca92: bool,
    level_db: f32,
    ratio_db: f32,
    flat_db: f32,
    width_khz: f32,
    occ_khz: f32,
    centroid: f64,
    spectral_ok: bool,
    has_region: bool,
    auto_w: f64,
    dev_hold: f64,
    shrink_n: u32,
    settled: bool,
    kind: Heard,
    pending: Heard,
    pend_n: u32,
    have_meas: bool,
    first: bool,
}

impl Default for StlLink {
    fn default() -> Self {
        StlLink {
            fs: 0.0,
            dev_ref: 60_000.0,
            auto_width: true,
            manual_width: 300_000.0,
            deemph_us: 75.0,
            mode: 0,
            chan: Decimator::default(),
            width_now: 0.0,
            mpx_rate: 0.0,
            shift: 0.0,
            osc: (1.0, 0.0),
            rot: (1.0, 0.0),
            prev: C32::new(1.0, 0.0),
            pll: Pll::default(),
            stereo_on: false,
            aud: Decimator::default(),
            de_m: 0.0,
            de_s: 0.0,
            de_a: 1.0,
            res_pos: 0.0,
            res_prev: (0.0, 0.0),
            audio: Vec::new(),
            mpx: Vec::new(),
            wl: RealWelch::default(),
            wl_n: 4096,
            run_mean: 0.0,
            top3: [0.0; 3],
            block_n: 0,
            peak_hz: 0.0,
            lvl_acc: 0.0,
            lvl_n: 0,
            sum_sq: 0.0,
            sum_n: 0,
            peak_l: 0.0,
            peak_r: 0.0,
            rms_db: -120.0,
            peak_db: -120.0,
            win: Vec::new(),
            psd: vec![0.0; FFT],
            blk: Vec::with_capacity(FFT),
            n_seg: 0,
            skip: 0,
            samples: 0,
            carrier: false,
            dev_khz: 0.0,
            cfo_hz: 0.0,
            snr_db: 0.0,
            pilot_khz: 0.0,
            pilot_on: false,
            rds_khz: 0.0,
            rds_on: false,
            sca67_db: -99.0,
            sca92_db: -99.0,
            sca67: false,
            sca92: false,
            level_db: -120.0,
            ratio_db: 0.0,
            flat_db: 0.0,
            width_khz: 0.0,
            occ_khz: 0.0,
            centroid: 0.0,
            spectral_ok: false,
            has_region: false,
            auto_w: START_WIDTH,
            dev_hold: 0.0,
            shrink_n: 0,
            settled: false,
            kind: Heard::None,
            pending: Heard::None,
            pend_n: 0,
            have_meas: false,
            first: true,
        }
    }
}

impl StlLink {
    fn width_wanted(&self) -> f64 {
        if self.auto_width {
            self.auto_w
        } else {
            self.manual_width
        }
    }

    /// (Re)build the channel filter for the width in use: the filter restarts empty.
    fn apply_width(&mut self) {
        let w = self.width_wanted();
        if w == self.width_now {
            return;
        }
        let d = ((self.fs / MPX_TARGET).floor() as usize).max(1);
        let cut = (0.5 * w).min(0.45 * self.fs / d as f64);
        if self.chan.configure(self.fs, d, cut) {
            self.width_now = w;
        }
    }

    fn apply_deemph(&mut self) {
        let r = self.mpx_rate / 10.0;
        self.de_a = if self.deemph_us > 0.0 {
            1.0 - (-1.0 / (self.deemph_us * 1e-6 * r)).exp()
        } else {
            1.0
        };
    }

    fn mpx_sample(&mut self, f: f32) {
        // peak deviation: the third largest excursion of each 5 ms (a click is not a peak)
        let dv = (f - self.run_mean).abs();
        self.run_mean += 2e-5 * (f - self.run_mean);
        let t3 = &mut self.top3;
        if dv > t3[0] {
            *t3 = [dv, t3[0], t3[1]];
        } else if dv > t3[1] {
            *t3 = [t3[0], dv, t3[1]];
        } else if dv > t3[2] {
            t3[2] = dv;
        }
        self.block_n += 1;
        if self.block_n >= (0.005 * self.mpx_rate) as usize {
            self.peak_hz = self.peak_hz.max(self.top3[2]);
            self.top3 = [0.0; 3];
            self.block_n = 0;
        }
        if self.mpx.len() < MPX_HOLD {
            self.mpx.push(f);
        }
        // the composite: the stereo difference from the doubled pilot phase
        let x = f as f64;
        let sub = self.pll.step(x);
        let s = if self.stereo_on { 2.0 * x * sub } else { 0.0 };
        if let Some(a) = self.aud.push(C32::new(x as f32, s as f32)) {
            self.audio_out(a.re as f64, a.im as f64);
        }
    }

    fn audio_out(&mut self, m: f64, s: f64) {
        self.de_m += self.de_a * (m - self.de_m);
        self.de_s += self.de_a * (s - self.de_s);
        let fsc = self.dev_ref * if self.stereo_on { 0.9 } else { 1.0 };
        let m0 = self.de_m - self.cfo_resid();
        let l = ((m0 + self.de_s) / fsc) as f32;
        let r = ((m0 - self.de_s) / fsc) as f32;
        // to 48 kHz by linear interpolation (the input is 50 kHz, band-limited to 15 kHz)
        let step = (self.mpx_rate / 10.0) / AUDIO_RATE;
        while self.res_pos <= 1.0 {
            let t = self.res_pos as f32;
            let lo = self.res_prev.0 + (l - self.res_prev.0) * t;
            let ro = self.res_prev.1 + (r - self.res_prev.1) * t;
            self.sum_sq += 0.5 * ((lo * lo) as f64 + (ro * ro) as f64);
            self.sum_n += 1;
            self.peak_l = self.peak_l.max(lo.abs());
            self.peak_r = self.peak_r.max(ro.abs());
            if self.audio.len() + 2 <= MAX_AUDIO * 2 {
                self.audio.push(lo.clamp(-1.0, 1.0));
                self.audio.push(ro.clamp(-1.0, 1.0));
            }
            self.res_pos += step;
        }
        self.res_pos -= 1.0;
        self.res_prev = (l, r);
    }

    /// the carrier offset left after the shift (the discriminator's mean), removed from the sound
    fn cfo_resid(&self) -> f64 {
        self.run_mean as f64
    }

    fn segment(&mut self) {
        let mut a: Vec<C32> = self
            .blk
            .iter()
            .zip(&self.win)
            .map(|(v, w)| *v * *w)
            .collect();
        fftx(&mut a);
        for (p, v) in self.psd.iter_mut().zip(&a) {
            *p += v.norm_sqr() as f64;
        }
        self.n_seg += 1;
    }

    /// The signal against the floor beside it, from the spectrum of the capture.
    fn spectrum(&mut self) {
        self.spectral_ok = false;
        self.has_region = false;
        self.ratio_db = 0.0;
        self.flat_db = 0.0;
        self.width_khz = 0.0;
        self.occ_khz = 0.0;
        if self.n_seg < 8 {
            return;
        }
        let bin = self.fs / FFT as f64;
        let h = FFT as i64 / 2;
        let mut p = vec![0f64; FFT];
        for k in 0..FFT {
            p[(k + FFT / 2) % FFT] = self.psd[k] / self.n_seg as f64;
        }
        let w_ref = self.auto_w.max(100_000.0);
        let mut edge: Vec<f64> = (0..FFT)
            .filter(|&i| {
                let a = ((i as i64 - h) as f64 * bin).abs();
                a > 0.75 * w_ref && a < 0.4 * self.fs
            })
            .map(|i| p[i])
            .collect();
        if edge.len() < 24 {
            return;
        }
        edge.sort_by(|a, b| a.total_cmp(b));
        let floor_p = edge[edge.len() / 2].max(1e-30);
        let sm: Vec<f64> = (0..FFT)
            .map(|i| {
                let (a, b) = (i.saturating_sub(4), (i + 4).min(FFT - 1));
                p[a..=b].iter().sum::<f64>() / (b - a + 1) as f64
            })
            .collect();
        let lim = (0.4 * self.fs / bin) as i64;
        let mut pk = h;
        for i in (h - lim).max(1)..=(h + lim).min(FFT as i64 - 2) {
            if sm[i as usize] > sm[pk as usize] {
                pk = i;
            }
        }
        self.spectral_ok = true;
        self.ratio_db = (10.0 * (sm[pk as usize].max(1e-30) / floor_p).log10()) as f32;
        if sm[pk as usize] < 2.0 * floor_p {
            return;
        }
        let (mut lo, mut hi) = (pk, pk);
        while lo > (h - lim).max(1) && sm[(lo - 1) as usize] > 2.0 * floor_p {
            lo -= 1;
        }
        while hi < (h + lim).min(FFT as i64 - 2) && sm[(hi + 1) as usize] > 2.0 * floor_p {
            hi += 1;
        }
        let cnt = hi - lo + 1;
        if cnt < 8 {
            return;
        }
        self.occ_khz = (cnt as f64 * bin / 1000.0) as f32;
        self.width_khz = self.occ_khz;
        let (mut sw, mut sf) = (0.0, 0.0);
        for i in lo..=hi {
            let e = (p[i as usize] - floor_p).max(0.0);
            sw += e;
            sf += e * (i - h) as f64 * bin;
        }
        self.centroid = if sw > 0.0 { sf / sw } else { 0.0 };
        let (c0, c1) = (lo + cnt / 10, hi - cnt / 10);
        let mut inn: Vec<f64> = p[c0 as usize..=c1 as usize].to_vec();
        let mean = inn.iter().sum::<f64>() / inn.len() as f64;
        inn.sort_by(|a, b| a.total_cmp(b));
        self.ratio_db = (10.0 * (mean.max(1e-30) / floor_p).log10()) as f32;
        self.flat_db = (10.0 * (inn[inn.len() / 10].max(1e-30) / mean.max(1e-30)).log10()) as f32;
        self.has_region = true;
    }

    /// The readings of the multiplex from the half second just gone.
    fn measure(&mut self) {
        let n_total = self.mpx.len();
        self.carrier = false;
        if n_total < self.wl_n * 2 {
            return;
        }
        let mean = self.mpx.iter().map(|&v| v as f64).sum::<f64>() / n_total as f64;
        self.wl.clear();
        let mut o = 0;
        let mut seg = vec![0f32; self.wl_n];
        while o + self.wl_n <= n_total {
            for (d, s) in seg.iter_mut().zip(&self.mpx[o..o + self.wl_n]) {
                *d = (*s as f64 - mean) as f32;
            }
            self.wl.add(&seg);
            o += self.wl_n / 2;
        }
        let wl = &self.wl;
        let dens = |f0: f64, f1: f64| wl.band(f0, f1) / (f1 - f0);
        let amp = |f0: f64, f1: f64| (2.0 * wl.band(f0, f1)).sqrt();
        let bw = 3.0 * wl.bin_hz();
        let low = dens(30.0, 60_000.0);
        let high = dens(110_000.0, 140_000.0).max(1e-12);
        self.dev_khz = self.peak_hz / 1000.0;
        self.carrier = low > 10.0 * high && self.dev_khz > 2.0;
        self.cfo_hz = mean + self.shift;
        let audio = wl.band(30.0, 15_000.0);
        let gap = dens(15_500.0, 18_000.0).max(1e-12);
        self.snr_db = (10.0 * (audio / (gap * 15_000.0)).max(1e-3).log10()) as f32;
        self.pilot_khz = (amp(19_000.0 - bw, 19_000.0 + bw) / 1000.0) as f32;
        let side = 0.5
            * (amp(19_000.0 - 4.0 * bw, 19_000.0 - 2.0 * bw)
                + amp(19_000.0 + 2.0 * bw, 19_000.0 + 4.0 * bw));
        self.pilot_on =
            self.carrier && self.pilot_khz > 2.0 && self.pilot_khz > 3.0 * (side / 1000.0) as f32;
        self.rds_khz = (amp(54_600.0, 59_400.0) / 1000.0) as f32;
        self.rds_on = self.carrier
            && self.rds_khz > 0.3
            && self.rds_khz > 3.0 * (amp(60_000.0, 62_500.0) / 1000.0) as f32;
        let mut fl: Vec<f64> = Vec::new();
        let mut f = 100_000.0;
        while f + 2000.0 <= 140_000.0 {
            fl.push(wl.band(f, f + 2000.0));
            f += 2000.0;
        }
        fl.sort_by(|a, b| a.total_cmp(b));
        let floor_p = fl.get(fl.len() / 2).copied().unwrap_or(1e-9).max(1e-9);
        let db = |f0: f64, f1: f64| {
            10.0 * (wl.band(f0, f1).max(1e-12) / (floor_p * (f1 - f0) / 2000.0)).log10()
        };
        self.sca67_db = db(63_000.0, 71_000.0) as f32;
        self.sca92_db = db(87_000.0, 97_000.0) as f32;
        self.sca67 = self.carrier && self.sca67_db > 10.0 && amp(63_000.0, 71_000.0) > 300.0;
        self.sca92 = self.carrier && self.sca92_db > 10.0 && amp(87_000.0, 97_000.0) > 300.0;
    }

    /// Channel width and centre follow the link (Carson on the measured deviation and content, or the occupied width).
    fn follow(&mut self) {
        if !self.carrier {
            self.dev_hold *= 0.9;
            return;
        }
        self.dev_hold = (self.dev_hold * 0.9).max(self.dev_khz as f64 * 1000.0);
        let fmax = if self.sca67 || self.sca92 {
            99_000.0
        } else {
            60_000.0
        };
        let mut need = 2.0 * (self.dev_hold.max(20_000.0) + fmax);
        if self.has_region {
            need = need.max(self.occ_khz as f64 * 1000.0);
        }
        need = (need * 1.35 + 10_000.0).clamp(MIN_WIDTH, 0.9 * self.fs);
        if need > self.auto_w * 1.05 {
            self.auto_w = need;
            self.shrink_n = 0;
        } else if need < self.auto_w * 0.8 {
            self.shrink_n += 1;
            if self.shrink_n >= if self.settled { 60 } else { 3 } {
                self.auto_w = need;
                self.shrink_n = 0;
                self.settled = true;
            }
        } else {
            self.shrink_n = 0;
        }
        if self.has_region && (self.centroid - self.shift).abs() > 4000.0 {
            self.shift = self.centroid;
        }
        let w = -2.0 * PI * self.shift / self.fs;
        self.rot = (w.cos(), w.sin());
    }

    fn report(&mut self, out: &mut Sink) {
        self.spectrum();
        self.psd.fill(0.0);
        self.n_seg = 0;
        self.measure();
        self.mpx.clear();
        self.peak_hz = 0.0;
        self.level_db = if self.lvl_n > 0 {
            to_db((self.lvl_acc / self.lvl_n as f64) as f32)
        } else {
            -120.0
        };
        self.lvl_acc = 0.0;
        self.lvl_n = 0;
        if self.sum_n > 0 {
            let rms = (self.sum_sq / self.sum_n as f64).sqrt();
            self.rms_db = (20.0 * rms.max(1e-6).log10()) as f32;
            self.peak_db = 20.0 * self.peak_l.max(self.peak_r).max(1e-6).log10();
        } else {
            self.rms_db = -120.0;
            self.peak_db = -120.0;
        }
        self.sum_sq = 0.0;
        self.sum_n = 0;
        self.peak_l = 0.0;
        self.peak_r = 0.0;
        if self.auto_width {
            self.follow();
        }
        let stereo_allowed = match self.mode {
            2 => false,
            _ => self.pilot_on,
        };
        if stereo_allowed != self.stereo_on {
            self.stereo_on = stereo_allowed;
        }
        let now = if self.carrier {
            if self.pilot_on {
                Heard::Stereo
            } else {
                Heard::Mono
            }
        } else if self.has_region && self.ratio_db >= DIGITAL_RATIO_DB {
            if self.flat_db > -3.0 && self.width_khz >= 60.0 {
                Heard::Digital
            } else {
                Heard::Other
            }
        } else {
            Heard::None
        };
        if self.first {
            self.kind = now;
            self.first = false;
            if now != Heard::None {
                self.announce(out);
            }
        } else if now == self.kind {
            self.pend_n = 0;
        } else if now == self.pending {
            self.pend_n += 1;
            if self.pend_n >= 2 {
                self.kind = now;
                self.pend_n = 0;
                self.announce(out);
            }
        } else {
            self.pending = now;
            self.pend_n = 1;
        }
        self.have_meas = true;
        match self.kind {
            Heard::Stereo | Heard::Mono => out.good(self.snr_db, self.cfo_hz),
            Heard::Digital | Heard::Other => out.energy(),
            Heard::None => {}
        }
    }

    fn announce(&self, out: &mut Sink) {
        let r = self.ratio_db;
        match self.kind {
            Heard::Stereo => out.row(
                "Link",
                "composite stereo",
                format!(
                    "pilot {:.1} kHz, peak deviation {:.1} kHz, offset {:+.1} kHz",
                    self.pilot_khz,
                    self.dev_khz,
                    self.cfo_hz / 1000.0
                ),
                r,
            ),
            Heard::Mono => out.row(
                "Link",
                "mono",
                format!(
                    "no pilot, peak deviation {:.1} kHz, offset {:+.1} kHz",
                    self.dev_khz,
                    self.cfo_hz / 1000.0
                ),
                r,
            ),
            Heard::Digital => out.row(
                "Link",
                "digital-unknown",
                format!(
                    "not FM, {:.0} dB over the floor, about {:.0} kHz wide; not decoded",
                    r, self.width_khz
                ),
                r,
            ),
            Heard::Other => out.row(
                "Link",
                "unknown",
                format!("not FM, {r:.0} dB over the floor"),
                r,
            ),
            Heard::None => out.row("Link", "lost", "no signal", r),
        }
    }
}

impl Decoder for StlLink {
    fn configure(&mut self, fs: f64) -> bool {
        self.fs = fs;
        let d = ((fs / MPX_TARGET).floor() as usize).max(1);
        self.mpx_rate = fs / d as f64;
        if self.mpx_rate < 300_000.0 {
            return false;
        }
        self.width_now = 0.0;
        self.apply_width();
        if self.width_now == 0.0 {
            return false;
        }
        let ad = (self.mpx_rate / 50_000.0).round().max(1.0) as usize;
        if !self.aud.configure(self.mpx_rate, ad, 15_000.0) {
            return false;
        }
        self.mpx_rate = self.chan.out_rate();
        self.pll.configure(self.mpx_rate);
        self.wl_n = 4096;
        self.wl.configure(self.mpx_rate, self.wl_n);
        self.win = (0..FFT)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * i as f64 / FFT as f64).cos()) as f32)
            .collect();
        self.apply_deemph();
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.auto_w = START_WIDTH;
        self.width_now = 0.0;
        self.apply_width();
        self.chan.reset();
        self.aud.reset();
        self.pll.reset();
        self.stereo_on = false;
        self.prev = C32::new(1.0, 0.0);
        self.shift = 0.0;
        self.osc = (1.0, 0.0);
        self.rot = (1.0, 0.0);
        self.de_m = 0.0;
        self.de_s = 0.0;
        self.res_pos = 0.0;
        self.res_prev = (0.0, 0.0);
        self.audio.clear();
        self.mpx.clear();
        self.run_mean = 0.0;
        self.top3 = [0.0; 3];
        self.block_n = 0;
        self.peak_hz = 0.0;
        self.lvl_acc = 0.0;
        self.lvl_n = 0;
        self.sum_sq = 0.0;
        self.sum_n = 0;
        self.peak_l = 0.0;
        self.peak_r = 0.0;
        self.rms_db = -120.0;
        self.peak_db = -120.0;
        self.psd.fill(0.0);
        self.blk.clear();
        self.n_seg = 0;
        self.skip = 0;
        self.samples = 0;
        self.carrier = false;
        self.pilot_on = false;
        self.rds_on = false;
        self.sca67 = false;
        self.sca92 = false;
        self.dev_hold = 0.0;
        self.shrink_n = 0;
        self.settled = false;
        self.has_region = false;
        self.spectral_ok = false;
        self.kind = Heard::None;
        self.pending = Heard::None;
        self.pend_n = 0;
        self.have_meas = false;
        self.first = true;
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            let v = if self.shift != 0.0 {
                let o = C32::new(self.osc.0 as f32, self.osc.1 as f32);
                let (c, sn) = self.osc;
                self.osc = (
                    c * self.rot.0 - sn * self.rot.1,
                    c * self.rot.1 + sn * self.rot.0,
                );
                s * o
            } else {
                s
            };
            if let Some(a) = self.chan.push(v) {
                let d = a * self.prev.conj();
                self.prev = a;
                let f = (d.im.atan2(d.re) as f64 * self.mpx_rate / (2.0 * PI)) as f32;
                self.lvl_acc += a.norm_sqr() as f64;
                self.lvl_n += 1;
                self.mpx_sample(f);
            }
            self.blk.push(s);
            if self.blk.len() == FFT {
                if self.skip & 3 == 0 {
                    self.segment();
                }
                self.skip += 1;
                self.blk.clear();
            }
            self.samples += 1;
            if self.samples as f64 >= REPORT_SEC * self.fs {
                self.samples = 0;
                // keep the oscillator on the unit circle
                let m = self.osc.0.hypot(self.osc.1).max(1e-12);
                self.osc = (self.osc.0 / m, self.osc.1 / m);
                self.report(out);
                self.apply_width();
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        if !self.have_meas {
            t.headline = "waiting for data".into();
            return;
        }
        t.headline = match self.kind {
            Heard::Stereo => format!(
                "composite stereo, peak {:.1} kHz, pilot {:.1} kHz, {}",
                self.dev_khz,
                self.pilot_khz,
                if self.rds_on { "RDS present" } else { "no RDS" }
            ),
            Heard::Mono => format!(
                "mono (no pilot), peak {:.1} kHz, audio SNR {:.0} dB",
                self.dev_khz, self.snr_db
            ),
            Heard::Digital => format!(
                "digital or unknown link (not FM), {:.0} dB over the floor, about {:.0} kHz wide: not decoded",
                self.ratio_db, self.width_khz
            ),
            Heard::Other => format!(
                "unknown signal (not FM), {:.0} dB over the floor",
                self.ratio_db
            ),
            Heard::None => "no link".into(),
        };
        t.fact(
            "what is this",
            match self.kind {
                Heard::Stereo => "composite (stereo multiplex)",
                Heard::Mono => "mono programme audio (or a mono multiplex)",
                Heard::Digital => "digital-unknown",
                Heard::Other => "unknown, not FM",
                Heard::None => "nothing",
            },
        );
        t.fact(
            "peak deviation",
            format!(
                "{:.1} kHz (100 % = {:.0} kHz)",
                self.dev_khz,
                self.dev_ref / 1000.0
            ),
        );
        t.fact(
            "carrier offset",
            format!("{:+.2} kHz", self.cfo_hz / 1000.0),
        );
        t.fact(
            "channel width",
            format!(
                "{:.0} kHz ({})",
                self.width_now / 1000.0,
                if self.auto_width {
                    "automatic: Carson + margin"
                } else {
                    "manual"
                }
            ),
        );
        t.fact("audio SNR", format!("{:.0} dB", self.snr_db));
        t.fact(
            "pilot 19 kHz",
            if self.kind == Heard::Stereo {
                format!("locked, {:.1} kHz", self.pilot_khz)
            } else {
                "absent".into()
            },
        );
        t.fact(
            "RDS",
            if self.rds_on {
                format!(
                    "present, 57 kHz injection {:.1} kHz (not decoded here)",
                    self.rds_khz
                )
            } else {
                "none".into()
            },
        );
        let sca = |on: bool, db: f32| {
            if on {
                format!("{db:.0} dB")
            } else {
                "absent".into()
            }
        };
        t.fact(
            "SCA 67 / 92 kHz",
            format!(
                "{} / {}",
                sca(self.sca67, self.sca67_db),
                sca(self.sca92, self.sca92_db)
            ),
        );
        t.fact(
            "sound level",
            format!("peak {:.0} dBFS, RMS {:.0} dBFS", self.peak_db, self.rms_db),
        );
        t.fact(
            "channel over its floor",
            if self.spectral_ok {
                format!("{:.1} dB (flatness {:.1} dB)", self.ratio_db, self.flat_db)
            } else {
                "not measurable: the channel is as wide as the capture".into()
            },
        );
    }
    fn params(&self) -> Vec<Param> {
        vec![
            Param::int(
                "deviation_khz",
                "100 % deviation (kHz)",
                (self.dev_ref / 1000.0) as i64,
                10,
                150,
            ),
            Param::bool(
                "auto_width",
                "Channel width follows the signal",
                self.auto_width,
            ),
            Param::int(
                "channel_khz",
                "Channel width when manual (kHz)",
                (self.manual_width / 1000.0) as i64,
                100,
                900,
            ),
            Param::new(
                "deemphasis",
                "De-emphasis",
                format!("{}", self.deemph_us as i64),
                ParamKind::Choice(vec!["75".into(), "50".into(), "0".into()]),
            ),
            Param::new(
                "stereo",
                "Stereo",
                ["auto", "stereo", "mono"][self.mode as usize],
                ParamKind::Choice(vec!["auto".into(), "stereo".into(), "mono".into()]),
            ),
        ]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let bad = || onair_core::Error::Unsupported(format!("bad value \"{value}\" for \"{key}\""));
        match key {
            "deviation_khz" => {
                let v: f64 = value.trim().parse().map_err(|_| bad())?;
                if !(10.0..=150.0).contains(&v) {
                    return Err(bad());
                }
                self.dev_ref = v * 1000.0;
            }
            "auto_width" => {
                self.auto_width = match value.trim() {
                    "true" => true,
                    "false" => false,
                    _ => return Err(bad()),
                };
                self.apply_width();
            }
            "channel_khz" => {
                let v: f64 = value.trim().parse().map_err(|_| bad())?;
                if !(100.0..=900.0).contains(&v) {
                    return Err(bad());
                }
                self.manual_width = (v * 1000.0).min(0.9 * self.fs.max(1.0));
                self.apply_width();
            }
            "deemphasis" => {
                self.deemph_us = match value.trim() {
                    "75" => 75.0,
                    "50" => 50.0,
                    "0" => 0.0,
                    _ => return Err(bad()),
                };
                self.apply_deemph();
            }
            "stereo" => {
                self.mode = match value.trim() {
                    "auto" | "stereo" => 0,
                    "mono" => 2,
                    _ => return Err(bad()),
                };
            }
            _ => {
                return Err(onair_core::Error::Unsupported(format!(
                    "no setting \"{key}\""
                )));
            }
        }
        Ok(())
    }
    fn take_audio(&mut self) -> Option<AudioBlock> {
        if self.audio.is_empty() {
            return None;
        }
        Some(AudioBlock {
            rate: AUDIO_RATE as u32,
            channels: 2,
            samples: std::mem::take(&mut self.audio),
        })
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Measure,
        RATE,
        Box::<StlLink>::default(),
    ))
}

// ---- generator: an FM link, composite stereo or mono, 75 us pre-emphasis ----

#[derive(Clone, Copy)]
pub struct Link {
    pub dev: f64,
    pub stereo: bool,
    pub rds: bool,
    pub left: f64,
    pub right: f64,
    pub offset: f64,
    pub cnr_db: f64,
    pub seed: u64,
}

impl Default for Link {
    fn default() -> Self {
        Link {
            dev: 60_000.0,
            stereo: true,
            rds: true,
            left: 0.8,
            right: 0.8,
            offset: 0.0,
            cnr_db: 99.0,
            seed: 1,
        }
    }
}

/// `secs` of the link at `fs`: L a 1 kHz tone, R a 1 kHz tone (amplitudes as given, before pre-emphasis), C/N in 200 kHz.
pub fn link_signal(l: &Link, fs: f64, secs: f64) -> Vec<C32> {
    let tau = 75e-6;
    let w = 2.0 * PI * 1000.0;
    let pre = (1.0 + (w * tau).powi(2)).sqrt();
    let pre_ph = (w * tau).atan();
    let mut r = Rng::new(l.seed);
    let (mut rds_sign, mut next_flip) = (1.0, 0.0);
    let mut m = FmMod::default();
    let mut x: Vec<C32> = (0..(secs * fs) as usize)
        .map(|i| {
            let t = i as f64 / fs;
            let a = pre * (w * t + pre_ph).sin();
            let (lv, rv) = (l.left * a, l.right * a);
            let mut mpx = if l.stereo {
                let tp = 2.0 * PI * 19_000.0 * t;
                l.dev
                    * (0.9 * ((lv + rv) / 2.0 + (lv - rv) / 2.0 * (2.0 * tp).sin())
                        + 0.1 * tp.sin())
            } else {
                l.dev * (lv + rv) / 2.0
            };
            if l.rds {
                if t >= next_flip {
                    rds_sign = if r.bit() == 1 { 1.0 } else { -1.0 };
                    next_flip = t + 1.0 / 1187.5;
                }
                mpx += 2000.0 * rds_sign * (2.0 * PI * 57_000.0 * t).sin();
            }
            m.step(mpx + l.offset, fs)
        })
        .collect();
    if l.cnr_db < 99.0 {
        let p = 10f64.powf(-l.cnr_db / 10.0) * fs / 200_000.0;
        let mut r = Rng::new(l.seed + 100);
        for v in x.iter_mut() {
            *v += r.cnoise((p / 2.0).sqrt());
        }
    }
    x
}

/// Band-limited Gaussian noise of unit power `width` wide over a white floor `over_db` below its density (a digital link).
pub fn digital(fs: f64, secs: f64, width: f64, over_db: f64, seed: u64) -> Vec<C32> {
    let l = 127usize;
    let fc = width / 2.0 / fs;
    let mut h: Vec<f32> = (0..l)
        .map(|i| {
            let m = i as f64 - (l - 1) as f64 / 2.0;
            let s = if m == 0.0 {
                2.0 * fc
            } else {
                (2.0 * PI * fc * m).sin() / (PI * m)
            };
            (s * (0.5 - 0.5 * (2.0 * PI * i as f64 / (l - 1) as f64).cos())) as f32
        })
        .collect();
    let sum: f32 = h.iter().sum();
    h.iter_mut().for_each(|v| *v /= sum);
    let n = (secs * fs) as usize;
    let mut r = Rng::new(seed);
    let w: Vec<C32> = (0..n + l).map(|_| r.cnoise(1.0)).collect();
    let mut x: Vec<C32> = (0..n)
        .map(|i| w[i..i + l].iter().zip(&h).map(|(a, b)| *a * *b).sum())
        .collect();
    let p = x.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / n.max(1) as f64;
    let g = (1.0 / p.max(1e-30)).sqrt() as f32;
    x.iter_mut().for_each(|v| *v *= g);
    let noise_p = fs / width * 10f64.powf(-over_db / 10.0);
    let mut r = Rng::new(seed + 100);
    for v in x.iter_mut() {
        *v += r.cnoise((noise_p / 2.0).sqrt());
    }
    x
}

pub fn generator() -> Box<dyn Generator> {
    let l = Link {
        left: 0.8,
        right: 0.3,
        ..Link::default()
    };
    Box::new(LoopGen::new(ID, link_signal(&l, RATE, 2.0), 0.003, 5))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    /// (SINAD of the 1 kHz tone, its amplitude) of one channel of the audio after the first second
    fn sinad(a: &[f32], ch: usize) -> (f64, f64) {
        let v: Vec<f64> = a
            .iter()
            .skip(ch)
            .step_by(2)
            .skip(48_000)
            .map(|&x| x as f64)
            .collect();
        let n = v.len() as f64;
        if n < 1000.0 {
            return (-99.0, 0.0);
        }
        let mean = v.iter().sum::<f64>() / n;
        let (mut c, mut s, mut tot) = (0.0, 0.0, 0.0);
        for (i, x) in v.iter().enumerate() {
            let w = 2.0 * PI * 1000.0 * i as f64 / 48_000.0;
            c += (x - mean) * w.cos();
            s += (x - mean) * w.sin();
            tot += (x - mean).powi(2);
        }
        let tone = 2.0 * (c * c + s * s) / n / n;
        let rest = (tot / n - tone).max(1e-12);
        (
            10.0 * (tone.max(1e-12) / rest).log10(),
            2.0 * (c * c + s * s).sqrt() / n,
        )
    }

    /// Runs the receiver and collects the audio.
    fn go(x: &[C32], fs: f64) -> (onair_core::RxOutput, Vec<f32>) {
        let mut rx = X40Rx::new(ID, Kind::Measure, fs, Box::<StlLink>::default());
        let mut audio = Vec::new();
        let mut last = onair_core::RxOutput::default();
        for c in x.chunks(4096) {
            let mut o = onair_core::RxOutput::default();
            rx.process(c, &mut o);
            if let Some(a) = o.audio.take() {
                audio.extend(a.samples);
            }
            last.text.extend(o.text);
            last.tables.extend(o.tables);
        }
        (last, audio)
    }

    #[test]
    fn composite_and_mono() {
        for (dev, off) in [(60_000.0, 0.0), (75_000.0, 25_000.0), (60_000.0, -40_000.0)] {
            let x = link_signal(
                &Link {
                    dev,
                    offset: off,
                    cnr_db: 45.0,
                    ..Link::default()
                },
                RATE,
                3.0,
            );
            let (o, a) = go(&x, RATE);
            assert_eq!(
                fact(&o, "what is this"),
                "composite (stereo multiplex)",
                "{dev} {off}: {}",
                status_text(&o)
            );
            assert!(fact(&o, "pilot 19 kHz").starts_with("locked"));
            assert!(fact(&o, "RDS").starts_with("present"));
            let pk = fact_num(&o, "peak deviation");
            assert!(
                pk > 0.85 * dev / 1000.0 && pk < 1.2 * dev / 1000.0,
                "{dev}: peak {pk}"
            );
            assert!(
                (fact_num(&o, "carrier offset") * 1000.0 - off).abs() < 3000.0,
                "{}",
                fact(&o, "carrier offset")
            );
            let (s, amp) = sinad(&a, 0);
            // C/N 45 dB in 200 kHz: the 1 kHz tone at > 30 dB SINAD, at its level (0.8 of full scale where 100 % is the deviation setting)
            assert!(s > 30.0, "{dev} {off}: SINAD {s:.1}");
            assert!(
                (amp - 0.8 * dev / 60_000.0).abs() < 0.12,
                "{dev}: amplitude {amp:.2}"
            );
        }
        for off in [0.0, 30_000.0] {
            let x = link_signal(
                &Link {
                    dev: 40_000.0,
                    stereo: false,
                    rds: false,
                    offset: off,
                    cnr_db: 45.0,
                    ..Link::default()
                },
                RATE,
                3.0,
            );
            let (o, a) = go(&x, RATE);
            assert!(
                fact(&o, "what is this").starts_with("mono"),
                "{off}: {}",
                fact(&o, "what is this")
            );
            assert_eq!(fact(&o, "pilot 19 kHz"), "absent");
            assert!(sinad(&a, 0).0 > 30.0);
        }
    }

    #[test]
    fn stereo_separation_and_threshold() {
        // left only: the right channel holds the tone at least 20 dB lower
        let x = link_signal(
            &Link {
                left: 0.8,
                right: 0.0,
                cnr_db: 45.0,
                ..Link::default()
            },
            RATE,
            3.0,
        );
        let (_, a) = go(&x, RATE);
        let (_, al) = sinad(&a, 0);
        let (_, ar) = sinad(&a, 1);
        assert!(al > 0.5 && ar < 0.1 * al, "left {al:.3} right {ar:.3}");
        // C/N 20 dB in 200 kHz: still named composite stereo
        let x = link_signal(
            &Link {
                cnr_db: 20.0,
                ..Link::default()
            },
            RATE,
            3.0,
        );
        let (o, _) = go(&x, RATE);
        assert_eq!(
            fact(&o, "what is this"),
            "composite (stereo multiplex)",
            "{}",
            status_text(&o)
        );
    }

    #[test]
    fn noise_digital_blocks() {
        for (pw, seed) in [(1e-6, 11u64), (1.0, 12), (100.0, 13)] {
            let mut x = vec![C32::new(0.0, 0.0); (RATE * 3.0) as usize];
            add_noise(&mut x, (pw / 2.0f64).sqrt(), seed);
            let (o, _) = go(&x, RATE);
            assert_eq!(fact(&o, "what is this"), "nothing", "noise {pw}");
            assert!(o.text.is_empty(), "noise {pw}: {:?}", o.text);
        }
        for over in [10.0, 20.0] {
            let x = digital(RATE, 2.0, 220_000.0, over, 21);
            let (o, _) = go(&x, RATE);
            assert_eq!(
                fact(&o, "what is this"),
                "digital-unknown",
                "{over}: {}",
                status_text(&o)
            );
        }
        let x = link_signal(
            &Link {
                cnr_db: 40.0,
                ..Link::default()
            },
            RATE,
            1.5,
        );
        let want = events(&run(receiver().as_mut(), &x, 4096));
        assert!(!want.is_empty());
        for b in [1, 37] {
            assert_eq!(events(&run(receiver().as_mut(), &x, b)), want, "block {b}");
        }
        let mut rx = receiver();
        assert!(rx.set_param("deemphasis", "50").is_ok());
        assert!(rx.set_param("deviation_khz", "abc").is_err());
        robustness(receiver(), RATE);
    }
}
