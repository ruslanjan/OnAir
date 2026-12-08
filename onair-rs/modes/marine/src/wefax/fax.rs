// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Weather fax (radiofax) on USB audio: the decoder, the synthetic test chart and the test transmission. Port of
//! core/src/marine/marine_fax.cpp.
//!
//! Facts used (fldigi src/wefax/wefax.cxx, which follows HAMFAX and ITU-T T.3 / WMO No. 386):
//!  - image width = IOC x pi cut to an integer: 576 -> 1809, 288 -> 904
//!  - start tone 300 Hz (IOC 576) or 675 Hz (IOC 288), stop tone 450 Hz (5 s), then 10 s of black
//!  - black 1500 Hz, white 2300 Hz, carrier 1900 Hz, deviation +-400 Hz
//!  - phasing line: white for the first and the last 2.5 % of the line, black in between, then one white line
//!
//! The decoder: an FM discriminator around 1900 Hz (narrow and wide low pass), running sums of the frequency so the
//! mean over any fractional interval costs two look-ups; a tone detector (start / stop tones, 10 Hz bins 200..800
//! Hz); a pulse detector that locks the line start and the line period on the phasing lines (least squares, the slant
//! comes from it); the picture lines; without start tone and phasing the line period is found by correlating the
//! signal with itself one line later and the picture is rolled to its frame.

use std::collections::VecDeque;
use std::f64::consts::PI;

pub const BLACK_HZ: f64 = 1500.0;
pub const WHITE_HZ: f64 = 2300.0;
const CENTRE_HZ: f64 = 1900.0;
const WIDE_SNR_DB: f64 = 22.0;
const LPM_CHOICES: [i32; 6] = [60, 90, 100, 120, 180, 240];
const BINS: usize = 61;
const REF_K: i64 = 8;
const REF_R: i64 = 8;

/// Image width for an index of cooperation: IOC x pi, cut to a whole number (576 -> 1809, 288 -> 904).
pub fn image_width(ioc: i32) -> usize {
    if ioc > 0 {
        (f64::from(ioc) * PI) as usize
    } else {
        0
    }
}

fn bessel0(x: f64) -> f64 {
    let (mut s, mut t) = (1.0, 1.0);
    for k in 1..40 {
        let q = x / (2.0 * f64::from(k));
        t *= q * q;
        s += t;
        if t < 1e-12 * s {
            break;
        }
    }
    s
}

/// Decoder state: 0 waiting for the start tone, 1 phasing, 2 receiving, 3 stopped.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct FaxStatus {
    pub state: i32,
    pub ioc: i32,
    pub lpm: i32,
    pub lines: usize,
    pub slant_ppm: f64,
    pub tone_hz: f64,
    pub snr_db: f64,
    pub black_hz: f64,
    pub phasing_lines: i32,
    pub width: usize,
}

#[derive(Debug, Clone, Copy)]
struct Pulse {
    c: f64,
    w: f64,
}

type Cplx = num_complex::Complex<f64>;

pub struct FaxDecoder {
    // settings
    pub lpm_set: i32,
    pub ioc_set: i32,
    pub max_lines: usize,
    manual_ppm: f64,
    pub auto_slant: bool,
    pub noise_filter: bool,

    pub st: FaxStatus,
    /// The picture: grey, row-major, 0 black .. 255 white; `width` x `height`.
    pub pix: Vec<u8>,
    pub width: usize,
    pub height: usize,
    /// Changes with every change of the picture.
    pub seq: u64,

    fs: f64,
    taps: Vec<f64>,
    taps_w: Vec<f64>,
    dl: Vec<Cplx>,
    dl_pos: usize,
    osc: Cplx,
    rot: Cplx,
    osc_count: u32,
    dc_x: f64,
    dc_y: f64,
    dc_r: f64,
    z_prev: Cplx,
    z_prev_w: Cplx,
    avg_pow: f64,
    alpha_pow: f64,
    prev_f: f64,
    avg_pow_w: f64,
    prev_fw: f64,

    cum: Vec<f64>,
    cum2: Vec<f64>,
    cum_w: Vec<f64>,
    base: i64,
    n_aud: i64,

    sm_l: usize,
    sm: Vec<f64>,
    sm_i: usize,
    sm_sum: f64,
    prev_sm: f64,
    prev_pos: f64,
    hi: bool,
    up_x: f64,
    dn_x: f64,
    rise_t: f64,
    d_hat: f64,
    d_tone: f64,
    tone_seen: bool,
    pulses: VecDeque<Pulse>,
    chain: Vec<Pulse>,

    nw: usize,
    hop: usize,
    aring: Vec<f32>,
    a_pos: usize,
    hann: Vec<f32>,
    ctab: Vec<f32>,
    stab: Vec<f32>,
    xw: Vec<f32>,
    hann_sum: f64,
    tone_kind: i32,
    tone_run: i32,
    tone_miss: i32,
    tone_fired: i32,
    tone_none: i32,
    tone_onset: i64,
    tone_fsum: f64,
    tone_ref_f: f64,

    locked: bool,
    fit_i: Vec<f64>,
    fit_c: Vec<f64>,
    fit_a: f64,
    fit_p: f64,
    ph_idx: i32,
    fail_count: i32,
    first_fail: i32,
    phasing_pass: i32,
    fb_avg: f64,
    fw_avg: f64,
    levels_seen: bool,
    snr_avg: f64,
    img_w: usize,
    img_start: f64,
    p_nom: f64,
    p_use: f64,
    est_ppm: f64,
    applied_manual: f64,
    fb_use: f64,
    fw_use: f64,
    row_idx: usize,

    free_from: i64,
    free_next: i64,
    free_hits: i32,
    free_lpm: i32,
    free_run: bool,
    ref_lag: i64,
    ref_acc: [f64; (2 * REF_R + 1) as usize],
    ref_rows: i32,
    period_dirty: bool,
    sm_d: i64,

    fr: Vec<f64>,
    ff: Vec<f64>,
    dd: Vec<f64>,
    nv_avg: f64,
}

impl FaxDecoder {
    pub fn new(rate: f64) -> FaxDecoder {
        let mut d = FaxDecoder {
            lpm_set: 0,
            ioc_set: 0,
            max_lines: 8000,
            manual_ppm: 0.0,
            auto_slant: true,
            noise_filter: true,
            st: FaxStatus::default(),
            pix: Vec::new(),
            width: 0,
            height: 0,
            seq: 0,
            fs: 12000.0,
            taps: Vec::new(),
            taps_w: Vec::new(),
            dl: Vec::new(),
            dl_pos: 0,
            osc: Cplx::new(1.0, 0.0),
            rot: Cplx::new(1.0, 0.0),
            osc_count: 0,
            dc_x: 0.0,
            dc_y: 0.0,
            dc_r: 0.99,
            z_prev: Cplx::default(),
            z_prev_w: Cplx::default(),
            avg_pow: 0.0,
            alpha_pow: 0.0,
            prev_f: CENTRE_HZ,
            avg_pow_w: 0.0,
            prev_fw: CENTRE_HZ,
            cum: vec![0.0],
            cum2: vec![0.0],
            cum_w: vec![0.0],
            base: 0,
            n_aud: 0,
            sm_l: 48,
            sm: Vec::new(),
            sm_i: 0,
            sm_sum: 0.0,
            prev_sm: 0.0,
            prev_pos: 0.0,
            hi: false,
            up_x: f64::NAN,
            dn_x: f64::NAN,
            rise_t: f64::NAN,
            d_hat: 0.0,
            d_tone: 0.0,
            tone_seen: false,
            pulses: VecDeque::new(),
            chain: Vec::new(),
            nw: 1200,
            hop: 600,
            aring: Vec::new(),
            a_pos: 0,
            hann: Vec::new(),
            ctab: Vec::new(),
            stab: Vec::new(),
            xw: Vec::new(),
            hann_sum: 0.0,
            tone_kind: 0,
            tone_run: 0,
            tone_miss: 0,
            tone_fired: 0,
            tone_none: 0,
            tone_onset: 0,
            tone_fsum: 0.0,
            tone_ref_f: 0.0,
            locked: false,
            fit_i: Vec::new(),
            fit_c: Vec::new(),
            fit_a: 0.0,
            fit_p: 0.0,
            ph_idx: 0,
            fail_count: 0,
            first_fail: 0,
            phasing_pass: 0,
            fb_avg: BLACK_HZ,
            fw_avg: WHITE_HZ,
            levels_seen: false,
            snr_avg: 0.0,
            img_w: 0,
            img_start: 0.0,
            p_nom: 6000.0,
            p_use: 6000.0,
            est_ppm: 0.0,
            applied_manual: 0.0,
            fb_use: BLACK_HZ,
            fw_use: WHITE_HZ,
            row_idx: 0,
            free_from: 0,
            free_next: 0,
            free_hits: 0,
            free_lpm: 0,
            free_run: false,
            ref_lag: 0,
            ref_acc: [0.0; (2 * REF_R + 1) as usize],
            ref_rows: 0,
            period_dirty: false,
            sm_d: 8,
            fr: Vec::new(),
            ff: Vec::new(),
            dd: Vec::new(),
            nv_avg: -1.0,
        };
        d.configure(rate);
        d
    }

    fn configure(&mut self, rate: f64) {
        self.fs = if rate.is_finite() {
            rate.max(4000.0)
        } else {
            12000.0
        };
        let fs = self.fs;
        let n = ((3.62 * fs / 600.0).ceil() as usize) | 1;
        let design = |cut: f64| -> Vec<f64> {
            let fc = cut / fs;
            let beta = 5.65;
            let mut h: Vec<f64> = (0..n)
                .map(|i| {
                    let m = i as f64 - (n - 1) as f64 / 2.0;
                    let sinc = if m == 0.0 {
                        2.0 * fc
                    } else {
                        (2.0 * PI * fc * m).sin() / (PI * m)
                    };
                    let r = 2.0 * i as f64 / (n - 1) as f64 - 1.0;
                    sinc * bessel0(beta * (1.0 - r * r).max(0.0).sqrt()) / bessel0(beta)
                })
                .collect();
            let s: f64 = h.iter().sum();
            for t in h.iter_mut() {
                *t /= s;
            }
            h
        };
        self.taps = design(1300.0);
        self.taps_w = design(2000.0);
        self.dl = vec![Cplx::default(); n];
        self.rot = Cplx::from_polar(1.0, -2.0 * PI * CENTRE_HZ / fs);
        self.alpha_pow = 1.0 / (0.05 * fs);
        self.dc_r = 1.0 - 2.0 * PI * 20.0 / fs;
        self.sm_l = ((0.004 * fs).round() as usize).max(3);
        self.nw = ((0.1 * fs).round() as usize).max(64) & !1;
        self.hop = self.nw / 2;
        self.aring = vec![0.0; self.nw];
        self.hann = (0..self.nw)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * (i as f64 + 0.5) / self.nw as f64).cos()) as f32)
            .collect();
        self.hann_sum = self.hann.iter().map(|&v| f64::from(v)).sum();
        self.ctab = vec![0.0; BINS * self.nw];
        self.stab = vec![0.0; BINS * self.nw];
        for b in 0..BINS {
            let w = 2.0 * PI * (200.0 + 10.0 * b as f64) / fs;
            for i in 0..self.nw {
                self.ctab[b * self.nw + i] = (w * i as f64).cos() as f32;
                self.stab[b * self.nw + i] = (w * i as f64).sin() as f32;
            }
        }
        self.xw = vec![0.0; self.nw];
        self.reset();
    }

    pub fn set_slant_ppm(&mut self, ppm: f64) {
        if ppm.is_finite() {
            self.manual_ppm = ppm.clamp(-2000.0, 2000.0);
        }
    }
    pub fn slant_ppm(&self) -> f64 {
        self.manual_ppm
    }

    pub fn reset(&mut self) {
        self.dl.iter_mut().for_each(|v| *v = Cplx::default());
        self.dl_pos = 0;
        self.osc = Cplx::new(1.0, 0.0);
        self.osc_count = 0;
        self.z_prev = Cplx::default();
        self.z_prev_w = Cplx::default();
        self.dc_x = 0.0;
        self.dc_y = 0.0;
        self.avg_pow = 0.0;
        self.avg_pow_w = 0.0;
        self.prev_f = CENTRE_HZ;
        self.prev_fw = CENTRE_HZ;
        self.cum = vec![0.0];
        self.cum2 = vec![0.0];
        self.cum_w = vec![0.0];
        self.base = 0;
        self.n_aud = 0;
        self.sm = vec![0.0; self.sm_l];
        self.sm_i = 0;
        self.sm_sum = 0.0;
        self.prev_sm = 0.0;
        self.prev_pos = 0.0;
        self.hi = false;
        self.up_x = f64::NAN;
        self.dn_x = f64::NAN;
        self.rise_t = f64::NAN;
        self.d_hat = 0.0;
        self.d_tone = 0.0;
        self.tone_seen = false;
        self.pulses.clear();
        self.chain.clear();
        self.aring.iter_mut().for_each(|v| *v = 0.0);
        self.a_pos = 0;
        self.tone_kind = 0;
        self.tone_run = 0;
        self.tone_miss = 0;
        self.tone_fired = 0;
        self.tone_none = 0;
        self.locked = false;
        self.fit_i.clear();
        self.fit_c.clear();
        self.ph_idx = 0;
        self.fail_count = 0;
        self.first_fail = 0;
        self.phasing_pass = 0;
        self.levels_seen = false;
        self.fb_avg = BLACK_HZ;
        self.fw_avg = WHITE_HZ;
        self.snr_avg = 0.0;
        self.row_idx = 0;
        self.img_w = 0;
        self.free_from = 0;
        self.free_next = 0;
        self.free_hits = 0;
        self.free_lpm = 0;
        self.free_run = false;
        self.ref_rows = 0;
        self.period_dirty = false;
        let ioc = if self.ioc_set > 0 { self.ioc_set } else { 576 };
        self.st = FaxStatus {
            ioc,
            lpm: if self.lpm_set > 0 { self.lpm_set } else { 120 },
            black_hz: BLACK_HZ,
            ..FaxStatus::default()
        };
        self.pix.clear();
        self.width = 0;
        self.height = 0;
        self.seq += 1;
    }

    // ---- running sums

    fn integ(&self, c: &[f64], x: f64) -> f64 {
        let y = x + 0.5;
        if !y.is_finite() {
            return *c.last().unwrap_or(&0.0);
        }
        let mut m = y.floor() as i64;
        let mut fr = y - m as f64;
        if m < self.base {
            m = self.base;
            fr = 0.0;
        }
        if m >= self.n_aud {
            return *c.last().unwrap_or(&0.0);
        }
        let i = (m - self.base) as usize;
        match (c.get(i), c.get(i + 1)) {
            (Some(&a), Some(&b)) => a + fr * (b - a),
            _ => *c.last().unwrap_or(&0.0),
        }
    }
    fn mean_f(&self, a: f64, b: f64) -> f64 {
        if b - a == 0.0 {
            return self.prev_f;
        }
        (self.integ(&self.cum, b) - self.integ(&self.cum, a)) / (b - a)
    }
    fn mean_f2(&self, a: f64, b: f64) -> f64 {
        if b - a == 0.0 {
            return self.prev_f * self.prev_f;
        }
        (self.integ(&self.cum2, b) - self.integ(&self.cum2, a)) / (b - a)
    }

    fn trim(&mut self) {
        let keep = (12.0 * self.fs) as usize + 16;
        if self.cum.len() <= 2 * keep {
            return;
        }
        let drop = self.cum.len() - keep;
        self.cum.drain(..drop);
        self.cum2.drain(..drop);
        self.cum_w.drain(..drop);
        self.base += drop as i64;
        let (o1, o2, o3) = (self.cum[0], self.cum2[0], self.cum_w[0]);
        self.cum.iter_mut().for_each(|v| *v -= o1);
        self.cum2.iter_mut().for_each(|v| *v -= o2);
        self.cum_w.iter_mut().for_each(|v| *v -= o3);
    }

    fn discriminate(
        fs: f64,
        alpha: f64,
        y: Cplx,
        zp: &mut Cplx,
        ap: &mut f64,
        pf: &mut f64,
    ) -> f64 {
        let pw = y.norm_sqr();
        *ap += (pw - *ap) * alpha;
        let d = y * zp.conj();
        let f = if d.norm() <= 0.002 * *ap || pw < 1e-14 {
            *pf
        } else {
            CENTRE_HZ + d.im.atan2(d.re) * fs / (2.0 * PI)
        };
        *zp = y;
        let f = if f.is_finite() {
            f.clamp(1250.0, 2550.0)
        } else {
            CENTRE_HZ
        };
        *pf = f;
        f
    }

    fn block(&mut self, a: &[f32]) {
        let n = self.taps.len();
        for &xin in a {
            let xin = if xin.is_finite() { f64::from(xin) } else { 0.0 };
            let xd = xin - self.dc_x + self.dc_r * self.dc_y;
            self.dc_x = xin;
            self.dc_y = xd;
            let x = xd as f32;
            self.aring[self.a_pos] = x;
            self.a_pos += 1;
            if self.a_pos == self.nw {
                self.a_pos = 0;
            }
            self.osc *= self.rot;
            self.osc_count += 1;
            if self.osc_count >= 4096 {
                self.osc_count = 0;
                self.osc /= self.osc.norm();
            }
            self.dl[self.dl_pos] = self.osc * f64::from(x);
            let (mut y, mut yw) = (Cplx::default(), Cplx::default());
            let mut idx = self.dl_pos;
            for i in 0..n {
                y += self.dl[idx] * self.taps[i];
                yw += self.dl[idx] * self.taps_w[i];
                idx = if idx == 0 { n - 1 } else { idx - 1 };
            }
            self.dl_pos += 1;
            if self.dl_pos == n {
                self.dl_pos = 0;
            }
            let (fs, al) = (self.fs, self.alpha_pow);
            let f = Self::discriminate(
                fs,
                al,
                y,
                &mut self.z_prev,
                &mut self.avg_pow,
                &mut self.prev_f,
            );
            let fw = Self::discriminate(
                fs,
                al,
                yw,
                &mut self.z_prev_w,
                &mut self.avg_pow_w,
                &mut self.prev_fw,
            );
            let (c1, c2, c3) = (
                *self.cum.last().unwrap_or(&0.0),
                *self.cum2.last().unwrap_or(&0.0),
                *self.cum_w.last().unwrap_or(&0.0),
            );
            self.cum.push(c1 + f);
            self.cum2.push(c2 + f * f);
            self.cum_w.push(c3 + fw);
            self.n_aud += 1;
            self.edge_step(f);
        }
        self.trim();
    }

    fn edge_step(&mut self, f: f64) {
        self.sm_sum += f - self.sm[self.sm_i];
        self.sm[self.sm_i] = f;
        self.sm_i += 1;
        if self.sm_i == self.sm_l {
            self.sm_i = 0;
        }
        let sl = self.sm_l as i64;
        if self.n_aud < sl {
            return;
        }
        let v = self.sm_sum / self.sm_l as f64;
        let pos = (self.n_aud - 1) as f64 - (self.sm_l - 1) as f64 / 2.0;
        let mid = CENTRE_HZ + self.d_hat;
        let hyst = 120.0;
        if self.n_aud > sl {
            if !self.hi {
                if v > mid && self.prev_sm <= mid {
                    self.up_x = self.prev_pos
                        + (mid - self.prev_sm) / (v - self.prev_sm) * (pos - self.prev_pos);
                }
                if v > mid + hyst {
                    self.hi = true;
                    self.rise_t = self.up_x;
                }
            } else {
                if v < mid && self.prev_sm >= mid {
                    self.dn_x = self.prev_pos
                        + (mid - self.prev_sm) / (v - self.prev_sm) * (pos - self.prev_pos);
                }
                if v < mid - hyst {
                    self.hi = false;
                    if !self.rise_t.is_nan() && !self.dn_x.is_nan() && self.dn_x > self.rise_t {
                        self.on_pulse(0.5 * (self.rise_t + self.dn_x), self.dn_x - self.rise_t);
                    }
                    self.rise_t = f64::NAN;
                }
            }
        }
        self.prev_sm = v;
        self.prev_pos = pos;
    }

    fn plausible_spacing(&self, sp: f64) -> bool {
        if self.lpm_set > 0 {
            let pn = self.fs * 60.0 / f64::from(self.lpm_set);
            return (sp - pn).abs() < 0.03 * pn;
        }
        sp > self.fs * 60.0 / 260.0 && sp < self.fs * 60.0 / 55.0
    }

    fn on_pulse(&mut self, c: f64, w: f64) {
        if self.st.state == 2 {
            return;
        }
        self.pulses.push_back(Pulse { c, w });
        while self.pulses.len() > 64 {
            self.pulses.pop_front();
        }
        if self.locked {
            return;
        }
        let mut ok = true;
        if let (Some(first), Some(last)) = (self.chain.first(), self.chain.last()) {
            let sp = c - last.c;
            if self.chain.len() == 1 {
                ok = self.plausible_spacing(sp);
            } else {
                let r = (last.c - first.c) / (self.chain.len() - 1) as f64;
                ok = (sp - r).abs() < 0.02 * r;
            }
            if ok {
                let fr = w / sp;
                ok = fr > 0.03 && fr < 0.08;
            }
        }
        if ok {
            self.chain.push(Pulse { c, w });
        } else {
            self.chain = vec![Pulse { c, w }];
        }
        if self.chain.len() >= 6 {
            self.try_lock();
        }
    }

    fn try_lock(&mut self) {
        let n = self.chain.len();
        let sp = (self.chain[n - 1].c - self.chain[0].c) / (n - 1) as f64;
        let mut lpm = self.lpm_set;
        if lpm <= 0 {
            let est = 60.0 * self.fs / sp;
            lpm = 0;
            for cand in LPM_CHOICES {
                if (est / f64::from(cand) - 1.0).abs() < 0.03 {
                    lpm = cand;
                }
            }
            if lpm == 0 {
                self.chain.clear();
                return;
            }
        }
        self.st.lpm = lpm;
        self.p_nom = self.fs * 60.0 / f64::from(lpm);
        self.fit_i.clear();
        self.fit_c.clear();
        let mut ws: Vec<f64> = self.chain.iter().map(|p| p.w).collect();
        ws.sort_by(f64::total_cmp);
        let w_med = ws[ws.len() / 2];
        for (i, p) in self.chain.iter().enumerate() {
            if p.w > 0.8 * w_med {
                self.fit_i.push(i as f64);
                self.fit_c.push(p.c);
            }
        }
        self.ph_idx = n as i32;
        self.fail_count = 0;
        self.phasing_pass = n as i32;
        self.levels_seen = false;
        self.chain.clear();
        self.refit();
        self.locked = true;
        if self.st.state != 1 {
            self.st.state = 1;
            if self.ioc_set > 0 {
                self.st.ioc = self.ioc_set;
            }
        }
    }

    fn refit(&mut self) {
        let n = self.fit_i.len();
        let (mut si, mut sc, mut sii, mut sic) = (0.0, 0.0, 0.0, 0.0);
        for i in 0..n {
            si += self.fit_i[i];
            sc += self.fit_c[i];
            sii += self.fit_i[i] * self.fit_i[i];
            sic += self.fit_i[i] * self.fit_c[i];
        }
        let mut p = self.p_nom;
        if n >= 3 {
            let nf = n as f64;
            let den = nf * sii - si * si;
            if den > 0.0 {
                p = (nf * sic - si * sc) / den;
            }
            if !((p / self.p_nom - 1.0).abs() <= 0.01) {
                p = self.p_nom;
            }
        }
        self.fit_p = p;
        self.fit_a = if n > 0 { (sc - p * si) / n as f64 } else { 0.0 };
        self.est_ppm = (p / self.p_nom - 1.0) * 1e6;
        self.st.slant_ppm = self.est_ppm + self.manual_ppm;
    }

    fn tone_block(&mut self) {
        let nw = self.nw;
        let mut mean = 0.0;
        for i in 0..nw {
            let v = self.aring[(self.a_pos + i) % nw];
            self.xw[i] = v;
            mean += f64::from(v);
        }
        mean /= nw as f64;
        let mut pwr = 0.0;
        for i in 0..nw {
            let v = self.xw[i] - mean as f32;
            pwr += f64::from(v) * f64::from(v);
            self.xw[i] = v * self.hann[i];
        }
        pwr /= nw as f64;
        let mut mag = [0f64; BINS];
        let mut bp = 0;
        for b in 0..BINS {
            let c = &self.ctab[b * nw..(b + 1) * nw];
            let s = &self.stab[b * nw..(b + 1) * nw];
            let (mut re, mut im) = (0f32, 0f32);
            for i in 0..nw {
                re += self.xw[i] * c[i];
                im += self.xw[i] * s[i];
            }
            mag[b] = (f64::from(re) * f64::from(re) + f64::from(im) * f64::from(im)).sqrt();
            if mag[b] > mag[bp] {
                bp = b;
            }
        }
        let mut kind = 0;
        let mut f_tone = 0.0;
        let mut r = 0.0;
        if pwr > 1e-12 && mag[bp] > 0.0 {
            let mut delta = 0.0;
            if bp > 0 && bp < BINS - 1 && mag[bp - 1] > 0.0 && mag[bp + 1] > 0.0 {
                let (l, c0, rr) = (mag[bp - 1].ln(), mag[bp].ln(), mag[bp + 1].ln());
                let den = l - 2.0 * c0 + rr;
                if den < 0.0 {
                    delta = (0.5 * (l - rr) / den).clamp(-0.5, 0.5);
                }
            }
            f_tone = 200.0 + 10.0 * (bp as f64 + delta);
            let dd = delta.abs();
            let g = if dd < 1e-9 {
                1.0
            } else {
                ((PI * dd).sin() / (PI * dd)) / (1.0 - dd * dd)
            };
            let amp = 2.0 * mag[bp] / (self.hann_sum * g);
            r = (0.5 * amp * amp / pwr).min(0.999);
            if r >= 0.35 {
                if (f_tone - 300.0).abs() <= 55.0 {
                    kind = 1;
                } else if (f_tone - 675.0).abs() <= 55.0 {
                    kind = 2;
                } else if (f_tone - 450.0).abs() <= 55.0 {
                    kind = 3;
                }
            }
        }
        if kind != 0 {
            self.st.tone_hz = f_tone;
            self.st.snr_db = 10.0 * (r / (1.001 - r)).log10();
        }
        let win_start = self.n_aud - nw as i64;
        if kind != 0 && kind == self.tone_kind && (f_tone - self.tone_ref_f).abs() < 8.0 {
            self.tone_run += 1;
            self.tone_miss = 0;
            self.tone_fsum += f_tone;
        } else if kind != 0 {
            self.tone_kind = kind;
            self.tone_run = 1;
            self.tone_miss = 0;
            self.tone_onset = win_start;
            self.tone_fsum = f_tone;
            self.tone_ref_f = f_tone;
            self.tone_none = 0;
        } else if self.tone_run > 0 && self.tone_miss < 1 {
            self.tone_miss += 1;
        } else {
            self.tone_run = 0;
            self.tone_kind = 0;
            self.tone_miss = 0;
            self.tone_none += 1;
            if self.tone_none >= 3 {
                self.tone_fired = 0;
            }
        }
        if self.tone_kind != 0 && self.tone_fired != self.tone_kind {
            let need = if self.tone_kind == 3 { 8 } else { 14 };
            if self.tone_run >= need {
                self.tone_fired = self.tone_kind;
                let f_mean = self.tone_fsum / f64::from(self.tone_run);
                if self.tone_kind == 3 {
                    self.on_stop_tone();
                } else {
                    let k = self.tone_kind;
                    self.on_start_tone(k, f_mean - if k == 1 { 300.0 } else { 675.0 });
                }
            }
        }
    }

    fn on_start_tone(&mut self, kind: i32, d_measured: f64) {
        if self.st.state == 2 {
            self.truncate_rows();
        }
        self.st.state = 1;
        self.locked = false;
        self.free_from = self.n_aud;
        self.chain.clear();
        self.pulses.clear();
        self.fit_i.clear();
        self.fit_c.clear();
        self.ph_idx = 0;
        self.fail_count = 0;
        self.phasing_pass = 0;
        self.levels_seen = false;
        self.fb_avg = BLACK_HZ;
        self.fw_avg = WHITE_HZ;
        self.d_tone = d_measured.clamp(-80.0, 80.0);
        self.tone_seen = true;
        self.d_hat = self.d_tone;
        self.free_run = false;
        self.free_hits = 0;
        self.st.ioc = if self.ioc_set > 0 {
            self.ioc_set
        } else if kind == 1 {
            576
        } else {
            288
        };
        self.st.lpm = if self.lpm_set > 0 { self.lpm_set } else { 120 };
        self.st.phasing_lines = 0;
    }

    fn on_stop_tone(&mut self) {
        if self.st.state == 2 {
            self.truncate_rows();
        }
        self.st.state = 3;
        self.locked = false;
        self.chain.clear();
        self.pulses.clear();
        self.free_run = false;
        self.free_hits = 0;
        self.free_from = self.n_aud;
    }

    /// The operator's Start now: a picture from the current sample on, at the line rate set (120 lpm unless set).
    pub fn start_now(&mut self) {
        let lpm = if self.lpm_set > 0 { self.lpm_set } else { 120 };
        self.locked = false;
        self.chain.clear();
        self.pulses.clear();
        let p = self.fs * 60.0 / f64::from(lpm);
        self.start_free(lpm, p, self.n_aud);
    }

    /// Ends the picture as a stop tone does.
    pub fn stop_now(&mut self) {
        self.on_stop_tone();
    }

    // A tone lies far below the black level: rows of the last few that spend a good part of their length there are
    // the tone, not the picture.
    fn truncate_rows(&mut self) {
        let mut keep = self.row_idx;
        let from = self.row_idx.saturating_sub(6);
        for r in from..self.row_idx {
            let s = self.img_start + r as f64 * self.p_use;
            let mut low = 0;
            for k in 0..20 {
                let a = s + f64::from(k) * self.p_use / 20.0;
                if self.mean_f(a, a + self.p_use / 20.0) < self.fb_use - 150.0 {
                    low += 1;
                }
            }
            if low >= 3 {
                keep = r;
                break;
            }
        }
        if keep < self.row_idx {
            self.pix.truncate(keep * self.img_w);
            self.height = keep;
            self.seq += 1;
            self.row_idx = keep;
        }
        self.st.lines = self.row_idx;
    }

    fn line_step(&mut self) {
        if self.st.state == 2 {
            self.image_lines();
        } else if self.st.state == 1 && self.locked {
            self.phasing_lines();
        }
        if self.st.state == 3 && self.row_idx > 0 && self.img_w > 0 {
            self.apply_manual();
        }
        if (self.st.state == 0 || self.st.state == 3)
            && !self.locked
            && self.n_aud >= self.free_next
        {
            self.free_search();
        }
        self.st.width = self.img_w;
        self.st.black_hz = self.fb_avg;
    }

    fn phasing_lines(&mut self) {
        loop {
            let p = self.fit_p;
            let b = self.fit_a + f64::from(self.ph_idx) * p;
            if !((self.n_aud as f64) >= b + 0.94 * p + 4.0) {
                break;
            }
            let mid = CENTRE_HZ + self.d_hat;
            let w_mean = self.mean_f(b - 0.015 * p, b + 0.015 * p);
            let b_mean = self.mean_f(b + 0.06 * p, b + 0.94 * p);
            let half = 0.5 * (w_mean + b_mean);
            let narrow = self.mean_f(b - 0.06 * p, b - 0.035 * p) < half
                && self.mean_f(b + 0.035 * p, b + 0.06 * p) < half;
            let pass = w_mean - b_mean > 300.0 && b_mean < mid && narrow;
            if pass {
                self.fail_count = 0;
                self.phasing_pass += 1;
                self.st.phasing_lines = self.phasing_pass;
                if !self.levels_seen {
                    self.fb_avg = b_mean;
                    self.fw_avg = w_mean;
                    self.levels_seen = true;
                } else {
                    self.fb_avg += 0.15 * (b_mean - self.fb_avg);
                    self.fw_avg += 0.15 * (w_mean - self.fw_avg);
                }
                self.d_hat = (self.fb_avg - BLACK_HZ).clamp(-100.0, 100.0);
                let m2 = self.mean_f2(b + 0.06 * p, b + 0.94 * p);
                let sigma = (m2 - b_mean * b_mean).max(1e-6).sqrt();
                let snr = (20.0 * (400.0 / sigma).log10()).min(60.0);
                self.snr_avg = if self.snr_avg == 0.0 {
                    snr
                } else {
                    self.snr_avg + 0.1 * (snr - self.snr_avg)
                };
                self.st.snr_db = self.snr_avg;
                let hit = self
                    .pulses
                    .iter()
                    .find(|q| (q.c - b).abs() < 0.02 * p && q.w / p > 0.03 && q.w / p < 0.08)
                    .copied();
                if let Some(q) = hit {
                    self.fit_i.push(f64::from(self.ph_idx));
                    self.fit_c.push(q.c);
                    self.refit();
                }
            } else {
                if self.fail_count == 0 {
                    self.first_fail = self.ph_idx;
                }
                self.fail_count += 1;
            }
            self.ph_idx += 1;
            while self.pulses.front().is_some_and(|q| q.c < b - 0.02 * p) {
                self.pulses.pop_front();
            }
            if self.fail_count >= 3 {
                let k = self.first_fail;
                self.start_image(k);
                return;
            }
        }
    }

    fn start_image(&mut self, k_img: i32) {
        self.img_w = image_width(self.st.ioc);
        if self.img_w == 0 {
            self.img_w = image_width(576);
        }
        let m = self.manual_ppm;
        if self.auto_slant {
            self.p_use = self.fit_p * (1.0 + m * 1e-6);
            self.est_ppm = (self.fit_p / self.p_nom - 1.0) * 1e6;
            self.img_start = self.fit_a + f64::from(k_img) * self.fit_p;
        } else {
            self.p_use = self.p_nom * (1.0 + m * 1e-6);
            let mut s = 0.0;
            for i in 0..self.fit_i.len() {
                s += self.fit_c[i] - self.fit_i[i] * self.p_use;
            }
            let a = s / self.fit_i.len().max(1) as f64;
            self.est_ppm = 0.0;
            self.img_start = a + f64::from(k_img) * self.p_use;
        }
        self.applied_manual = m;
        self.fb_use = self.fb_avg;
        self.fw_use = if self.fw_avg - self.fb_avg > 700.0 && self.fw_avg - self.fb_avg < 900.0 {
            self.fw_avg
        } else {
            self.fb_avg + (WHITE_HZ - BLACK_HZ)
        };
        if self.snr_avg < 16.0 {
            // noise pulls the measured levels together: the nominal ones, moved by the mistuning measured
            let d = if self.tone_seen {
                self.d_tone
            } else if self.levels_seen && (self.fb_avg - BLACK_HZ).abs() <= 130.0 {
                self.fb_avg - BLACK_HZ
            } else {
                0.0
            };
            self.fb_use = BLACK_HZ + d;
            self.fw_use = self.fb_use + (WHITE_HZ - BLACK_HZ);
        }
        self.row_idx = 0;
        self.free_run = false;
        self.st.state = 2;
        self.st.lines = 0;
        self.st.slant_ppm = (self.p_use / self.p_nom - 1.0) * 1e6;
        self.new_picture();
        self.pulses.clear();
        self.image_lines();
    }

    fn new_picture(&mut self) {
        self.width = self.img_w;
        self.height = 0;
        self.pix.clear();
        self.seq += 1;
    }

    fn apply_manual(&mut self) {
        let m = self.manual_ppm;
        if (m - self.applied_manual).abs() < 1e-9 && !self.period_dirty {
            return;
        }
        self.applied_manual = m;
        self.period_dirty = false;
        let ppm = if self.auto_slant { self.est_ppm } else { 0.0 } + m;
        let new_p = self.p_nom * (1.0 + ppm * 1e-6);
        let dp = new_p - self.p_use;
        let w = self.img_w;
        if w == 0 {
            return;
        }
        let spp = self.p_use / w as f64;
        self.p_use = new_p;
        self.st.slant_ppm = ppm;
        if self.row_idx < 2 {
            return;
        }
        let mut tmp = vec![0u8; w];
        for r in 1..self.row_idx.min(self.pix.len() / w) {
            let row = &mut self.pix[r * w..(r + 1) * w];
            let sh = r as f64 * dp / spp;
            for (j, t) in tmp.iter_mut().enumerate() {
                let mut x = (j as f64 + sh) % w as f64;
                if x < 0.0 {
                    x += w as f64;
                }
                if !x.is_finite() {
                    x = 0.0;
                }
                let i0 = (x as usize).min(w - 1);
                let fr = x - i0 as f64;
                let i1 = if i0 + 1 == w { 0 } else { i0 + 1 };
                *t = (f64::from(row[i0]) * (1.0 - fr) + f64::from(row[i1]) * fr).round() as u8;
            }
            row.copy_from_slice(&tmp);
        }
        self.seq += 1;
    }

    fn image_lines(&mut self) {
        self.apply_manual();
        let w = self.img_w;
        if w == 0 {
            return;
        }
        let mut row = vec![0u8; w];
        let mut any = false;
        while (self.n_aud as f64) >= self.img_start + (self.row_idx + 1) as f64 * self.p_use + 4.0 {
            if self.row_idx >= self.max_lines {
                self.st.state = 3;
                break;
            }
            let s = self.img_start + self.row_idx as f64 * self.p_use;
            let spp = self.p_use / w as f64;
            if self.row_idx == 0 {
                self.nv_avg = -1.0;
            }
            let wide = self.snr_avg >= WIDE_SNR_DB;
            let span = self.fw_use - self.fb_use;
            let mut fr = std::mem::take(&mut self.fr);
            fr.resize(w, 0.0);
            {
                let cp: &[f64] = if wide { &self.cum_w } else { &self.cum };
                let mut prev = self.integ(cp, s);
                for (j, v) in fr.iter_mut().enumerate() {
                    let nxt = self.integ(cp, s + (j + 1) as f64 * spp);
                    *v = (nxt - prev) / spp;
                    prev = nxt;
                }
            }
            // weak signals: a local Wiener filter over 7 pixels with the noise of the row itself
            if self.noise_filter && !wide && w >= 16 {
                self.dd.clear();
                for j in 1..w - 1 {
                    self.dd.push((fr[j - 1] - 2.0 * fr[j] + fr[j + 1]).abs());
                }
                let mid = self.dd.len() / 2;
                self.dd.select_nth_unstable_by(mid, f64::total_cmp);
                let sg = 1.4826 * self.dd[mid] / 6f64.sqrt();
                self.nv_avg = if self.nv_avg < 0.0 {
                    sg * sg
                } else {
                    self.nv_avg + 0.1 * (sg * sg - self.nv_avg)
                };
                self.ff.resize(w, 0.0);
                for j in 0..w {
                    let (mut a1, mut a2) = (0.0, 0.0);
                    for d in -3i64..=3 {
                        let v = fr[(j as i64 + d).clamp(0, w as i64 - 1) as usize];
                        a1 += v;
                        a2 += v * v;
                    }
                    let mu = a1 / 7.0;
                    let lv = (a2 / 7.0 - mu * mu).max(0.0);
                    let g = if lv > 1e-12 {
                        (lv - self.nv_avg).max(0.0) / lv
                    } else {
                        0.0
                    };
                    self.ff[j] = mu + g * (fr[j] - mu);
                }
                std::mem::swap(&mut fr, &mut self.ff);
            }
            for j in 0..w {
                let v = (fr[j] - self.fb_use) / span;
                row[j] = (255.0
                    * if v.is_finite() {
                        v.clamp(0.0, 1.0)
                    } else {
                        0.0
                    })
                .round() as u8;
            }
            self.fr = fr;
            self.pix.extend_from_slice(&row);
            self.height = self.row_idx + 1;
            self.seq += 1;
            self.row_idx += 1;
            any = true;
            if self.free_run {
                self.refine_row(s);
            }
        }
        if any {
            self.st.lines = self.row_idx;
        }
    }

    fn f_at(&self, n: i64) -> f64 {
        let a = (n - self.base).max(0) as usize;
        let b = (n + self.sm_d - self.base).max(0) as usize;
        match (self.cum.get(a), self.cum.get(b)) {
            (Some(x), Some(y)) => (y - x) / self.sm_d as f64,
            _ => CENTRE_HZ,
        }
    }

    fn corr_at(&self, a: i64, len: i64, lag: i64) -> f64 {
        let (mut sx, mut sy, mut sxx, mut syy, mut sxy) = (0.0, 0.0, 0.0, 0.0, 0.0);
        for n in a..a + len {
            let (x, y) = (self.f_at(n), self.f_at(n + lag));
            sx += x;
            sy += y;
            sxx += x * x;
            syy += y * y;
            sxy += x * y;
        }
        let nn = len as f64;
        let (vx, vy) = (sxx - sx * sx / nn, syy - sy * sy / nn);
        if vx <= 0.0 || vy <= 0.0 {
            return 0.0;
        }
        (sxy - sx * sy / nn) / (vx * vy).sqrt()
    }

    fn free_search(&mut self) {
        self.free_next = self.n_aud + (self.fs * 0.5) as i64;
        if self.chain.len() >= 3 {
            self.free_hits = 0;
            return;
        }
        let from = self.free_from.max(self.base);
        const LINES: f64 = 6.0;
        let mut cands: Vec<(i32, f64, f64)> = Vec::new();
        let mut r_max: f64 = 0.0;
        for lpm in [240, 120, 90, 60] {
            if self.lpm_set > 0 && lpm != self.lpm_set {
                continue;
            }
            let pn = self.fs * 60.0 / f64::from(lpm);
            let len = (LINES * pn) as i64;
            let l0 = pn.round() as i64;
            let r = (pn * 0.003).ceil() as i64 + 1;
            let a = self.n_aud - len - l0 - r - 1 - self.sm_d;
            if a < from {
                continue;
            }
            let m = self.mean_f(a as f64, (a + len) as f64);
            let sd = (self.mean_f2(a as f64, (a + len) as f64) - m * m)
                .max(0.0)
                .sqrt();
            if sd < 60.0 {
                continue;
            }
            let (mut in_band, mut total) = (0, 0);
            let mut n = a;
            while n + self.sm_d <= a + len {
                let f = self.f_at(n);
                if f > 1350.0 && f < 2450.0 {
                    in_band += 1;
                }
                total += 1;
                n += self.sm_d;
            }
            if f64::from(in_band) < 0.6 * f64::from(total) {
                continue;
            }
            let rr: Vec<f64> = (-r..=r).map(|d| self.corr_at(a, len, l0 + d)).collect();
            let mut bi = -r;
            for d in -r..=r {
                if rr[(d + r) as usize] > rr[(bi + r) as usize] {
                    bi = d;
                }
            }
            if bi <= -r || bi >= r {
                continue;
            }
            let (l, c, h) = (
                rr[(bi + r - 1) as usize],
                rr[(bi + r) as usize],
                rr[(bi + r + 1) as usize],
            );
            let mut p = (l0 + bi) as f64;
            let den = l - 2.0 * c + h;
            if den < 0.0 {
                p += (0.5 * (l - h) / den).clamp(-0.5, 0.5);
            }
            let r_off = self.corr_at(a, len, (0.37 * pn).round() as i64);
            if c - r_off < 0.15 {
                continue;
            }
            cands.push((lpm, c, p));
            r_max = r_max.max(c);
        }
        let best = cands
            .iter()
            .find(|c| c.1 >= 0.3 && c.1 >= 0.85 * r_max)
            .copied();
        let Some((best_lpm, _, best_p)) = best else {
            self.free_hits = 0;
            self.free_lpm = 0;
            return;
        };
        if best_lpm != self.free_lpm {
            self.free_lpm = best_lpm;
            self.free_hits = 0;
        }
        self.free_hits += 1;
        if self.free_hits < 2 {
            return;
        }
        let hs = from.max(self.n_aud - ((LINES + 1.0) * best_p) as i64);
        self.start_free(best_lpm, best_p, hs);
    }

    fn start_free(&mut self, lpm: i32, p0: f64, hist_start: i64) {
        self.st.lpm = lpm;
        self.p_nom = self.fs * 60.0 / f64::from(lpm);
        if self.ioc_set > 0 {
            self.st.ioc = self.ioc_set;
        }
        self.img_w = image_width(self.st.ioc);
        if self.img_w == 0 {
            self.img_w = image_width(576);
        }
        self.fit_p = p0;
        self.fit_a = hist_start as f64;
        let m = self.manual_ppm;
        self.est_ppm = if self.auto_slant {
            (p0 / self.p_nom - 1.0) * 1e6
        } else {
            0.0
        };
        self.p_use = self.p_nom * (1.0 + (self.est_ppm + m) * 1e-6);
        self.applied_manual = m;
        // a chart is mostly white background: the commonest frequency is the white level and gives the mistuning
        let mut hist = [0u32; 131];
        let step = 4;
        let mut n = hist_start.max(self.base);
        while n + step < self.n_aud {
            let f = self.mean_f(n as f64, (n + step) as f64);
            hist[(((f - 1250.0) / 10.0) as i64).clamp(0, 130) as usize] += 1;
            n += step;
        }
        let mut bk = 0;
        for k in 1..131 {
            if hist[k] > hist[bk] {
                bk = k;
            }
        }
        let mode = 1250.0 + 10.0 * bk as f64 + 5.0;
        let d = if (mode - WHITE_HZ).abs() <= 130.0 {
            mode - WHITE_HZ
        } else {
            0.0
        };
        self.d_hat = d;
        self.fb_use = BLACK_HZ + d;
        self.fw_use = WHITE_HZ + d;
        self.fb_avg = self.fb_use;
        self.img_start = hist_start as f64;
        self.row_idx = 0;
        self.st.state = 2;
        self.st.lines = 0;
        self.st.phasing_lines = 0;
        self.st.slant_ppm = self.est_ppm + m;
        self.free_run = true;
        self.ref_lag = (REF_K as f64 * p0).round() as i64;
        self.ref_acc = [0.0; (2 * REF_R + 1) as usize];
        self.ref_rows = 0;
        self.new_picture();
        self.pulses.clear();
        self.chain.clear();
        self.image_lines();
    }

    // Free-running picture: put the chart's white margin with its dark frame lines at the line boundary.
    fn align_lines(&mut self) {
        let w = self.img_w;
        let n = self.row_idx.min(96);
        if w < 64 || n < 16 || self.pix.len() < self.row_idx * w {
            return;
        }
        let mut mean = vec![0.0; w];
        let mut sd = vec![0.0; w];
        for r in self.row_idx - n..self.row_idx {
            let row = &self.pix[r * w..(r + 1) * w];
            for x in 0..w {
                let v = f64::from(row[x]);
                mean[x] += v;
                sd[x] += v * v;
            }
        }
        for x in 0..w {
            mean[x] /= n as f64;
            sd[x] = (sd[x] / n as f64 - mean[x] * mean[x]).max(0.0).sqrt();
        }
        let ww = (w / 113).max(4) as i64;
        let wi = w as i64;
        let at = |v: &[f64], x: i64| v[x.rem_euclid(wi) as usize];
        let (mut best, mut best_b, mut best_s, mut bc) = (-1e9, 0.0, 0.0, -1i64);
        for c in 0..wi {
            let (mut b, mut s, mut l, mut r) = (0.0, 0.0, 1e9f64, 1e9f64);
            for k in -ww / 2..ww / 2 {
                b += at(&mean, c + k);
                s += at(&sd, c + k);
            }
            b /= ww as f64;
            s /= ww as f64;
            for k in ww / 2..ww {
                l = l.min(at(&mean, c - k - 1));
                r = r.min(at(&mean, c + k));
            }
            let score = b - 0.5 * (l + r) - s;
            if score > best {
                best = score;
                bc = c;
                best_b = b;
                best_s = s;
            }
        }
        if bc <= 2 || bc >= wi - 2 || best < 60.0 || best_b < 170.0 || best_s > 45.0 {
            return;
        }
        let bc = bc as usize;
        let mut tmp = vec![0u8; w];
        for r in 0..self.row_idx {
            let row = &mut self.pix[r * w..(r + 1) * w];
            for x in 0..w {
                tmp[x] = row[(x + bc) % w];
            }
            row.copy_from_slice(&tmp);
        }
        self.seq += 1;
        self.img_start += bc as f64 * (self.p_use / w as f64);
    }

    // Free-running picture: each new row against the one REF_K rows above gives the line period (the slant).
    fn refine_row(&mut self, s: f64) {
        if !self.auto_slant {
            return;
        }
        let s0 = s.floor() as i64;
        let len = self.p_nom as i64;
        if s0 - self.ref_lag - REF_R < self.base || s0 + len + self.sm_d > self.n_aud {
            return;
        }
        let mr = self.mean_f(s0 as f64, (s0 + len) as f64);
        for d in -REF_R..=REF_R {
            let o = self.ref_lag + d;
            let mut acc = 0.0;
            for n in s0..s0 + len {
                acc += (self.f_at(n) - mr) * (self.f_at(n - o) - mr);
            }
            self.ref_acc[(d + REF_R) as usize] += acc;
        }
        self.ref_rows += 1;
        if self.ref_rows == 24 || self.ref_rows == 96 {
            self.align_lines();
        }
        if self.ref_rows % 4 != 0 {
            return;
        }
        let ra = &self.ref_acc;
        let mut bi = -REF_R;
        for d in -REF_R..=REF_R {
            if ra[(d + REF_R) as usize] > ra[(bi + REF_R) as usize] {
                bi = d;
            }
        }
        if bi <= -REF_R || bi >= REF_R {
            return;
        }
        let (l, c, h) = (
            ra[(bi + REF_R - 1) as usize],
            ra[(bi + REF_R) as usize],
            ra[(bi + REF_R + 1) as usize],
        );
        let den = l - 2.0 * c + h;
        if !(den < 0.0) {
            return;
        }
        let lag = (self.ref_lag + bi) as f64 + (0.5 * (l - h) / den).clamp(-0.5, 0.5);
        let p = lag / REF_K as f64;
        if (p / self.p_nom - 1.0).abs() > 0.003 {
            return;
        }
        self.est_ppm = (p / self.p_nom - 1.0) * 1e6;
        self.st.slant_ppm = self.est_ppm + self.manual_ppm;
        self.period_dirty = true;
    }

    /// Audio at the configured rate (real USB audio: black 1500 Hz, white 2300 Hz).
    pub fn push(&mut self, audio: &[f32]) {
        let mut i = 0;
        while i < audio.len() {
            // sub-blocks end on the tone detector's hops, so the result does not depend on the block size
            let to_go = self.hop - (self.n_aud as usize % self.hop);
            let take = (audio.len() - i).min(to_go);
            self.block(&audio[i..i + take]);
            i += take;
            if (self.n_aud as usize).is_multiple_of(self.hop) && self.n_aud >= self.nw as i64 {
                self.tone_block();
            }
            self.line_step();
        }
    }
}

// ---- test chart

const FONT: &[(char, [u8; 7])] = &[
    ('A', [0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11]),
    ('B', [0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E]),
    ('C', [0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E]),
    ('D', [0x1E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1E]),
    ('E', [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F]),
    ('F', [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10]),
    ('G', [0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0F]),
    ('H', [0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11]),
    ('I', [0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E]),
    ('J', [0x07, 0x02, 0x02, 0x02, 0x02, 0x12, 0x0C]),
    ('K', [0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11]),
    ('L', [0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F]),
    ('M', [0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11]),
    ('N', [0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11]),
    ('O', [0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E]),
    ('P', [0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10]),
    ('Q', [0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D]),
    ('R', [0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11]),
    ('S', [0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E]),
    ('T', [0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04]),
    ('U', [0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E]),
    ('V', [0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04]),
    ('W', [0x11, 0x11, 0x11, 0x15, 0x15, 0x1B, 0x11]),
    ('X', [0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11]),
    ('Y', [0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04]),
    ('Z', [0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F]),
    ('0', [0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E]),
    ('1', [0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E]),
    ('2', [0x0E, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1F]),
    ('3', [0x1E, 0x01, 0x01, 0x0E, 0x01, 0x01, 0x1E]),
    ('4', [0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02]),
    ('5', [0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E]),
    ('6', [0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E]),
    ('7', [0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08]),
    ('8', [0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E]),
    ('9', [0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C]),
    ('-', [0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00]),
    (':', [0x00, 0x04, 0x00, 0x00, 0x00, 0x04, 0x00]),
    ('.', [0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C]),
    ('/', [0x01, 0x01, 0x02, 0x04, 0x08, 0x10, 0x10]),
];

/// A grey picture.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Grey {
    pub width: usize,
    pub height: usize,
    pub pix: Vec<u8>,
}

impl Grey {
    fn set(&mut self, x: i64, y: i64, v: u8) {
        if x >= 0 && y >= 0 && (x as usize) < self.width && (y as usize) < self.height {
            self.pix[y as usize * self.width + x as usize] = v;
        }
    }
    fn fill(&mut self, x0: i64, y0: i64, x1: i64, y1: i64, v: u8) {
        for y in y0.max(0)..y1.min(self.height as i64) {
            for x in x0.max(0)..x1.min(self.width as i64) {
                self.pix[y as usize * self.width + x as usize] = v;
            }
        }
    }
    fn frame(&mut self, x0: i64, y0: i64, x1: i64, y1: i64, t: i64, v: u8) {
        self.fill(x0, y0, x1, y0 + t, v);
        self.fill(x0, y1 - t, x1, y1, v);
        self.fill(x0, y0, x0 + t, y1, v);
        self.fill(x1 - t, y0, x1, y1, v);
    }
    fn chr(&mut self, x0: i64, y0: i64, c: char, scale: i64, v: u8) {
        let Some((_, g)) = FONT.iter().find(|(k, _)| *k == c) else {
            return;
        };
        for (ry, bits) in g.iter().enumerate() {
            for rx in 0..5 {
                if (bits >> (4 - rx)) & 1 == 0 {
                    continue;
                }
                for dy in 0..scale {
                    for dx in 0..scale {
                        self.set(x0 + rx * scale + dx, y0 + ry as i64 * scale + dy, v);
                    }
                }
            }
        }
    }
    fn text(&mut self, mut x: i64, y: i64, s: &str, scale: i64, v: u8) {
        for c in s.chars() {
            self.chr(x, y, c, scale, v);
            x += 6 * scale;
        }
    }
}

/// The synthetic weather chart of the test signal (grid, coast, isobars, title block, grey wedge); the same chart
/// for the same arguments.
#[allow(clippy::approx_constant)] // 6.28 as the C++ chart has it, so the charts are the same
pub fn test_chart(w: usize, h: usize, seed: u32) -> Grey {
    let mut im = Grey {
        width: w,
        height: h,
        pix: vec![255; w * h],
    };
    if w == 0 || h == 0 {
        return Grey::default();
    }
    let mut rs = seed.wrapping_mul(2654435761).wrapping_add(12345);
    let mut rnd = || {
        rs = rs.wrapping_mul(1664525).wrapping_add(1013904223);
        f64::from(rs >> 8) / 16777216.0
    };
    let ph1 = rnd() * 6.28;
    let ph2 = rnd() * 6.28;
    let (wf, hf) = (w as f64, h as f64);
    let (lx, ly, hx, hy) = (0.30 * wf, 0.38 * hf, 0.74 * wf, 0.72 * hf);
    let sig = 0.20 * wf;
    let pressure = |x: f64, y: f64| {
        let d1 = (x - lx).powi(2) + (y - ly).powi(2);
        let d2 = (x - hx).powi(2) + (y - hy).powi(2);
        1012.0 - 26.0 * (-d1 / (2.0 * sig * sig)).exp()
            + 18.0 * (-d2 / (2.0 * sig * sig)).exp()
            + 2.0 * (x * 0.004 + ph1).sin() * (y * 0.005 + ph2).cos()
    };
    let coast = |y: f64| {
        wf * (0.64
            + 0.08 * (y * 0.011 + ph1).sin()
            + 0.04 * (y * 0.029 + ph2).sin()
            + 0.02 * (y * 0.063).sin())
    };
    let levels = |y: usize, out: &mut Vec<i32>| {
        out.clear();
        for x in 0..w + 2 {
            out.push(((pressure(x as f64 - 1.0, y as f64) - 1012.0) / 4.0).floor() as i32);
        }
    };
    let (mut lev0, mut lev1) = (Vec::new(), Vec::new());
    levels(0, &mut lev1);
    let gx = (w / 10).max(8);
    let gy = gx;
    for y in 0..h {
        std::mem::swap(&mut lev0, &mut lev1);
        levels(y + 1, &mut lev1);
        let xc = coast(y as f64);
        for x in 0..w {
            let mut v = 255u8;
            if x as f64 > xc {
                v = 224;
            }
            if x % gx == 0 || y % gy == 0 {
                v = 170;
            }
            if (x as f64 - xc).abs() < 2.0 {
                v = 20;
            }
            let l = lev0[x + 1];
            if l != lev0[x] || l != lev0[x + 2] || l != lev1[x + 1] {
                v = 40;
            }
            im.pix[y * w + x] = v;
        }
    }
    let (wi, hi) = (w as i64, h as i64);
    im.chr(lx as i64 - 15, ly as i64 - 20, 'L', 6, 0);
    im.chr(hx as i64 - 15, hy as i64 - 20, 'H', 6, 0);
    im.fill(0, 0, wi, 8, 255);
    im.fill(0, 0, 8, hi, 255);
    im.fill(wi - 8, 0, wi, hi, 255);
    im.fill(0, hi - 8, wi, hi, 255);
    im.frame(8, 8, wi - 8, hi - 8, 3, 0);
    if w >= 420 && h >= 110 {
        im.fill(24, 24, 364, 100, 255);
        im.frame(24, 24, 364, 100, 3, 0);
        im.text(36, 34, "SURFACE ANALYSIS", 3, 0);
        im.text(36, 66, "TEST CHART 12Z 14 OCT", 2, 0);
    }
    if w >= 480 && h >= 200 {
        let (y0, y1) = (hi - 70, hi - 30);
        im.frame(22, y0 - 2, 22 + 8 * 50 + 4, y1 + 2, 2, 0);
        for k in 0..8 {
            im.fill(
                24 + k * 50,
                y0,
                24 + (k + 1) * 50,
                y1,
                (255.0 * k as f64 / 7.0).round() as u8,
            );
        }
    }
    im
}

// ---- test transmission

/// The test transmission as real audio: start tone, phasing, one white line, the chart, stop tone, black; then again.
pub struct FaxAudioSource {
    fs: f64,
    ioc: i32,
    lines: usize,
    w: usize,
    chart: Grey,
    sec_len: [f64; 6],
    spl: f64,
    sec: usize,
    pos: f64,
    phase: f64,
}

impl FaxAudioSource {
    /// Timing in seconds: start tone, phasing (whole lines), stop tone, black after it.
    pub fn new(
        rate: f64,
        ioc: i32,
        lpm: i32,
        lines: usize,
        seed: u32,
        timing: [f64; 4],
    ) -> FaxAudioSource {
        let ioc = if ioc == 288 { 288 } else { 576 };
        let lpm = if lpm > 0 { lpm } else { 120 };
        let w = image_width(ioc);
        let spl = rate * 60.0 / f64::from(lpm);
        let ph = ((timing[1] * f64::from(lpm) / 60.0).round() as usize).max(1);
        FaxAudioSource {
            fs: rate,
            ioc,
            lines,
            w,
            chart: test_chart(w, lines.max(1), seed),
            sec_len: [
                timing[0].max(0.0) * rate,
                ph as f64 * spl,
                spl,
                lines as f64 * spl,
                timing[2].max(0.0) * rate,
                timing[3].max(0.0) * rate,
            ],
            spl,
            sec: 0,
            pos: 0.0,
            phase: 0.0,
        }
    }

    pub fn chart(&self) -> &Grey {
        &self.chart
    }

    /// Samples of the whole transmission, once.
    pub fn total_len(&self) -> usize {
        self.sec_len.iter().sum::<f64>().ceil() as usize
    }

    fn freq_now(&self) -> f64 {
        match self.sec {
            0 => {
                if self.ioc == 288 {
                    675.0
                } else {
                    300.0
                }
            }
            1 => {
                let lp = self.pos / self.spl;
                let fr = lp - lp.floor();
                if !(0.025..0.975).contains(&fr) {
                    WHITE_HZ
                } else {
                    BLACK_HZ
                }
            }
            2 => WHITE_HZ,
            3 => {
                let lp = self.pos / self.spl;
                let row = (lp as usize).min(self.lines.saturating_sub(1));
                let fr = lp - lp.floor();
                let col = ((fr * self.w as f64) as usize).min(self.w - 1);
                let v = self
                    .chart
                    .pix
                    .get(row * self.w + col)
                    .copied()
                    .unwrap_or(255);
                BLACK_HZ + (WHITE_HZ - BLACK_HZ) * f64::from(v) / 255.0
            }
            4 => 450.0,
            _ => BLACK_HZ,
        }
    }

    fn step(&mut self) -> f64 {
        let w = 2.0 * PI / self.fs;
        let mut guard = 0;
        while self.pos >= self.sec_len[self.sec] && guard < 7 {
            self.pos -= self.sec_len[self.sec];
            self.sec = (self.sec + 1) % 6;
            guard += 1;
        }
        if guard >= 7 {
            self.pos = 0.0;
        }
        self.phase += w * self.freq_now();
        if self.phase > 2.0 * PI {
            self.phase -= 2.0 * PI;
        }
        self.pos += 1.0;
        self.phase
    }

    /// Fills `out` with audio, amplitude 0.5.
    pub fn generate(&mut self, out: &mut [f32]) {
        for o in out.iter_mut() {
            *o = (0.5 * self.step().sin()) as f32;
        }
    }

    /// The same as the upper sideband of a radio tuned to the dial: complex, the tones at +300 .. +2300 Hz.
    pub fn generate_iq(&mut self, out: &mut [onair_core::Complex32], amp: f32) {
        for o in out.iter_mut() {
            let p = self.step();
            *o = onair_core::Complex32::new(amp * p.cos() as f32, amp * p.sin() as f32);
        }
    }
}
