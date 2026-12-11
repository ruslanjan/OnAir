// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Demod {
    /// `rate`: complex input rate, at least 6.5 Msps.
    pub fn new(rate: f64) -> Self {
        let fs2 = 2.0 * SYMBOL_RATE;
        let fin = if rate.is_finite() { rate } else { 0.0 };
        let ok = (6.5e6..=4.0 * fs2).contains(&fin);
        let mut d = Demod {
            fin,
            fs2,
            ok,
            acq_done: false,
            acq_pilot: false,
            mirror: false,
            acq_buf: Vec::new(),
            shift_hz: 0.0,
            mix_phase: 0.0,
            no_lock_samples: 0,
            weak_scale: 1.0,
            j: 0,
            taps: Vec::new(),
            in_re: Vec::new(),
            in_im: Vec::new(),
            in_base: 0,
            pos: 0.0,
            step: if ok { fin / fs2 } else { 1.0 },
            omega: 0.0,
            omega0: 0.0,
            ph: Complex32::new(1.0, 0.0),
            rot: Complex32::new(1.0, 0.0),
            pf: Complex32::new(0.0, 0.0),
            pfa_acq: (1.0 - (-1.0 / (fs2 * 5e-6)).exp()) as f32,
            pfa_trk: (1.0 - (-1.0 / (fs2 * 40e-6)).exp()) as f32,
            tracking: false,
            good_run: 0,
            bad_run: 0,
            pll_cnt: 0,
            renorm: 0,
            dc: 0.0,
            pw: 0.0,
            dc_init: false,
            pilot_rel: 0.0,
            pilot_lock: false,
            d: Vec::new(),
            d_base: 0,
            acc_idx: 0,
            acc: vec![0.0; SEG_SAMPLES],
            last_search: 0,
            last_peak: -1,
            peak_run: 0,
            seg: false,
            tau: 0.0,
            rate: 2.0,
            rr: 0.0,
            tau_sync: [0.0; 4],
            seg_pos: 0,
            seg_syms: Vec::with_capacity(SEG_SYMS),
            low_q: 0,
            sync_q: 0.0,
            interp: Vec::new(),
            search_mags: Vec::new(),
            raw: Vec::new(),
            raw_base: 0,
            seg_abs: 0,
            field_lock: false,
            fs_misses: 0,
            last_fs_seg: -1,
            last_fs_parity: 0,
            pending_start: -1,
            pending_parity: 1,
            next_fs: -1,
            next_parity: 1,
            dec: FieldDecoder::new(),
            eq_last: Taps::default(),
            clean_fields: 0,
            reuse_tick: 0,
            prev_s: Vec::new(),
            prev_base: 0,
            prev_f0: 0,
            prev_lv: Vec::new(),
            prev_y: Vec::new(),
            have_prev: false,
            gain_corr: 1.0,
            snr_avg: 0.0,
            data_snr_avg: 0.0,
            ts_flow: 0,
            tel: Telemetry::default(),
        };
        if ok {
            d.configure();
        }
        d
    }

    pub fn rate_ok(&self) -> bool {
        self.ok
    }

    pub(super) fn configure(&mut self) {
        let fin = self.fin;
        self.j = (2.4e-6 * fin).ceil() as usize + 2;
        let j = self.j;
        self.taps = vec![0.0; NPH * 2 * j];
        let rb = SYMBOL_RATE / 2.0;
        for p in 0..NPH {
            let mu = p as f64 / NPH as f64;
            for jj in 0..2 * j {
                let x = mu - (jj as f64 - (j as f64 - 1.0));
                let win = (0.5 * PI * x / (j as f64 + 0.5)).cos();
                self.taps[p * 2 * j + jj] = (rb / fin * rrc_value(x / fin) * win * win) as f32;
            }
        }
        self.interp = vec![0.0; INTERP_PH * 2 * INTERP_J];
        for p in 0..INTERP_PH {
            let mu = p as f64 / INTERP_PH as f64;
            let row = &mut self.interp[p * 2 * INTERP_J..(p + 1) * 2 * INTERP_J];
            let mut sum = 0.0;
            for (jj, r) in row.iter_mut().enumerate() {
                let x = jj as f64 - (INTERP_J as f64 - 1.0) - mu;
                let s = if x == 0.0 {
                    1.0
                } else {
                    (PI * x * 0.92).sin() / (PI * x * 0.92)
                };
                let w = 0.5 + 0.5 * (PI * x / (INTERP_J as f64 + 0.5)).cos();
                *r = (s * w) as f32;
                sum += s * w;
            }
            for r in row.iter_mut() {
                *r /= sum as f32;
            }
        }
        self.reset_acq();
        self.reset();
    }

    pub(super) fn reset_acq(&mut self) {
        self.weak_scale = 1.0;
        self.acq_done = false;
        self.acq_pilot = false;
        self.mirror = false;
        self.acq_buf.clear();
        self.shift_hz = 0.0;
        self.mix_phase = 0.0;
        self.no_lock_samples = 0;
    }

    /// Forget everything (a retune).
    pub fn full_reset(&mut self) {
        if self.ok {
            self.reset_acq();
            self.reset();
            self.eq_last = Taps::default();
            self.snr_avg = 0.0;
            self.data_snr_avg = 0.0;
            self.tel = Telemetry::default();
        }
    }

    pub(super) fn reset(&mut self) {
        self.in_re.clear();
        self.in_im.clear();
        self.in_base = 0;
        self.pos = self.j as f64;
        self.omega0 = 2.0 * PI * PILOT_HZ / self.fs2;
        self.omega = self.omega0;
        self.ph = Complex32::new(1.0, 0.0);
        self.rot = expj(-self.omega);
        self.pf = Complex32::new(0.0, 0.0);
        self.tracking = false;
        self.good_run = 0;
        self.bad_run = 0;
        self.pll_cnt = 0;
        self.dc_init = false;
        self.dc = 0.0;
        self.pw = 0.0;
        self.pilot_lock = false;
        self.pilot_rel = 0.0;
        self.d.clear();
        self.d_base = 0;
        self.acc_idx = 0;
        self.acc.iter_mut().for_each(|v| *v = 0.0);
        self.last_search = 0;
        self.last_peak = -1;
        self.peak_run = 0;
        self.seg = false;
        self.tau = 0.0;
        self.rate = 2.0;
        self.rr = 0.0;
        self.seg_pos = 0;
        self.seg_syms.clear();
        self.low_q = 0;
        self.sync_q = 0.0;
        self.raw.clear();
        self.raw_base = 0;
        self.seg_abs = 0;
        self.gain_corr = 1.0;
        self.field_lock = false;
        self.fs_misses = 0;
        self.last_fs_seg = -1;
        self.pending_start = -1;
        self.decoder_reset();
    }

    pub(super) fn decoder_reset(&mut self) {
        self.dec.reset();
        self.clean_fields = 0;
        self.have_prev = false;
        self.ts_flow = 0;
    }

    /// Pilot search: the pilot line in an averaged spectrum of the whole band (also mirrored, for swapped I and Q).
    pub(super) fn acquire_pilot(&mut self) {
        let fin = self.fin;
        let mut lg = 8;
        while ((1usize << lg) as f64) < fin / 1000.0 {
            lg += 1;
        }
        let n = 1usize << lg;
        let m = self.acq_buf.len() / n;
        let fft = FftPlanner::<f32>::new().plan_fft_forward(n);
        let win: Vec<f32> = (0..n)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * (i as f64 + 0.5) / n as f64).cos()) as f32)
            .collect();
        let mut p = vec![0f64; n];
        let mut buf = vec![Complex::new(0f32, 0.0); n];
        for b in 0..m {
            for i in 0..n {
                let v = self.acq_buf[b * n + i];
                buf[i] = Complex::new(v.re * win[i], v.im * win[i]);
            }
            fft.process(&mut buf);
            for k in 0..n {
                p[(k + n / 2) % n] += buf[k].norm_sqr() as f64;
            }
        }
        self.acq_buf = Vec::new();
        self.acq_done = true;
        let pm: Vec<f64> = (0..n).map(|i| p[(n - i) % n]).collect();
        let bin = fin / n as f64;
        let idx = |f: f64| (f / bin).round() as i64 + n as i64 / 2;
        let mut best: Option<(usize, bool, f64)> = None;
        let mut nb: Vec<f64> = Vec::new();
        for mirror in [false, true] {
            if best.is_some() {
                break;
            }
            let q = if mirror { &pm } else { &p };
            let mut cum = vec![0f64; n + 1];
            for i in 0..n {
                cum[i + 1] = cum[i] + q[i];
            }
            let mean_p = |a: i64, b: i64| {
                let (a, b) = (a.max(0), b.min(n as i64));
                if b > a {
                    (cum[b as usize] - cum[a as usize]) / (b - a) as f64
                } else {
                    -1.0
                }
            };
            let lo = idx(-fin / 2.0 + 0.1e6).max(3);
            let hi = idx(fin / 2.0 - 5.45e6).min(n as i64 - 45);
            let mut i = lo;
            while i <= hi {
                let iu = i as usize;
                let skip = (i - n as i64 / 2).abs() <= 3 || q[iu] < q[iu - 1] || q[iu] < q[iu + 1];
                if !skip {
                    nb.clear();
                    nb.extend_from_slice(&q[iu + 6..iu + 41]);
                    nb.sort_by(f64::total_cmp);
                    let med = nb[nb.len() / 2];
                    let score = if med > 0.0 { q[iu] / med } else { 0.0 };
                    if score >= 4.0 && best.is_none_or(|b| score > b.2) {
                        let f = (i - n as i64 / 2) as f64 * bin;
                        let inside = mean_p(idx(f + 0.5e6), idx(f + 5.0e6));
                        let below = mean_p(idx(f - 0.6e6), idx(f - 0.35e6));
                        if inside > 0.0
                            && !(below >= 0.0 && inside < 2.0 * below)
                            && q[iu] >= 3.0 * inside
                        {
                            best = Some((iu, mirror, score));
                        }
                    }
                }
                i += 1;
            }
        }
        let Some((b, mirror, _)) = best else {
            return;
        };
        let q = if mirror { &pm } else { &p };
        let (a, bb, c) = (
            q[b - 1].max(1e-30).ln(),
            q[b].max(1e-30).ln(),
            q[b + 1].max(1e-30).ln(),
        );
        let den = a - 2.0 * bb + c;
        let delta = if den < 0.0 {
            (0.5 * (a - c) / den).clamp(-0.5, 0.5)
        } else {
            0.0
        };
        let fp = ((b as f64 - (n / 2) as f64) + delta) * bin;
        let mut line: f64 = (-2..=2).map(|k: i64| q[(b as i64 + k) as usize]).sum();
        nb.clear();
        nb.extend_from_slice(&q[b + 6..b + 41]);
        nb.sort_by(f64::total_cmp);
        line -= 5.0 * nb[nb.len() / 2];
        let total: f64 = q.iter().sum();
        let level = (line.max(0.0) / total.max(1e-30)).sqrt();
        let new_shift = fp - PILOT_HZ;
        self.weak_scale = (level / 0.25).powi(2).clamp(0.08, 1.0) as f32;
        let restart =
            !self.acq_pilot || (new_shift - self.shift_hz).abs() > 1000.0 || mirror != self.mirror;
        self.acq_pilot = true;
        if restart {
            self.shift_hz = new_shift;
            self.mix_phase = 0.0;
            self.mirror = mirror;
            self.reset();
            self.tracking = true; // known to a fraction of a kHz: start with the narrow loop
        }
    }
}
