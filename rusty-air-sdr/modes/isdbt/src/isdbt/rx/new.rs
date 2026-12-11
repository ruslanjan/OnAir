// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl IsdbtRx {
    /// `bw_mhz`: 6, 7, 8 or 0 (automatic: the widths are tried in turn). `tsb`: 0 ISDB-T, 1 or 3 segments of
    /// ISDB-TSB, 255 ISDB-TSB automatic (one segment first, three when the TMCC says so).
    pub fn new(in_rate: f64, bw_mhz: u32, tsb: u8) -> IsdbtRx {
        let mut r = IsdbtRx {
            in_rate,
            bw_set: 0,
            bw: 6,
            fs: SAMPLE_RATE,
            tsb: 0,
            tsb_auto: false,
            want_tsb: 0,
            tried3: false,
            resampler: TrackingResampler::default(),
            rate_ok: false,
            buf: Vec::new(),
            base: 0,
            rs_out: Vec::new(),
            searched_since: 0,
            width_fails: 0,
            state: State::Searching,
            gi: 0,
            mode: 0,
            n: 0,
            g: 0,
            k: 0,
            kc: 0,
            sym_start: 0.0,
            timing_acc: 0.0,
            eps_frac: 0.0,
            cum_step: 0,
            clock_mark_sym: 0,
            clock_mark_tau: 0.0,
            sro_ppm: 0.0,
            cfo_phase: 0.0,
            cfo_phase_w: 0,
            cfo_phase_valid: false,
            int_shift: 0,
            back: 0,
            fft: None,
            scratch: Vec::new(),
            fbuf: Vec::new(),
            agree: (0, 0, 0),
            abs_sym: 0,
            symbols: 0,
            r: 12,
            spec: Vec::new(),
            spec_base: 0,
            hunt_fails: 0,
            since_hunt: 0,
            tmcc_ok: false,
            prm: Params::default(),
            tmcc: Tmcc::default(),
            tmcc_k: Vec::new(),
            frame_start_abs: 0,
            prev_tmcc: Vec::new(),
            tmcc_soft: Vec::new(),
            tmcc_failures: 0,
            demod: Demod::new(),
            y: Vec::new(),
            packets: Vec::new(),
            stream_secs: 0.0,
            detect: 0,
            lock_events: 0,
        };
        r.configure(in_rate, bw_mhz, tsb);
        r
    }

    pub fn configure(&mut self, in_rate: f64, bw_mhz: u32, tsb: u8) {
        self.in_rate = in_rate;
        self.bw_set = if matches!(bw_mhz, 6..=8) { bw_mhz } else { 0 };
        self.tsb_auto = tsb == 255;
        self.tsb = match tsb {
            1 | 3 => tsb,
            255 => 1,
            _ => 0,
        };
        self.reset();
    }

    pub fn reset(&mut self) {
        self.state = State::Searching;
        self.agree = (0, 0, 0);
        self.abs_sym = 0;
        self.symbols = 0;
        self.spec.clear();
        self.hunt_fails = 0;
        self.since_hunt = 0;
        self.tmcc_ok = false;
        self.prev_tmcc.clear();
        self.tmcc_soft.clear();
        self.tmcc_failures = 0;
        self.sro_ppm = 0.0;
        self.want_tsb = 0;
        self.tried3 = false;
        self.detect = 0;
        self.searched_since = 0;
        self.width_fails = 0;
        if self.tsb_auto {
            self.tsb = 1;
        }
        let w = if self.bw_set != 0 { self.bw_set } else { 6 };
        self.set_width(w);
    }

    pub(super) fn dec(&self) -> usize {
        tsb_decimation(self.tsb)
    }

    pub(super) fn width_fits(&self, w: u32) -> bool {
        if self.tsb != 0 {
            self.in_rate >= occupied_hz(self.tsb, w) * 1.05
        } else {
            self.in_rate >= 6.0e6 * w as f64 / 6.0 * 0.95
        }
    }

    pub(super) fn set_width(&mut self, w: u32) {
        self.bw = w;
        self.fs = sample_rate_for(w) / self.dec() as f64;
        self.rate_ok = self.width_fits(w) && self.resampler.configure(self.in_rate, self.fs);
        self.buf.clear();
        self.base = 0;
        self.spec.clear();
        self.restart_search();
    }

    pub(super) fn restart_search(&mut self) {
        self.state = State::Searching;
        self.agree = (0, 0, 0);
        self.tmcc_ok = false;
        self.sym_start = 0.0;
        self.searched_since = 0;
        if self.detect > 1 {
            self.detect = 1;
        }
    }

    pub(super) fn set_tsb(&mut self, t: u8) {
        self.tsb = t;
        let w = self.bw;
        self.set_width(w);
    }

    pub(super) fn next_candidate(&mut self) {
        if self.tsb_auto && self.tsb == 3 {
            self.set_tsb(1);
            return;
        }
        if self.bw_set == 0 {
            let mut w = self.bw;
            for _ in 0..3 {
                w = match w {
                    6 => 8,
                    8 => 7,
                    _ => 6,
                };
                if self.width_fits(w) {
                    break;
                }
            }
            let w = if self.width_fits(w) { w } else { 6 };
            self.set_width(w);
            return;
        }
        self.restart_search();
    }

    pub fn state(&self) -> State {
        self.state
    }
    pub fn tmcc_ok(&self) -> bool {
        self.tmcc_ok
    }
    pub fn params(&self) -> &Params {
        &self.prm
    }
    pub fn tmcc(&self) -> &Tmcc {
        &self.tmcc
    }
    pub fn channel_width(&self) -> u32 {
        self.bw
    }
    pub fn tsb_segments(&self) -> u8 {
        self.tsb
    }
    pub fn mode_guard(&self) -> (u8, u8) {
        (self.mode, self.gi)
    }
    pub fn cfo_hz(&self) -> f64 {
        if self.n == 0 {
            return 0.0;
        }
        (self.eps_frac + self.int_shift as f64) * self.fs / self.n as f64
    }
    pub fn sro_ppm(&self) -> f64 {
        self.sro_ppm
    }
    pub fn snr_db(&self) -> f64 {
        self.demod.snr_db()
    }
    pub fn layer_stats(&self, i: usize) -> LayerStats {
        self.demod.layer_stats(i)
    }
    pub fn rate_ok(&self) -> bool {
        self.rate_ok
    }
    /// Stream seconds of the symbols processed since the last call.
    pub fn take_time(&mut self) -> f64 {
        std::mem::take(&mut self.stream_secs)
    }

    pub(super) fn at(&self, i: i64) -> Complex32 {
        let k = i - self.base;
        if k >= 0 && (k as usize) < self.buf.len() {
            self.buf[k as usize]
        } else {
            Complex32::new(0.0, 0.0)
        }
    }

    pub(super) fn end(&self) -> i64 {
        self.base + self.buf.len() as i64
    }

    /// Feeds input samples (at the rate given to `new`).
    pub fn feed(&mut self, x: &[Complex32]) {
        if !self.rate_ok || x.is_empty() {
            return;
        }
        let clean: Vec<Complex32>;
        let mut src = x;
        if x.iter().any(|v| !(v.re.is_finite() && v.im.is_finite())) {
            clean = x
                .iter()
                .map(|v| {
                    if v.re.is_finite() && v.im.is_finite() {
                        *v
                    } else {
                        Complex32::new(0.0, 0.0)
                    }
                })
                .collect();
            src = &clean[..];
        }
        self.rs_out.clear();
        self.resampler.process(src, &mut self.rs_out);
        self.buf.extend_from_slice(&self.rs_out);
        for _ in 0..100_000 {
            if self.state == State::Searching {
                let need = (6 * (8192 + 2048) + 8192 + 2048) / self.dec();
                if self.buf.len() < need {
                    break;
                }
                if !self.acquire() {
                    // the analysis window is the start of the buffer: move on by half of what it needs
                    let drop = (need / 2).min(self.buf.len());
                    self.buf.drain(..drop);
                    self.base += drop as i64;
                }
            } else {
                if !self.step() {
                    break;
                }
                if self.state == State::Searching {
                    continue;
                }
                let keep = self.sym_start.round() as i64 - 2 * (self.n + self.g) as i64 - 64;
                if keep - self.base > (1 << 20) {
                    let drop = (keep - self.base) as usize;
                    self.buf.drain(..drop);
                    self.base += drop as i64;
                }
            }
        }
        if !self.tmcc_ok {
            self.searched_since += x.len() as i64;
            if self.searched_since > (3.0 * self.in_rate) as i64 {
                self.next_candidate();
            }
        }
        // bounded memory whatever happens
        if self.buf.len() > (1 << 23) {
            let drop = self.buf.len() - (1 << 22);
            self.buf.drain(..drop);
            self.base += drop as i64;
        }
    }
}
