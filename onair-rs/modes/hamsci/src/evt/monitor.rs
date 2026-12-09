// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl EvtMonitor {
    pub fn new(kind: EvtKind, rate: f64) -> Self {
        EvtMonitor::blank(kind, rate)
    }

    /// The front-end decimation of a kind at an input rate (the generators use it too).
    pub fn decimation(kind: EvtKind, rate: f64) -> usize {
        let target = match kind {
            EvtKind::Schumann => 200.0,
            EvtKind::Whistler => 24_000.0,
            EvtKind::Jove | EvtKind::Callisto => rate,
            _ => 2000.0,
        };
        if rate / target < 1.0 {
            1
        } else {
            ((rate / target + 0.5).floor() as usize).max(1)
        }
    }

    pub fn set_offset(&mut self, hz: f64) {
        self.offset_hz = if hz.is_finite() { hz } else { 0.0 };
    }

    pub fn reset(&mut self) {
        self.reconfigure();
    }

    pub fn take(&mut self) -> Vec<EvtEvent> {
        std::mem::take(&mut self.fresh)
    }

    pub(super) fn thr(&self, dflt: f64) -> f64 {
        if self.thr_db > 0.0 { self.thr_db } else { dflt }
    }

    pub(super) fn reconfigure(&mut self) {
        let (off, thr) = (self.offset_hz, self.thr_db);
        *self = EvtMonitor::blank(self.kind, self.rate);
        self.offset_hz = off;
        self.thr_db = thr;
    }

    pub(super) fn blank(kind: EvtKind, rate: f64) -> Self {
        let rate = if rate.is_finite() && rate > 0.0 {
            rate
        } else {
            1.0
        };
        let mut m = EvtMonitor::raw(kind, rate);
        m.real_only = matches!(kind, EvtKind::Schumann | EvtKind::Whistler);
        m.dec = EvtMonitor::decimation(kind, rate);
        m.fs = rate / m.dec as f64;
        let fs = m.fs;
        match kind {
            EvtKind::Schumann => {
                m.n = 2048;
                m.hop = 1024;
                m.st.row_sec = m.hop as f64 / fs;
                m.st.bin_hz = fs / m.n as f64;
                m.st.trend_name = "fundamental peak, Hz";
                m.st.trend2_name = "fundamental peak, dB over baseline";
            }
            EvtKind::Whistler => {
                m.n = 512;
                m.hop = 128;
                m.st.row_sec = 19.0 * 128.0 / fs;
                m.st.bin_hz = fs / m.n as f64 * 2.0;
                m.st.f0_hz = 500.0;
                m.st.trend_name = "events per minute";
                m.st.trend2_name = "sferics per minute";
            }
            EvtKind::Eme => {
                m.n = 512;
                m.hop = 128;
                m.st.row_sec = m.hop as f64 * 4.0 / fs;
                m.st.bin_hz = fs / m.n as f64 * 2.0;
                m.st.trend_name = "echo level, dB (last in the minute)";
                m.st.trend2_name = "echo delay, s";
            }
            EvtKind::Jove | EvtKind::Callisto => {
                let target_bin = if kind == EvtKind::Jove {
                    31_250.0
                } else {
                    62_500.0
                };
                let mut n = 8;
                while n < 256 && fs / (n * 2) as f64 >= target_bin * 0.7 {
                    n *= 2;
                }
                m.n = n;
                m.hop = n;
                m.st.row_sec = if kind == EvtKind::Jove { 0.1 } else { 0.25 };
                m.st.bin_hz = fs / n as f64;
                m.st.f0_hz = -fs / 2.0;
                m.row_frames = ((m.st.row_sec * fs / n as f64).round() as usize).max(1);
                m.st.trend_name = "background level, dB re first minute";
                m.st.trend2_name = "bursts per minute";
            }
            EvtKind::Aurora => {
                m.n = 1024;
                m.hop = 1024;
                m.st.row_sec = m.hop as f64 / fs;
                m.st.bin_hz = fs / m.n as f64 * 4.0;
                m.st.f0_hz = -fs / 2.0;
                m.st.trend_name = "peak S/N in the minute, dB";
                m.st.trend2_name = "best width, Hz";
            }
        }
        m.win = crate::util::hann(m.n);
        m.wp = m.win.iter().map(|w| w * w).sum();
        m.buf = vec![Cd::new(0.0, 0.0); m.n];
        m.st.level_db = -200.0;
        m
    }

    pub(super) fn raw(kind: EvtKind, rate: f64) -> Self {
        // the fields, all empty
        EvtMonitor {
            kind,
            rate,
            offset_hz: 0.0,
            thr_db: -1.0,
            dec: 1,
            fs: rate,
            nco: 0.0,
            acc: Cd::new(0.0, 0.0),
            acc_n: 0,
            real_only: false,
            y: Vec::new(),
            out_n: 0,
            st: EvtState::default(),
            fresh: Vec::new(),
            next_trend: 60.0,
            trend_cnt1: 0,
            trend_max: 0.0,
            trend_sum: 0.0,
            trend_n: 0,
            n: 8,
            hop: 8,
            win: Vec::new(),
            wp: 1.0,
            buf: Vec::new(),
            p: Vec::new(),
            frame: Vec::new(),
            row_no: 0,
            row_end: 0.0,
            avg: Vec::new(),
            avg_count: 0,
            hp: 0.0,
            lp1: 0.0,
            lp2: 0.0,
            prev_x: 0.0,
            blk_e: 0.0,
            blk_n: 0,
            blk_hist: VecDeque::new(),
            t_on: false,
            t_start: 0.0,
            t_peak: 0.0,
            t_rows: 0,
            ring: VecDeque::new(),
            floor_p: Vec::new(),
            ring_base: 0,
            last_whistler_t: -100.0,
            last_tweek_t: -100.0,
            next_check: 0,
            bb_hist: VecDeque::new(),
            sferic_count: 0,
            disp_acc_n: 0,
            disp_acc: Vec::new(),
            pring: VecDeque::new(),
            g_noise: 0.0,
            g_noise_n: 0,
            pulses: Vec::new(),
            tx_on: false,
            tx_start: 0,
            tx_bins: Vec::new(),
            tx_psum: 0.0,
            tx_pn: 0,
            off_rows: 0,
            bg: Vec::new(),
            var: Vec::new(),
            row_pow: Vec::new(),
            fr: 0,
            row_frames: 1,
            ev_on: false,
            ev_inactive: 0,
            ev_start: 0.0,
            ev_peak: 0.0,
            ev_bw: 0.0,
            ev_t: Vec::new(),
            ev_c: Vec::new(),
            bg_rows: 0,
            minute_level_sum: 0.0,
            minute_level_n: 0,
            level0: None,
            a_on: false,
            a_hits: 0,
            a_miss: 0,
            a_start: 0.0,
            a_peak: 0.0,
            a_snr: Vec::new(),
            a_width: Vec::new(),
            a_dop: Vec::new(),
        }
    }

    // ------------------------------------------------------------------------------------- shared
    pub(super) fn emit(&mut self, e: EvtEvent) {
        self.st.events_total += 1;
        if self.fresh.len() < 1000 {
            self.fresh.push(e);
        }
    }

    pub(super) fn push_trend(&mut self, a: f32, b: f32) {
        self.st.trend.push(a);
        self.st.trend2.push(b);
        if self.st.trend.len() > 1440 {
            self.st.trend.remove(0);
            self.st.trend2.remove(0);
        }
    }

    pub(super) fn push_row(&mut self, r: Vec<f32>) {
        self.st.rows.push_back(r);
        while self.st.rows.len() > SHOW_ROWS {
            self.st.rows.pop_front();
        }
    }

    pub(super) fn front(&mut self, x: &[Complex32]) {
        let w = if self.real_only {
            0.0
        } else {
            -2.0 * PI * self.offset_hz / self.rate
        };
        for &v in x {
            let mut v =
                if v.re.is_finite() && v.im.is_finite() && v.re.abs() < 1e15 && v.im.abs() < 1e15 {
                    Cd::new(f64::from(v.re), f64::from(v.im))
                } else {
                    Cd::new(0.0, 0.0)
                };
            if self.real_only {
                v.im = 0.0;
            } else if w != 0.0 {
                self.nco += w;
                if self.nco < -PI {
                    self.nco += 2.0 * PI;
                }
                if self.nco > PI {
                    self.nco -= 2.0 * PI;
                }
                v *= Cd::new(self.nco.cos(), self.nco.sin());
            }
            self.acc += v;
            self.acc_n += 1;
            if self.acc_n >= self.dec {
                self.y.push(self.acc / self.acc_n as f64);
                self.acc = Cd::new(0.0, 0.0);
                self.acc_n = 0;
            }
        }
    }

    pub fn feed(&mut self, x: &[Complex32]) {
        self.front(x);
        match self.kind {
            EvtKind::Schumann => self.run_schumann(),
            _ => self.run_frames(),
        }
        self.st.time_sec = self.out_n as f64 / self.fs;
        while self.st.time_sec >= self.next_trend {
            self.next_trend += 60.0;
            self.minute_end();
        }
    }

    pub(super) fn run_frames(&mut self) {
        let y = std::mem::take(&mut self.y);
        self.frame.extend_from_slice(&y);
        self.out_n += y.len() as u64;
        self.y = y;
        self.y.clear();
        let mut pos = 0;
        while self.frame.len() - pos >= self.n {
            for i in 0..self.n {
                self.buf[i] = self.frame[pos + i] * self.win[i];
            }
            fft(&mut self.buf);
            self.p.clear();
            let wp = self.wp;
            self.p.extend(self.buf.iter().map(|z| z.norm_sqr() / wp));
            self.row_end =
                (self.out_n as f64 - self.frame.len() as f64 + pos as f64 + self.n as f64)
                    / self.fs;
            pos += self.hop;
            match self.kind {
                EvtKind::Schumann => self.schumann_frame(),
                EvtKind::Whistler => self.whistler_row(),
                EvtKind::Eme => self.eme_row(),
                EvtKind::Jove | EvtKind::Callisto => {
                    let n = self.n;
                    if self.row_pow.len() != n {
                        self.row_pow = vec![0.0; n];
                    }
                    for k in 0..n {
                        self.row_pow[(k + n / 2) % n] += self.p[k];
                    }
                    self.fr += 1;
                    if self.fr >= self.row_frames {
                        self.burst_row();
                        self.fr = 0;
                        self.row_pow.iter_mut().for_each(|v| *v = 0.0);
                    }
                }
                EvtKind::Aurora => self.aurora_row(),
            }
        }
        self.frame.drain(..pos);
    }

    pub(super) fn minute_end(&mut self) {
        match self.kind {
            EvtKind::Schumann => {
                let a = self.st.peak_hz.first().copied().unwrap_or(0.0);
                let b = self.st.peak_db.first().copied().unwrap_or(0.0);
                self.push_trend(a, b);
            }
            EvtKind::Whistler => {
                let (a, b) = (self.trend_cnt1 as f32, self.sferic_count as f32);
                self.push_trend(a, b);
                self.trend_cnt1 = 0;
                self.sferic_count = 0;
            }
            EvtKind::Eme | EvtKind::Aurora => {
                let (a, b) = if self.trend_n > 0 {
                    (
                        self.trend_max as f32,
                        (self.trend_sum / self.trend_n as f64) as f32,
                    )
                } else {
                    (0.0, 0.0)
                };
                self.push_trend(a, b);
                self.trend_max = 0.0;
                self.trend_sum = 0.0;
                self.trend_n = 0;
            }
            EvtKind::Jove | EvtKind::Callisto => {
                let l = if self.minute_level_n > 0 {
                    self.minute_level_sum / self.minute_level_n as f64
                } else {
                    0.0
                };
                if self.level0.is_none() && self.minute_level_n > 0 {
                    self.level0 = Some(l);
                }
                let b = self.trend_cnt1 as f32;
                self.push_trend((l - self.level0.unwrap_or(0.0)) as f32, b);
                self.trend_cnt1 = 0;
                self.minute_level_sum = 0.0;
                self.minute_level_n = 0;
            }
        }
    }

    // ------------------------------------------------------------------------------------- Schumann
    // Decimated to about 200 Hz, 2048-point spectra (0.1 Hz), a 5 minute average; the five lowest resonances are
    // looked for around 7.83, 14.1, 20.3, 26.3 and 32.5 Hz and count when 2 dB over the median baseline. Transients:
    // a 5 .. 40 Hz band energy in 0.5 s blocks against the median of the last 5 minutes.
    pub(super) fn run_schumann(&mut self) {
        let fs = self.fs;
        let a_hp = (-2.0 * PI * 5.0 / fs).exp();
        let a_lp = 1.0 - (-2.0 * PI * 40.0 / fs).exp();
        let blk = ((fs * 0.5).round() as usize).max(1);
        let ys = std::mem::take(&mut self.y);
        for (i, v) in ys.iter().enumerate() {
            let xv = v.re;
            self.hp = a_hp * (self.hp + xv - self.prev_x);
            self.prev_x = xv;
            self.lp1 += a_lp * (self.hp - self.lp1);
            self.lp2 += a_lp * (self.lp1 - self.lp2);
            self.blk_e += self.lp2 * self.lp2;
            self.blk_n += 1;
            if self.blk_n >= blk {
                let e = self.blk_e / self.blk_n as f64;
                self.blk_e = 0.0;
                self.blk_n = 0;
                let ready = self.blk_hist.len() >= 60;
                let med = if ready {
                    median(self.blk_hist.make_contiguous())
                } else {
                    0.0
                };
                let dbv = if ready { db10(e / med.max(1e-30)) } else { 0.0 };
                let t = (self.out_n + i as u64) as f64 / fs;
                if ready && dbv >= self.thr(8.0) {
                    if !self.t_on {
                        self.t_on = true;
                        self.t_start = t - 0.5;
                        self.t_peak = dbv;
                        self.t_rows = 0;
                    }
                    self.t_peak = self.t_peak.max(dbv);
                    self.t_rows += 1;
                } else if self.t_on {
                    let ev = EvtEvent {
                        time_sec: self.t_start,
                        dur_sec: self.t_rows as f64 * 0.5,
                        kind: "transient".into(),
                        peak_db: self.t_peak,
                        note: "ELF transient in 5 - 40 Hz".into(),
                        ..EvtEvent::default()
                    };
                    self.emit(ev);
                    self.t_on = false;
                }
                if !self.t_on {
                    self.blk_hist.push_back(e);
                    if self.blk_hist.len() > 600 {
                        self.blk_hist.pop_front();
                    }
                }
                self.st.level_db = db10(e) as f32;
            }
        }
        self.y = ys;
        self.run_frames();
    }
}
