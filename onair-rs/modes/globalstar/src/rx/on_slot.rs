// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// Centre of channel `idx` (0 .. 12), Hz.
pub fn channel_hz(idx: usize) -> f64 {
    FIRST_HZ + CHAN_HZ * idx as f64
}

impl GlobalstarRx {
    /// A monitor for complex input at `rate` (at least [`MIN_RATE`]; below it the monitor stays idle).
    pub fn new(rate: f64) -> GlobalstarRx {
        let mut r = GlobalstarRx {
            fs: 0.0,
            ready: false,
            dial_hz: 0.0,
            local_cap: true,
            nf_len: 0,
            frames_per_slot: 1,
            fft: None,
            scratch: Vec::new(),
            win: Vec::new(),
            w_norm: 1.0,
            blk: Vec::new(),
            blk_n: 0,
            acc: Vec::new(),
            frames_acc: 0,
            elapsed: 0,
            ch: vec![Chan::default(); CHANNELS],
            slots: 0,
            now: 0.0,
            next_publish: PUBLISH_SEC,
            last_any: -1e9,
            track: VecDeque::new(),
            events: VecDeque::new(),
            events_done: 0,
            last_dop: 0.0,
            last_snr: 0.0,
            active_now: 0,
            pending: Vec::new(),
            publish_due: false,
            level_db: -120.0,
        };
        for c in &mut r.ch {
            c.last_active = -1e9;
        }
        r.configure(rate);
        r
    }

    pub(super) fn dial(&self) -> f64 {
        if self.dial_hz > 0.0 {
            self.dial_hz
        } else {
            DEFAULT_DIAL_HZ
        }
    }

    pub(super) fn plan(&mut self) {
        let dial = self.dial();
        let n = self.nf_len;
        let df = self.fs / n.max(1) as f64;
        for (c, ch) in self.ch.iter_mut().enumerate() {
            ch.p_bins.clear();
            ch.c_bins.clear();
            ch.c_off.clear();
            ch.f_in = channel_hz(c) - dial;
            ch.in_view = ch.f_in.abs() + CENTROID_HALF + 0.1e6 <= 0.46 * self.fs;
            if !ch.in_view {
                continue;
            }
            for k in 0..n {
                let f = if k < n / 2 {
                    k as f64
                } else {
                    k as f64 - n as f64
                } * df;
                let d = f - ch.f_in;
                if d.abs() <= POWER_HALF {
                    ch.p_bins.push(k);
                }
                if d.abs() <= CENTROID_HALF {
                    ch.c_bins.push(k);
                    ch.c_off.push(d);
                }
            }
            if ch.p_bins.is_empty() {
                ch.in_view = false;
            }
        }
    }

    pub(super) fn configure(&mut self, rate: f64) {
        self.fs = if rate.is_finite() { rate } else { 0.0 };
        self.ready = self.fs >= MIN_RATE - 1.0 && self.fs <= 200e6;
        if !self.ready {
            return;
        }
        let mut n = 256usize;
        while n < 4096 && self.fs / n as f64 > 9000.0 {
            n *= 2;
        }
        self.nf_len = n;
        self.frames_per_slot = ((SLOT_SEC * self.fs / n as f64).round() as u32).max(1);
        let fft = FftPlanner::new().plan_fft_forward(n);
        self.scratch = vec![Complex32::default(); fft.get_inplace_scratch_len()];
        self.fft = Some(fft);
        // every frame is transformed (the C++ found a duty cycle of 2 raised the Doppler error from 653 Hz to 3.1 kHz rms)
        self.win = (0..n)
            .map(|i| {
                (0.5 - 0.5 * (2.0 * std::f64::consts::PI * (i as f64 + 0.5) / n as f64).cos())
                    as f32
            })
            .collect();
        self.w_norm = self.win.iter().map(|&w| w as f64 * w as f64).sum();
        self.blk = vec![Complex32::default(); n];
        self.acc = vec![0.0; n];
        self.plan();
        self.reset_state();
    }

    pub(super) fn reset_state(&mut self) {
        let shift = self.now;
        for p in &mut self.track {
            p.time_sec -= shift;
        }
        for e in &mut self.events {
            e.start_sec -= shift;
        }
        self.now = 0.0;
        self.next_publish = PUBLISH_SEC;
        self.slots = 0;
        self.blk_n = 0;
        self.frames_acc = 0;
        self.elapsed = 0;
        self.acc.iter_mut().for_each(|v| *v = 0.0);
        for c in &mut self.ch {
            c.warm_sum = 0.0;
            c.nf = 0.0;
            c.active = false;
            c.on_cnt = 0;
            c.off_cnt = 0;
            c.occ = 0.0;
            c.power = 0.0;
            c.snr = 0.0;
            c.dop_sum = 0.0;
            c.dop_n = 0;
            c.snr_max = 0.0;
            c.dop = 0.0;
            c.ev_start = 0.0;
            c.ev_last_on = 0.0;
            c.last_active -= shift;
            c.ev_dop0_set = false;
        }
        self.last_any = -1e9;
        self.active_now = 0;
        self.publish();
    }

    pub(super) fn close_event(&mut self, c: usize, end_sec: f64) {
        let ch = &mut self.ch[c];
        let dur = end_sec - ch.ev_start;
        if dur < 0.05 {
            return;
        }
        let e = Event {
            start_sec: ch.ev_start,
            duration_sec: dur,
            chan: c,
            peak_snr_db: ch.ev_peak,
            doppler_start_hz: ch.ev_dop0,
            doppler_end_hz: ch.dop as f32,
        };
        ch.events += 1;
        self.events.push_front(e);
        self.events.truncate(EVENTS_MAX);
        self.events_done += 1;
        if self.pending.len() < EVENTS_MAX {
            self.pending.push(e);
        }
    }

    pub(super) fn on_slot(&mut self) {
        let per = 1.0 / (self.frames_acc as f64 * self.nf_len as f64 * self.w_norm);
        self.slots += 1;
        let mut warm_min = 1e30f64;
        let now = self.now;
        for c in 0..CHANNELS {
            let mut close = None;
            {
                let ch = &mut self.ch[c];
                if !ch.in_view {
                    continue;
                }
                let p = ch.p_bins.iter().map(|&k| self.acc[k]).sum::<f64>() * per;
                ch.power = p;
                if self.slots <= WARM_SLOTS {
                    ch.warm_sum += p;
                    if self.slots == WARM_SLOTS {
                        warm_min = warm_min.min(ch.warm_sum / WARM_SLOTS as f64);
                    }
                    continue;
                }
                if ch.nf <= 0.0 || !ch.nf.is_finite() {
                    continue;
                }
                if p < ch.nf {
                    ch.nf += 0.3 * (p - ch.nf);
                } else if !ch.active && p < ch.nf * 1.6 {
                    ch.nf += 0.01 * (p - ch.nf);
                }
                let snr = 10.0 * (p / ch.nf).max(1e-30).log10();
                ch.snr = snr;
                let was = ch.active;
                if !ch.active {
                    ch.on_cnt = if snr > ON_DB { ch.on_cnt + 1 } else { 0 };
                    if ch.on_cnt >= ON_SLOTS {
                        ch.active = true;
                        ch.off_cnt = 0;
                    }
                } else {
                    ch.off_cnt = if snr < OFF_DB { ch.off_cnt + 1 } else { 0 };
                    if ch.off_cnt >= OFF_SLOTS {
                        ch.active = false;
                        ch.on_cnt = 0;
                    }
                }
                if ch.active && !was {
                    ch.ev_start = now - SLOT_SEC * ON_SLOTS as f64;
                    ch.ev_peak = 0.0;
                    ch.ev_dop0_set = false;
                }
                if !ch.active && was {
                    close = Some(ch.ev_last_on);
                }
                let mut skip_occ = false;
                if ch.active {
                    if ch.off_cnt == 0 {
                        ch.ev_last_on = now;
                    }
                    ch.last_active = now;
                    self.last_any = now;
                    ch.ev_peak = ch.ev_peak.max(snr as f32);
                    // the centroid of the spectrum above the floor against the channel centre
                    let nb = ch.nf / ch.p_bins.len() as f64 / per;
                    if snr < ON_DB {
                        // the hold-off after the end: no centroid (the neighbour leaks in)
                        ch.occ += (SLOT_SEC / OCC_TAU) * (1.0 - ch.occ);
                        skip_occ = true;
                    } else {
                        let (mut sw, mut sx) = (0.0, 0.0);
                        for (&k, &off) in ch.c_bins.iter().zip(&ch.c_off) {
                            let v = self.acc[k] - nb;
                            if v > 0.0 {
                                sw += v;
                                sx += v * off;
                            }
                        }
                        if sw > 0.0 {
                            let d = sx / sw;
                            ch.dop_sum += d;
                            ch.dop_n += 1;
                            ch.snr_max = ch.snr_max.max(snr as f32);
                            ch.dop = d;
                            if !ch.ev_dop0_set {
                                ch.ev_dop0 = d as f32;
                                ch.ev_dop0_set = true;
                            }
                        }
                    }
                }
                if !skip_occ {
                    let a = if ch.active { 1.0 } else { 0.0 };
                    ch.occ += (SLOT_SEC / OCC_TAU) * (a - ch.occ);
                }
            }
            if let Some(end) = close {
                self.close_event(c, end);
            }
        }
        if self.slots == WARM_SLOTS {
            // A channel already on during the first 0.2 s would take its signal for the floor: its floor is
            // capped 1 dB over the quieter of its neighbours (or the quietest channel of the band without the
            // local cap).
            let wm: Vec<f64> = self
                .ch
                .iter()
                .map(|c| {
                    if c.in_view {
                        c.warm_sum / WARM_SLOTS as f64
                    } else {
                        1e30
                    }
                })
                .collect();
            for c in 0..CHANNELS {
                if !self.ch[c].in_view {
                    continue;
                }
                let mut cap = warm_min;
                if self.local_cap {
                    cap = wm[c];
                    if c > 0 {
                        cap = cap.min(wm[c - 1]);
                    }
                    if c + 1 < CHANNELS {
                        cap = cap.min(wm[c + 1]);
                    }
                }
                self.ch[c].nf = wm[c].min(cap * 1.26);
            }
        }
        self.acc.iter_mut().for_each(|v| *v = 0.0);
        self.frames_acc = 0;
        self.elapsed = 0;
    }

    pub(super) fn publish(&mut self) {
        self.active_now = 0;
        let (mut dop_sum, mut dop_n, mut snr_max) = (0.0, 0, -100.0f32);
        for c in 0..CHANNELS {
            let ch = &mut self.ch[c];
            if ch.active {
                self.active_now += 1;
                if ch.dop_n > 0 {
                    let d = ch.dop_sum / ch.dop_n as f64;
                    ch.dop = d;
                    self.track.push_back(DopplerPoint {
                        time_sec: self.now,
                        chan: c,
                        hz: d as f32,
                        snr_db: ch.snr_max,
                    });
                    dop_sum += d;
                    dop_n += 1;
                }
                snr_max = snr_max.max(ch.snr as f32);
            }
            ch.dop_sum = 0.0;
            ch.dop_n = 0;
            ch.snr_max = 0.0;
        }
        while self.track.len() > TRACK_MAX {
            self.track.pop_front();
        }
        if dop_n > 0 {
            self.last_dop = dop_sum / dop_n as f64;
        }
        if self.active_now > 0 {
            self.last_snr = snr_max;
        }
        self.publish_due = true;
    }

    pub(super) fn frame_done(&mut self) {
        self.now += self.nf_len as f64 / self.fs;
        self.elapsed += 1;
        if self.elapsed >= self.frames_per_slot && self.frames_acc > 0 {
            self.on_slot();
        }
        if self.now >= self.next_publish {
            self.next_publish += PUBLISH_SEC;
            self.publish();
        }
    }

    pub(super) fn feed(&mut self, x: &[Complex32]) {
        let Some(fft) = self.fft.clone() else { return };
        let n = self.nf_len;
        let mut i = 0;
        while i < x.len() {
            let take = (n - self.blk_n).min(x.len() - i);
            for (d, s) in self.blk[self.blk_n..self.blk_n + take]
                .iter_mut()
                .zip(&x[i..i + take])
            {
                *d = clean(*s);
            }
            self.blk_n += take;
            i += take;
            if self.blk_n < n {
                break;
            }
            self.blk_n = 0;
            let pw: f64 = self.blk.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / n as f64;
            self.level_db = (10.0 * pw.max(1e-12).log10()) as f32;
            for (v, &w) in self.blk.iter_mut().zip(&self.win) {
                *v *= w;
            }
            fft.process_with_scratch(&mut self.blk, &mut self.scratch);
            for (a, v) in self.acc.iter_mut().zip(&self.blk) {
                *a += v.norm_sqr() as f64;
            }
            self.frames_acc += 1;
            self.frame_done();
        }
    }

    /// The summary line (as the C++ `globalstarSummary`).
    pub fn summary(&self) -> String {
        if self.active_now > 0 {
            return format!(
                "{} channel{} active, Doppler {:+.1} kHz, SNR {:.0} dB",
                self.active_now,
                if self.active_now == 1 { "" } else { "s" },
                self.last_dop / 1e3,
                self.last_snr
            );
        }
        if self.now - self.last_any < 30.0 {
            return "activity seen lately, idle now".into();
        }
        "listening: no Globalstar terminal uplink".into()
    }

    /// True while channel `c` (0 .. 12) is active.
    pub fn channel_active(&self, c: usize) -> bool {
        self.ch.get(c).is_some_and(|ch| ch.active)
    }

    /// The last Doppler (spectral centroid) of channel `c`, Hz.
    pub fn channel_doppler(&self, c: usize) -> f64 {
        self.ch.get(c).map_or(0.0, |ch| ch.dop)
    }

    /// The SNR of channel `c` in the channel bandwidth while active, dB.
    pub fn channel_snr(&self, c: usize) -> f64 {
        self.ch
            .get(c)
            .map_or(0.0, |ch| if ch.active { ch.snr } else { 0.0 })
    }

    /// Occupancy of channel `c` over the last minute, 0 .. 1.
    pub fn channel_occupancy(&self, c: usize) -> f64 {
        self.ch.get(c).map_or(0.0, |ch| ch.occ)
    }

    /// True when channel `c` is inside the sampled band.
    pub fn channel_in_view(&self, c: usize) -> bool {
        self.ch.get(c).is_some_and(|ch| ch.in_view)
    }

    /// The Doppler track, oldest first.
    pub fn track(&self) -> impl Iterator<Item = &DopplerPoint> {
        self.track.iter()
    }

    /// The event log, newest first.
    pub fn events(&self) -> impl Iterator<Item = &Event> {
        self.events.iter()
    }

    /// Seconds of input seen since the last reset.
    pub fn time_sec(&self) -> f64 {
        self.now
    }
}
