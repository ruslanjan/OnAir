// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Skimmer {
    pub fn new(centre: f64, window_hz: f64, id_base: u32) -> Skimmer {
        let mut tri_w = [0f32; TRI];
        for (j, w) in tri_w.iter_mut().enumerate() {
            *w = (R as f64 - (j as f64 - (R as f64 - 1.0)).abs()) as f32 / (R * R) as f32;
        }
        let half = ((window_hz.clamp(500.0, 10_500.0)) / BIN_HZ) as usize;
        Skimmer {
            centre,
            half,
            thr_db: 10.0,
            single: false,
            single_drop: false,
            focus_req: None,
            focus_id: None,
            id_base,
            fft: FftPlan::new(N),
            win: hann(N),
            fft_in: Vec::with_capacity(2 * N),
            fbuf: vec![Complex32::default(); N],
            held: vec![0.0; 2 * half + 1],
            floor_lin: 0.0,
            frames: 0,
            lp: lowpass_1k(),
            tri_w,
            chans: Vec::new(),
            kept: Vec::new(),
            next_id: 1,
            n_base: 0,
        }
    }

    pub fn set_threshold(&mut self, db: f32) {
        self.thr_db = db.clamp(4.0, 30.0);
    }
    pub fn set_single(&mut self, on: bool) {
        if on && !self.single {
            self.single_drop = true;
        }
        self.single = on;
    }
    /// The signal nearest `hz` (from this skimmer's centre) becomes the focus; a new one when none is near.
    pub fn set_focus(&mut self, hz: f64) {
        self.focus_req = Some(hz);
    }
    pub fn clear(&mut self) {
        self.chans.clear();
        self.kept.clear();
        self.focus_id = None;
    }

    pub(super) fn sec(&self) -> f64 {
        self.n_base as f64 / BASE
    }

    pub(super) fn find(&self, hz: f64, tol: f64) -> Option<usize> {
        let mut best = None;
        let mut bd = tol;
        for (i, c) in self.chans.iter().enumerate() {
            let d = (c.f - hz).abs();
            if d <= bd {
                bd = d;
                best = Some(i);
            }
        }
        best
    }

    pub(super) fn info(&self, c: &Chan) -> SignalInfo {
        SignalInfo {
            id: c.id,
            offset_hz: c.f + self.centre,
            wpm: c.tm.wpm() as f32,
            dash_ratio: c.tm.dash_ratio() as f32,
            char_gap_dots: c.tm.char_gap_dots() as f32,
            snr_db: if c.lo > 0.0 {
                20.0 * (c.hi.max(1e-6) / c.lo).log10()
            } else {
                0.0
            },
            key: c.keyer.key(),
            locked: c.tm.locked(),
            farnsworth: c.tm.farnsworth(),
            live: true,
            last_active: c.last_active,
            chars: c.chars,
            bad: c.bad,
            text: c.text.clone(),
            calls: c.calls.clone(),
            channel: c.channel.clone(),
        }
    }

    pub(super) fn retire(&mut self, i: usize) {
        let c = self.chans.remove(i);
        if c.chars == 0 {
            return;
        }
        let mut s = self.info(&c);
        s.live = false;
        s.key = false;
        self.kept.push(s);
        if self.kept.len() > KEPT_MAX {
            self.kept.remove(0);
        }
    }

    pub(super) fn add(&mut self, hz: f64, manual: bool) -> usize {
        let now = self.sec();
        let id = self.id_base + self.next_id;
        self.next_id += 1;
        let mut c = Chan {
            id,
            f: 0.0,
            manual,
            rot: (1.0, 0.0),
            step: (1.0, 0.0),
            rot_count: 0,
            tri: [Complex32::default(); 2 * TRI],
            tri_pos: 0,
            phase: 0,
            fir: [Complex32::default(); 2 * FIR],
            fir_pos: 0,
            init: false,
            raw: false,
            hi: 0.0,
            lo: 0.0,
            tm: Timing::default(),
            keyer: Keyer::default(),
            text: String::new(),
            calls: Vec::new(),
            channel: format!("CW {:+.0} Hz", hz + self.centre),
            last_active: now,
            last_peak: now,
            chars: 0,
            bad: 0,
        };
        c.set_freq(hz);
        // a new signal where a gone one was: its text goes on
        if let Some(k) = self
            .kept
            .iter()
            .position(|k| (k.offset_hz - self.centre - hz).abs() <= 60.0)
        {
            let k = self.kept.remove(k);
            c.id = k.id;
            c.text = k.text;
            c.calls = k.calls;
            c.chars = k.chars;
            c.bad = k.bad;
            c.channel = k.channel;
        }
        self.chans.push(c);
        self.chans.len() - 1
    }

    pub(super) fn skirt(&self, i: usize, v: f32) -> bool {
        let span = (500.0 / BIN_HZ) as usize;
        let lo = i.saturating_sub(span);
        let hi = (i + span + 1).min(self.held.len());
        self.held[lo..hi].iter().any(|&h| h > 1000.0 * v)
    }

    pub(super) fn spectrum_frame(&mut self) {
        for i in 0..N {
            self.fbuf[i] = self.fft_in[i] * self.win[i];
        }
        self.fft.run(&mut self.fbuf);
        let w = 2 * self.half + 1;
        let scale = 4.0 / (N as f32 * N as f32);
        for i in 0..w {
            let k = (i as isize - self.half as isize).rem_euclid(N as isize) as usize;
            let p = self.fbuf[k].norm_sqr() * scale;
            let h = &mut self.held[i];
            *h += if p > *h { 0.6 } else { 0.04 } * (p - *h);
            if !h.is_finite() {
                *h = 0.0;
            }
        }
        let mut srt = self.held.clone();
        let mid = w / 2;
        srt.select_nth_unstable_by(mid, f32::total_cmp);
        self.floor_lin = srt[mid];
        self.frames += 1;
        if self.frames < 12 {
            return;
        }
        let thr = self.floor_lin * 10f32.powf(self.thr_db / 10.0);
        let now = self.sec();
        const SEP: usize = 5;
        for i in SEP..w.saturating_sub(SEP) {
            let v = self.held[i];
            if v < thr || v <= 0.0 {
                continue;
            }
            if (i - SEP..=i + SEP).any(|j| j != i && self.held[j] > v) {
                continue;
            }
            let a = db(self.held[i - 1] as f64);
            let b = db(v as f64);
            let c = db(self.held[i + 1] as f64);
            let den = a - 2.0 * b + c;
            let d = if den < 0.0 {
                (0.5 * (a - c) / den).clamp(-0.5, 0.5)
            } else {
                0.0
            };
            let hz = (i as f64 - self.half as f64 + d) * BIN_HZ;
            if let Some(ci) = self.find(hz, 40.0) {
                let ch = &mut self.chans[ci];
                ch.last_peak = now;
                if !ch.manual {
                    let nf = ch.f + 0.05 * (hz - ch.f);
                    ch.set_freq(nf);
                }
            } else if !self.single
                && self.find(hz, 60.0).is_none()
                && self.chans.len() < MAX_SIGNALS
                && !self.skirt(i, v)
            {
                self.add(hz, false);
            }
        }
        if self.single_drop {
            self.single_drop = false;
            let mut i = 0;
            while i < self.chans.len() {
                if Some(self.chans[i].id) != self.focus_id {
                    self.retire(i);
                } else {
                    i += 1;
                }
            }
        }
        // signals silent for 30 s are dropped (not the focus); two that drifted onto each other become one
        let mut i = 0;
        while i < self.chans.len() {
            let c = &self.chans[i];
            if Some(c.id) != self.focus_id && now - c.last_active.max(c.last_peak) > 30.0 {
                self.retire(i);
            } else {
                i += 1;
            }
        }
        let mut i = 0;
        while i < self.chans.len() {
            let mut j = i + 1;
            while j < self.chans.len() {
                if (self.chans[i].f - self.chans[j].f).abs() < 25.0
                    && Some(self.chans[j].id) != self.focus_id
                    && self.chans[j].chars <= self.chans[i].chars
                {
                    self.chans.remove(j);
                } else {
                    j += 1;
                }
            }
            i += 1;
        }
    }

    pub(super) fn take_focus(&mut self) {
        let Some(hz) = self.focus_req.take() else {
            return;
        };
        let ci = match self.find(hz, 60.0) {
            Some(i) => Some(i),
            None if self.chans.len() < MAX_SIGNALS + 4 => Some(self.add(hz, true)),
            None => None,
        };
        if let Some(i) = ci {
            self.focus_id = Some(self.chans[i].id);
            self.chans[i].manual = true;
        }
        let f = self.focus_id;
        for c in self.chans.iter_mut() {
            if c.manual && Some(c.id) != f && c.chars == 0 {
                c.manual = false;
            }
        }
    }

    /// 24 kHz complex in.
    pub fn process(&mut self, x: &[Complex32], ev: &mut Events) {
        self.take_focus();
        let (lp, tri_w) = (self.lp, self.tri_w);
        for &v in x {
            // the spectrum and the signal paths sample by sample: the output does not depend on the block size
            self.fft_in.push(v);
            if self.fft_in.len() >= N {
                self.spectrum_frame();
                self.fft_in.drain(..HOP);
            }
            self.n_base += 1;
            let now = self.n_base as f64 / BASE;
            let (vr, vi) = (v.re as f64, v.im as f64);
            for c in self.chans.iter_mut() {
                let (rr, ri) = c.rot;
                let m = Complex32::new((vr * rr - vi * ri) as f32, (vr * ri + vi * rr) as f32);
                let (sr, si) = c.step;
                c.rot = (rr * sr - ri * si, rr * si + ri * sr);
                c.rot_count += 1;
                if c.rot_count >= 4096 {
                    let a = (c.rot.0 * c.rot.0 + c.rot.1 * c.rot.1).sqrt().max(1e-9);
                    c.rot = (c.rot.0 / a, c.rot.1 / a);
                    c.rot_count = 0;
                }
                c.tri[c.tri_pos] = m;
                c.tri[c.tri_pos + TRI] = m;
                c.tri_pos += 1;
                if c.tri_pos >= TRI {
                    c.tri_pos = 0;
                }
                c.phase += 1;
                if c.phase < R {
                    continue;
                }
                c.phase = 0;
                let w = &c.tri[c.tri_pos..c.tri_pos + TRI];
                let mut d = Complex32::default();
                for j in 0..TRI {
                    d += w[j] * tri_w[j];
                }
                c.fir[c.fir_pos] = d;
                c.fir[c.fir_pos + FIR] = d;
                c.fir_pos += 1;
                if c.fir_pos >= FIR {
                    c.fir_pos = 0;
                }
                let h = &c.fir[c.fir_pos..c.fir_pos + FIR];
                let mut y = Complex32::default();
                for j in 0..FIR {
                    y += h[j] * lp[j];
                }
                let e = y.norm();
                let e = if e.is_finite() { e } else { 0.0 };
                detect(c, e, now, ev);
            }
        }
    }

    /// Live and kept signals.
    pub fn signals(&self) -> Vec<SignalInfo> {
        let mut v: Vec<SignalInfo> = self.chans.iter().map(|c| self.info(c)).collect();
        v.extend(self.kept.iter().cloned());
        v
    }
    pub fn focus_id(&self) -> Option<u32> {
        self.focus_id
    }
    pub fn floor_db(&self) -> f32 {
        db(self.floor_lin as f64) as f32
    }
}

/// The detector and the timing decoder of one signal, once a millisecond.
pub(super) fn detect(c: &mut Chan, e: f32, now: f64, ev: &mut Events) {
    if !c.init {
        c.init = true;
        c.lo = e;
        c.hi = e;
    }
    let span = c.hi - c.lo;
    let open = c.hi > 2.8 * c.lo;
    let k = if c.raw {
        e > c.lo + 0.35 * span
    } else {
        open && e > c.lo + 0.5 * span
    };
    if e > c.hi {
        c.hi += 0.05 * (e - c.hi);
    }
    if c.raw {
        c.hi += 0.01 * (e - c.hi);
    } else {
        c.lo += if e < c.lo { 0.05 } else { 0.004 } * (e - c.lo);
    }
    c.hi -= 0.0005 * (c.hi - c.lo);
    c.raw = k;
    c.keyer.sample(k, &mut c.tm);
    if c.keyer.key() {
        c.last_active = now;
    }
    let s = c.tm.take();
    if s.is_empty() {
        return;
    }
    for ch in s.chars() {
        if ch == '*' {
            c.bad += 1;
        }
        if ch != ' ' {
            c.chars += 1;
        }
    }
    c.text.push_str(&s);
    keep_tail(&mut c.text, TEXT_MAX);
    ev.text.push((c.channel.clone(), s));
    // the callsigns of the finished words (the last word may still grow)
    let done = &c.text[..c.text.rfind(' ').unwrap_or(0)];
    for k in callsigns(done) {
        if c.calls.contains(&k) {
            continue;
        }
        let info = SignalInfo {
            id: c.id,
            offset_hz: c.f,
            wpm: c.tm.wpm() as f32,
            snr_db: if c.lo > 0.0 {
                20.0 * (c.hi.max(1e-6) / c.lo).log10()
            } else {
                0.0
            },
            channel: c.channel.clone(),
            ..SignalInfo::default()
        };
        ev.spots.push((k.clone(), info));
        c.calls.push(k);
        if c.calls.len() > 16 {
            c.calls.remove(0);
        }
    }
}

/// The receiver: narrow (one skimmer), or the whole span tiled by 12 kHz slices.
pub struct CwSkimmer {
    pub(super) in_rate: f64,
    pub(super) wide: bool,
    pub(super) window_hz: f64,
    pub(super) thr_db: f32,
    pub(super) single: bool,
    pub(super) narrow: Option<(Resampler, Skimmer)>,
    pub(super) slices: Vec<(Mixer, Resampler, Skimmer, f64)>,
    pub(super) buf: Vec<Complex32>,
    pub(super) buf2: Vec<Complex32>,
    pub(super) n_in: u64,
    pub(super) next_table: u64,
    pub(super) power: f64,
    pub(super) n_power: u64,
    pub(super) level_db: f32,
    pub decodes: u64,
    pub(super) spotted: Vec<(String, u32)>,
}
