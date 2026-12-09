// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Globalstar activity monitor (port of C++ core/src/globalstar/globalstar_rx.cpp).
//!
//! The L-band 1610 - 1626.5 MHz band is the terminal UPLINK (mobile to satellite): 13 CDMA channels of 1.23 MHz.
//! The CDMA signal is spread and encrypted; nothing of its content is decoded. Windowed FFT frames of the whole
//! sampled band are averaged into 10 ms slots; each channel gets its power, a noise floor tracker, an on / off
//! decision with hysteresis and, while on, the centroid of its spectrum (the Doppler shift against the channel
//! centre). A finished stretch of activity is one decode.

use crate::util::clean;
use onair_core::{
    Complex32, Decode, Error, ImageOut, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TableOut,
};
use rustfft::{Fft, FftPlanner};
use std::collections::VecDeque;
use std::sync::Arc;

pub const ID: ModeId = ModeId("globalstar");

/// The 1.23 MHz CDMA channels of the 1610 - 1626.5 MHz terminal uplink band.
pub const CHANNELS: usize = 13;
/// Channel spacing, Hz.
pub const CHAN_HZ: f64 = 1.23e6;
/// Centre of channel 1, Hz.
pub const FIRST_HZ: f64 = 1611.25e6;
/// The band centre: the dial assumed when the tuned frequency is unknown.
pub const DEFAULT_DIAL_HZ: f64 = 1618.25e6;
/// The lowest input rate the monitor works at.
pub const MIN_RATE: f64 = 3.0e6;

const TRACK_MAX: usize = 2400;
const EVENTS_MAX: usize = 200;
const SLOT_SEC: f64 = 0.01;
const PUBLISH_SEC: f64 = 0.25;
const POWER_HALF: f64 = 0.615e6;
const CENTROID_HALF: f64 = 0.64e6;
const WARM_SLOTS: u32 = 20;
const ON_DB: f64 = 0.8;
const OFF_DB: f64 = 0.4;
const ON_SLOTS: u32 = 3;
const OFF_SLOTS: u32 = 10;
const OCC_TAU: f64 = 60.0;

/// Centre of channel `idx` (0 .. 12), Hz.
pub fn channel_hz(idx: usize) -> f64 {
    FIRST_HZ + CHAN_HZ * idx as f64
}

#[derive(Clone, Debug, Default)]
struct Chan {
    in_view: bool,
    f_in: f64,
    p_bins: Vec<usize>,
    c_bins: Vec<usize>,
    c_off: Vec<f64>,
    warm_sum: f64,
    nf: f64,
    active: bool,
    on_cnt: u32,
    off_cnt: u32,
    occ: f64,
    power: f64,
    snr: f64,
    dop_sum: f64,
    dop_n: u32,
    snr_max: f32,
    dop: f64,
    ev_start: f64,
    ev_last_on: f64,
    ev_peak: f32,
    ev_dop0: f32,
    ev_dop0_set: bool,
    last_active: f64,
    events: u32,
}

/// One point of the Doppler track.
#[derive(Clone, Copy, Debug)]
pub struct DopplerPoint {
    pub time_sec: f64,
    pub chan: usize,
    pub hz: f32,
    pub snr_db: f32,
}

/// One stretch of activity on one channel.
#[derive(Clone, Copy, Debug)]
pub struct Event {
    pub start_sec: f64,
    pub duration_sec: f64,
    pub chan: usize,
    pub peak_snr_db: f32,
    pub doppler_start_hz: f32,
    pub doppler_end_hz: f32,
}

/// The receiver.
pub struct GlobalstarRx {
    fs: f64,
    ready: bool,
    dial_hz: f64,
    local_cap: bool,
    nf_len: usize,
    frames_per_slot: u32,
    fft: Option<Arc<dyn Fft<f32>>>,
    scratch: Vec<Complex32>,
    win: Vec<f32>,
    w_norm: f64,
    blk: Vec<Complex32>,
    blk_n: usize,
    acc: Vec<f64>,
    frames_acc: u32,
    elapsed: u32,
    ch: Vec<Chan>,
    slots: u32,
    now: f64,
    next_publish: f64,
    last_any: f64,
    track: VecDeque<DopplerPoint>,
    events: VecDeque<Event>,
    events_done: u64,
    last_dop: f64,
    last_snr: f32,
    active_now: usize,
    /// Events finished since the last `process` output.
    pending: Vec<Event>,
    publish_due: bool,
    level_db: f32,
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

    fn dial(&self) -> f64 {
        if self.dial_hz > 0.0 {
            self.dial_hz
        } else {
            DEFAULT_DIAL_HZ
        }
    }

    fn plan(&mut self) {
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

    fn configure(&mut self, rate: f64) {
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

    fn reset_state(&mut self) {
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

    fn close_event(&mut self, c: usize, end_sec: f64) {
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

    fn on_slot(&mut self) {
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

    fn publish(&mut self) {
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

    fn frame_done(&mut self) {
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

    fn feed(&mut self, x: &[Complex32]) {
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

    fn channels_table(&self) -> TableOut {
        let rows = self
            .ch
            .iter()
            .enumerate()
            .map(|(i, c)| {
                let db = |x: f64| format!("{:.1}", 10.0 * x.max(1e-12).log10());
                if !c.in_view {
                    return vec![
                        format!("{}", i + 1),
                        format!("{:.2}", channel_hz(i) / 1e6),
                        "out of band".into(),
                        String::new(),
                        String::new(),
                        String::new(),
                        String::new(),
                        String::new(),
                        String::new(),
                    ];
                }
                vec![
                    format!("{}", i + 1),
                    format!("{:.2}", channel_hz(i) / 1e6),
                    if c.active { "active" } else { "idle" }.into(),
                    db(c.power),
                    if c.nf > 0.0 { db(c.nf) } else { "-".into() },
                    if c.active {
                        format!("{:.1}", c.snr)
                    } else {
                        String::new()
                    },
                    format!("{:.0}", c.occ * 100.0),
                    if c.active {
                        format!("{:+.1}", c.dop / 1e3)
                    } else {
                        String::new()
                    },
                    format!("{}", c.events),
                ]
            })
            .collect();
        TableOut {
            key: "globalstar.channels".into(),
            title: "Globalstar channels (uplink, 1.23 MHz CDMA)".into(),
            columns: [
                "Ch",
                "MHz",
                "State",
                "Power dBFS",
                "Floor dBFS",
                "SNR dB",
                "Occupancy %",
                "Doppler kHz",
                "Events",
            ]
            .iter()
            .map(|s| (*s).to_string())
            .collect(),
            rows,
        }
    }

    /// The Doppler track as a picture: time across (the last 60 s), Doppler up (+-40 kHz), a colour per channel.
    fn track_image(&self) -> ImageOut {
        const W: usize = 480;
        const H: usize = 200;
        let mut px = vec![0u8; W * H * 4];
        for p in px.chunks_exact_mut(4) {
            p.copy_from_slice(&[16, 16, 24, 255]);
        }
        // zero line
        for x in 0..W {
            let i = ((H / 2) * W + x) * 4;
            px[i..i + 4].copy_from_slice(&[60, 60, 70, 255]);
        }
        let t1 = self.now;
        let t0 = t1 - 60.0;
        for p in &self.track {
            if p.time_sec < t0 || !p.hz.is_finite() {
                continue;
            }
            let x = ((p.time_sec - t0) / 60.0 * (W - 1) as f64).round() as i64;
            let y = ((0.5 - p.hz as f64 / 80_000.0) * (H - 1) as f64).round() as i64;
            let hue = p.chan as f32 / CHANNELS as f32;
            let rgb = hue_rgb(hue);
            for dy in -1..=1 {
                for dx in -1..=1 {
                    let (xx, yy) = (x + dx, y + dy);
                    if (0..W as i64).contains(&xx) && (0..H as i64).contains(&yy) {
                        let i = (yy as usize * W + xx as usize) * 4;
                        px[i..i + 4].copy_from_slice(&[rgb[0], rgb[1], rgb[2], 255]);
                    }
                }
            }
        }
        ImageOut {
            key: "globalstar.doppler".into(),
            title: "Doppler track (last 60 s, +-40 kHz)".into(),
            width: W as u32,
            height: H as u32,
            rgba: px,
            partial: true,
        }
    }
}

fn hue_rgb(h: f32) -> [u8; 3] {
    let h6 = (h.fract() * 6.0).clamp(0.0, 5.999);
    let f = h6.fract();
    let (r, g, b) = match h6 as u32 {
        0 => (1.0, f, 0.0),
        1 => (1.0 - f, 1.0, 0.0),
        2 => (0.0, 1.0, f),
        3 => (0.0, 1.0 - f, 1.0),
        4 => (f, 0.0, 1.0),
        _ => (1.0, 0.0, 1.0 - f),
    };
    let s = |v: f32| (60.0 + 195.0 * v) as u8;
    [s(r), s(g), s(b)]
}

impl Receiver for GlobalstarRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if !self.ready || iq.is_empty() {
            return;
        }
        self.feed(iq);
        for e in std::mem::take(&mut self.pending) {
            out.decodes.push(
                Decode::new(
                    ID,
                    format!(
                        "Ch {} ({:.2} MHz): {:.2} s of activity, peak SNR {:.1} dB, Doppler {:+.1} -> {:+.1} kHz",
                        e.chan + 1,
                        channel_hz(e.chan) / 1e6,
                        e.duration_sec,
                        e.peak_snr_db,
                        e.doppler_start_hz / 1e3,
                        e.doppler_end_hz / 1e3
                    ),
                )
                .field("channel", e.chan + 1)
                .field("centre_mhz", format!("{:.2}", channel_hz(e.chan) / 1e6))
                .field("start_s", format!("{:.2}", e.start_sec))
                .field("duration_s", format!("{:.3}", e.duration_sec))
                .field("peak_snr_db", format!("{:.1}", e.peak_snr_db))
                .field("doppler_start_hz", format!("{:.0}", e.doppler_start_hz))
                .field("doppler_end_hz", format!("{:.0}", e.doppler_end_hz)),
            );
        }
        if self.publish_due {
            self.publish_due = false;
            out.tables.push(self.channels_table());
            out.images.push(self.track_image());
        }
    }

    fn status(&self) -> RxStatus {
        RxStatus {
            locked: self.active_now > 0,
            level_db: self.level_db,
            snr_db: (self.active_now > 0).then_some(self.last_snr),
            text: if self.ready {
                self.summary()
            } else {
                format!("sample rate {:.0} Hz is below 3 MHz", self.fs)
            },
            decodes: self.events_done,
        }
    }

    fn reset(&mut self) {
        if self.ready {
            self.reset_state();
        }
    }

    fn params(&self) -> Vec<Param> {
        vec![Param::bool(
            "local_floor_cap",
            "Cap a busy channel's first floor over its neighbours'",
            self.local_cap,
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "local_floor_cap" => {
                onair_core::ParamKind::Bool.check(value)?;
                self.local_cap = value == "true";
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        // the input is centred on center + offset; a frequency outside the band (a file) leaves the default dial
        let f = center + offset;
        let dial = if f.is_finite() && (1.55e9..=1.70e9).contains(&f) {
            f
        } else {
            0.0
        };
        if dial == self.dial_hz {
            return;
        }
        self.dial_hz = dial;
        if self.ready {
            self.plan();
            self.reset_state();
        }
    }
}
