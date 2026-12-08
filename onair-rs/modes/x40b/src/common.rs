// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The frame every mode of this crate shares (port of `core/src/x40/x40_rx.cpp`, `x40_int.h`, `x40_dsp.h`, `x40_ask.h`):
//! a [`Decoder`] reads complex baseband and reports rows (events or decoded messages), counts and a headline with facts;
//! [`X40Rx`] turns that into the generic receiver output (decodes for decoders; tables and text for measurement modes).

use onair_core::{
    Complex32, Decode, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut, TextOut,
};
use std::collections::VecDeque;
use std::f64::consts::PI;

pub type C32 = Complex32;

/// Power in dB, floored at -140 dB.
pub fn to_db(p: f32) -> f32 {
    10.0 * p.max(1e-14).log10()
}

/// In-place radix-2 FFT of a power-of-two length (forward, unnormalised).
pub fn fftx(a: &mut [C32]) {
    let n = a.len();
    if n < 2 || !n.is_power_of_two() {
        return;
    }
    let mut j = 0usize;
    for i in 1..n {
        let mut bit = n >> 1;
        while j & bit != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j ^= bit;
        if i < j {
            a.swap(i, j);
        }
    }
    let mut len = 2;
    while len <= n {
        let ang = -2.0 * PI / len as f64;
        let wl = C32::new(ang.cos() as f32, ang.sin() as f32);
        let mut i = 0;
        while i < n {
            let mut w = C32::new(1.0, 0.0);
            for k in 0..len / 2 {
                let u = a[i + k];
                let v = a[i + k + len / 2] * w;
                a[i + k] = u + v;
                a[i + k + len / 2] = u - v;
                w *= wl;
            }
            i += len;
        }
        len <<= 1;
    }
}

/// Windowed-sinc (Blackman) low-pass with decimation by an integer factor, complex in and out.
#[derive(Clone, Default)]
pub struct Decimator {
    h: Vec<f32>,
    hist: Vec<C32>,
    d: usize,
    pos: usize,
    phase: usize,
    fs: f64,
}

impl Decimator {
    /// `cutoff`: the pass edge in Hz; the output rate is fs / d. False when fs / d < 2 * cutoff.
    pub fn configure(&mut self, fs: f64, d: usize, cutoff: f64) -> bool {
        self.d = d.max(1);
        self.fs = fs;
        if !(fs > 0.0) || fs / (self.d as f64) < 2.0 * cutoff * 0.999 {
            return false;
        }
        let half = fs / self.d as f64 * 0.5;
        let taps = ((4.0 * fs / (half - cutoff + 1.0).max(50.0)) as usize).max(31) | 1;
        let n = taps.min(2047) | 1;
        let fc = (cutoff + (half - cutoff) * 0.5) / fs;
        let mut h = vec![0f32; n];
        let mut s = 0.0f64;
        for (i, hv) in h.iter_mut().enumerate() {
            let m = i as f64 - (n - 1) as f64 / 2.0;
            let sinc = if m == 0.0 {
                2.0 * fc
            } else {
                (2.0 * PI * fc * m).sin() / (PI * m)
            };
            let w = 0.42 - 0.5 * (2.0 * PI * i as f64 / (n - 1) as f64).cos()
                + 0.08 * (4.0 * PI * i as f64 / (n - 1) as f64).cos();
            *hv = (sinc * w) as f32;
            s += *hv as f64;
        }
        for v in h.iter_mut() {
            *v /= s as f32;
        }
        // reversed so that the newest sample meets h[n-1] as in the C++ ring walk
        self.h = h;
        self.hist = vec![C32::new(0.0, 0.0); 2 * n];
        self.pos = 0;
        self.phase = 0;
        true
    }
    pub fn reset(&mut self) {
        self.hist.iter_mut().for_each(|v| *v = C32::new(0.0, 0.0));
        self.pos = 0;
        self.phase = 0;
    }
    pub fn out_rate(&self) -> f64 {
        self.fs / self.d.max(1) as f64
    }
    #[inline]
    pub fn push(&mut self, x: C32) -> Option<C32> {
        let l = self.h.len();
        if l == 0 {
            return None;
        }
        self.hist[self.pos] = x;
        self.hist[self.pos + l] = x;
        self.pos += 1;
        if self.pos == l {
            self.pos = 0;
        }
        self.phase += 1;
        if self.phase < self.d {
            return None;
        }
        self.phase = 0;
        let b = &self.hist[self.pos..self.pos + l];
        let (mut re, mut im) = (0f32, 0f32);
        for (v, h) in b.iter().zip(self.h.iter()) {
            re += v.re * h;
            im += v.im * h;
        }
        Some(C32::new(re, im))
    }
}

/// Is there a carrier? One narrow line holding a share of the channel power that noise alone cannot give
/// (one windowed FFT of 0.2 - 0.4 s; the line is the strongest 5 bins).
#[derive(Clone, Default)]
pub struct CarrierGate {
    n: usize,
    thr: f64,
    w: Vec<f32>,
    buf: Vec<C32>,
    present: bool,
    fraction: f32,
}

impl CarrierGate {
    pub fn configure(&mut self, rate: f64, min_fraction: f64) {
        self.n = 256;
        while (self.n * 2) as f64 <= rate * 0.4 && self.n < 32768 {
            self.n *= 2;
        }
        self.thr = min_fraction;
        let n = self.n;
        self.w = (0..n)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * (i as f64 + 0.5) / n as f64).cos()) as f32)
            .collect();
        self.reset();
    }
    pub fn reset(&mut self) {
        self.buf.clear();
        self.present = false;
        self.fraction = 0.0;
    }
    pub fn push(&mut self, a: C32) {
        if self.n == 0 {
            return;
        }
        self.buf.push(a);
        if self.buf.len() >= self.n {
            self.look();
        }
    }
    pub fn present(&self) -> bool {
        self.present
    }
    fn look(&mut self) {
        let n = self.n;
        let mut f: Vec<C32> = self.buf.iter().zip(&self.w).map(|(a, w)| a * w).collect();
        self.buf.clear();
        fftx(&mut f);
        let p: Vec<f64> = f.iter().map(|v| v.norm_sqr() as f64).collect();
        let tot: f64 = p.iter().sum();
        let mut best = 0f64;
        for k in 0..n {
            let mut q = 0.0;
            for d in -2i64..=2 {
                q += p[((k as i64 + d + n as i64) % n as i64) as usize];
            }
            best = best.max(q);
        }
        self.fraction = if tot > 0.0 { (best / tot) as f32 } else { 0.0 };
        self.present = self.fraction as f64 > self.thr;
    }
}

/// Welch power spectrum of a real signal; band(f0, f1) is the mean squared amplitude between f0 and f1.
#[derive(Clone, Default)]
pub struct RealWelch {
    rate: f64,
    norm: f64,
    n: usize,
    cnt: usize,
    w: Vec<f32>,
    acc: Vec<f64>,
    buf: Vec<C32>,
}

impl RealWelch {
    pub fn configure(&mut self, rate: f64, n: usize) {
        self.rate = rate;
        self.n = n.max(2);
        let n = self.n;
        self.w = (0..n)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * i as f64 / n as f64).cos()) as f32)
            .collect();
        let s2: f64 = self.w.iter().map(|w| (*w as f64) * (*w as f64)).sum();
        self.norm = 1.0 / (n as f64 * s2);
        self.acc = vec![0.0; n / 2 + 1];
        self.cnt = 0;
        self.buf = vec![C32::default(); n];
    }
    pub fn bins(&self) -> usize {
        self.n / 2 + 1
    }
    pub fn bin_hz(&self) -> f64 {
        self.rate / self.n as f64
    }
    pub fn clear(&mut self) {
        self.acc.iter_mut().for_each(|v| *v = 0.0);
        self.cnt = 0;
    }
    pub fn add(&mut self, x: &[f32]) {
        let n = self.n;
        if x.len() < n {
            return;
        }
        for i in 0..n {
            self.buf[i] = C32::new(x[i] * self.w[i], 0.0);
        }
        fftx(&mut self.buf);
        for k in 0..=n / 2 {
            let m = if k == 0 || k == n / 2 { 1.0 } else { 2.0 };
            self.acc[k] += self.buf[k].norm_sqr() as f64 * self.norm * m;
        }
        self.cnt += 1;
    }
    pub fn band(&self, f0: f64, f1: f64) -> f64 {
        if self.cnt == 0 {
            return 0.0;
        }
        let a = ((f0 / self.bin_hz()).floor().max(0.0)) as usize;
        let b = ((f1 / self.bin_hz()).ceil() as i64).min((self.n / 2) as i64);
        if b < a as i64 {
            return 0.0;
        }
        let s: f64 = self.acc[a..=b as usize].iter().sum();
        s / self.cnt as f64
    }
}

/// Envelope slicer for on-off keyed signals: a hysteresis comparator between decaying high and low trackers;
/// `push` returns Some((time of the change in seconds, level before)) at a change.
#[derive(Clone, Default)]
pub struct AskSlicer {
    rate: f64,
    track_sec: f64,
    hyst: f32,
    sigmas: f32,
    n: u64,
    cross_up: f64,
    cross_down: f64,
    y: f32,
    hi: f32,
    lo: f32,
    mean: f32,
    swing: f32,
    noise: f32,
    prev_e: f32,
    init: bool,
    state: i32,
}

impl AskSlicer {
    pub fn configure(&mut self, rate: f64, track_sec: f64, hyst: f64, min_sigmas: f64) {
        self.rate = rate;
        self.track_sec = track_sec;
        self.hyst = hyst as f32;
        self.sigmas = min_sigmas as f32;
        self.reset();
    }
    pub fn reset(&mut self) {
        self.cross_up = 0.0;
        self.cross_down = 0.0;
        self.n = 0;
        self.y = 0.0;
        self.hi = 0.0;
        self.lo = 0.0;
        self.mean = 0.0;
        self.swing = 0.0;
        self.noise = 0.0;
        self.prev_e = 0.0;
        self.init = false;
        self.state = 0;
    }
    pub fn carrier(&self) -> f32 {
        self.mean
    }
    pub fn seen(&self) -> bool {
        self.init
    }
    pub fn swing(&self) -> f32 {
        self.swing
    }
    pub fn push(&mut self, e: f32) -> Option<(f64, i32)> {
        self.n += 1;
        let t = self.n as f64 / self.rate;
        let y_prev = self.y;
        self.y += 0.5 * (e - self.y);
        self.mean += 0.0005 * (e - self.mean);
        if !self.init {
            self.init = true;
            self.hi = e;
            self.lo = e;
            self.y = e;
            self.mean = e;
            self.prev_e = e;
            return None;
        }
        if t < 0.02 {
            self.hi = self.y;
            self.lo = self.y;
            self.mean = self.y;
            self.prev_e = e;
            return None;
        }
        let d = 1.0 / (self.track_sec * self.rate) as f32;
        if self.y > self.hi {
            self.hi = self.y;
        } else {
            self.hi -= d * (self.hi - self.y);
        }
        if self.y < self.lo {
            self.lo = self.y;
        } else {
            self.lo += d * (self.y - self.lo);
        }
        let span = self.hi - self.lo;
        let mid = 0.5 * (self.hi + self.lo);
        let dd = e - self.prev_e;
        self.prev_e = e;
        if dd.abs() < 0.25 * span + 1e-9 {
            self.noise += 0.001 * (dd * dd - self.noise);
        }
        let sigma = (self.noise.max(1e-20) * 0.5).sqrt();
        if span < self.sigmas * sigma + 1e-6 * self.mean.max(1e-6) {
            self.state = 0;
            return None;
        }
        let mut ns = self.state;
        if self.y > mid + self.hyst * span {
            ns = 1;
        } else if self.y < mid - self.hyst * span {
            ns = 0;
        }
        if (y_prev >= mid) != (self.y >= mid) {
            let dy = self.y - y_prev;
            let tc = if dy.abs() > 1e-12 {
                t - (1.0 - ((mid - y_prev) / dy) as f64) / self.rate
            } else {
                t
            };
            if self.y >= mid {
                self.cross_up = tc;
            } else {
                self.cross_down = tc;
            }
        }
        if ns != self.state {
            let mut tc = if ns != 0 {
                self.cross_up
            } else {
                self.cross_down
            };
            if tc <= 0.0 || t - tc > 6.0 / self.rate {
                tc = t;
            }
            let before = self.state;
            self.state = ns;
            self.swing = 0.99 * self.swing + 0.01 * span;
            return Some((tc, before));
        }
        None
    }
}

/// One row a decoder reports: an event of a measurement or a decoded message.
#[derive(Clone, Debug, Default)]
pub struct Row {
    pub time: f64,
    pub kind: String,
    pub id: String,
    pub text: String,
    pub level_db: f32,
    /// Extra structured fields for the decode.
    pub fields: Vec<(String, String)>,
}

/// What a decoder reports to its receiver (the C++ `Sink`).
#[derive(Default)]
pub struct Sink {
    /// Stream time in seconds at the start of the block being fed.
    pub now: f64,
    pub rows: Vec<Row>,
    pub ok: u64,
    pub bad: u64,
    pub snr: f32,
    pub cfo: f64,
    pub good_seen: bool,
    pub energy_seen: bool,
}

impl Sink {
    pub fn row(
        &mut self,
        kind: &str,
        id: impl Into<String>,
        text: impl Into<String>,
        level_db: f32,
    ) {
        self.row_with(kind, id, text, level_db, Vec::new());
    }
    pub fn row_with(
        &mut self,
        kind: &str,
        id: impl Into<String>,
        text: impl Into<String>,
        level_db: f32,
        fields: Vec<(String, String)>,
    ) {
        if self.rows.len() >= 1000 {
            return;
        }
        self.rows.push(Row {
            time: self.now,
            kind: kind.to_owned(),
            id: id.into(),
            text: text.into(),
            level_db: if level_db.is_finite() {
                level_db
            } else {
                -99.0
            },
            fields,
        });
    }
    pub fn good(&mut self, snr: f32, cfo: f64) {
        self.ok += 1;
        self.snr = snr;
        self.cfo = cfo;
        self.good_seen = true;
        self.energy_seen = true;
    }
    pub fn bad(&mut self) {
        self.bad += 1;
        self.energy_seen = true;
    }
    pub fn energy(&mut self) {
        self.energy_seen = true;
    }
}

/// A curve of a measurement (shown as a table of points).
#[derive(Clone, Debug, Default)]
pub struct Plot {
    pub title: String,
    pub x: String,
    pub y: String,
    pub pts: Vec<(f64, f64)>,
}

/// The headline and facts of a decoder (the C++ `X40Telemetry` part a decoder fills).
#[derive(Clone, Debug, Default)]
pub struct Tel {
    pub headline: String,
    pub facts: Vec<(String, String)>,
    pub plots: Vec<Plot>,
    /// Pictures (a constellation, ...), sent with the readings.
    pub images: Vec<onair_core::ImageOut>,
}

impl Tel {
    pub fn fact(&mut self, k: &str, v: impl Into<String>) {
        self.facts.push((k.to_owned(), v.into()));
    }
}

/// A decoder of one mode.
pub trait Decoder: Send {
    /// Set the input rate; false when the decoder cannot work at it.
    fn configure(&mut self, fs: f64) -> bool;
    fn reset(&mut self);
    fn feed(&mut self, x: &[C32], out: &mut Sink);
    fn fill(&self, t: &mut Tel);
    fn params(&self) -> Vec<Param> {
        Vec::new()
    }
    fn set_param(&mut self, key: &str, _value: &str) -> Result<()> {
        Err(onair_core::Error::Unsupported(format!(
            "no setting \"{key}\""
        )))
    }
    fn set_center_hz(&mut self, _hz: f64) {}
    /// Audio made by the decoder since the last call (48 kHz).
    fn take_audio(&mut self) -> Option<onair_core::AudioBlock> {
        None
    }
}

/// How a mode reports its rows.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Kind {
    /// Each row is a decoded message: a `Decode`.
    Decoder,
    /// Each row is an event of a measurement: the event table and the text log.
    Measure,
}

const REPORT_SEC: f64 = 0.25;
const DECODING_SEC: f64 = 8.0;
const ENERGY_SEC: f64 = 2.0;
const MAX_EVENTS: usize = 200;
/// Samples per call of the decoder, so a huge block does not make a huge scratch buffer.
const CHUNK: usize = 1 << 16;

/// The receiver of every mode of this crate: feeds the decoder and turns its reports into the generic output.
pub struct X40Rx {
    id: ModeId,
    kind: Kind,
    dec: Box<dyn Decoder>,
    fs: f64,
    ready: bool,
    sink: Sink,
    n_in: u64,
    next_report: f64,
    last_good: f64,
    last_energy: f64,
    level_db: f32,
    decodes: u64,
    events: VecDeque<Row>,
    events_changed: bool,
    headline: String,
    scratch: Vec<C32>,
}

impl X40Rx {
    pub fn new(id: ModeId, kind: Kind, fs: f64, mut dec: Box<dyn Decoder>) -> Self {
        let ready = dec.configure(fs);
        X40Rx {
            id,
            kind,
            dec,
            fs,
            ready,
            sink: Sink::default(),
            n_in: 0,
            next_report: 0.0,
            last_good: -1e9,
            last_energy: -1e9,
            level_db: -120.0,
            decodes: 0,
            events: VecDeque::new(),
            events_changed: false,
            headline: String::new(),
            scratch: Vec::new(),
        }
    }

    fn now(&self) -> f64 {
        self.n_in as f64 / self.fs
    }

    fn publish(&mut self, out: &mut RxOutput) {
        let mut t = Tel::default();
        self.dec.fill(&mut t);
        self.headline = t.headline.clone();
        let mut rows = vec![vec!["status".to_owned(), t.headline.clone()]];
        rows.extend(t.facts.iter().map(|(k, v)| vec![k.clone(), v.clone()]));
        out.tables.push(TableOut {
            key: format!("{}-facts", self.id.0),
            title: "Readings".to_owned(),
            columns: vec!["what".to_owned(), "value".to_owned()],
            rows,
        });
        for (i, p) in t.plots.iter().enumerate() {
            out.tables.push(TableOut {
                key: format!("{}-plot{}", self.id.0, i),
                title: p.title.clone(),
                columns: vec![p.x.clone(), p.y.clone()],
                rows: p
                    .pts
                    .iter()
                    .map(|(x, y)| vec![format!("{x:.3}"), format!("{y:.3}")])
                    .collect(),
            });
        }
        for mut im in t.images {
            im.key = format!("{}-{}", self.id.0, im.key);
            out.images.push(im);
        }
        if self.events_changed {
            self.events_changed = false;
            out.tables.push(TableOut {
                key: format!("{}-events", self.id.0),
                title: "Events".to_owned(),
                columns: ["time s", "kind", "id", "text", "level dB"]
                    .iter()
                    .map(|s| (*s).to_owned())
                    .collect(),
                rows: self
                    .events
                    .iter()
                    .map(|r| {
                        vec![
                            format!("{:.2}", r.time),
                            r.kind.clone(),
                            r.id.clone(),
                            r.text.clone(),
                            format!("{:.1}", r.level_db),
                        ]
                    })
                    .collect(),
            });
        }
    }

    fn feed_chunk(&mut self, x: &[C32], out: &mut RxOutput) {
        self.scratch.clear();
        let mut e = 0f32;
        let mut ne = 0usize;
        for (i, v) in x.iter().enumerate() {
            let v = if v.re.is_finite() && v.im.is_finite() {
                C32::new(v.re.clamp(-1e6, 1e6), v.im.clamp(-1e6, 1e6))
            } else {
                C32::new(0.0, 0.0)
            };
            if i % 16 == 0 {
                e += v.norm_sqr();
                ne += 1;
            }
            self.scratch.push(v);
        }
        self.level_db = to_db(e / ne.max(1) as f32);
        self.sink.now = self.now();
        self.sink.good_seen = false;
        self.sink.energy_seen = false;
        let buf = std::mem::take(&mut self.scratch);
        self.dec.feed(&buf, &mut self.sink);
        self.scratch = buf;
        self.n_in += x.len() as u64;
        let now = self.now();
        if self.sink.good_seen {
            self.last_good = now;
            self.last_energy = now;
        }
        if self.sink.energy_seen {
            self.last_energy = now;
        }
        for r in self.sink.rows.drain(..) {
            match self.kind {
                Kind::Decoder => {
                    let summary = if r.id.is_empty() {
                        format!("{}: {}", r.kind, r.text)
                    } else {
                        format!("{} {}: {}", r.kind, r.id, r.text)
                    };
                    let mut d = Decode::new(self.id, summary)
                        .field("kind", &r.kind)
                        .field("id", &r.id)
                        .field("text", &r.text)
                        .field("level_db", format!("{:.1}", r.level_db))
                        .field("time_s", format!("{:.3}", r.time));
                    for (k, v) in &r.fields {
                        d = d.field(k.clone(), v);
                    }
                    out.decodes.push(d);
                    self.decodes += 1;
                }
                Kind::Measure => {
                    out.text.push(TextOut {
                        channel: "events".to_owned(),
                        text: format!("{:8.2} s  {} {}: {}\n", r.time, r.kind, r.id, r.text),
                    });
                    self.decodes += 1;
                }
            }
            self.events.push_front(r);
            if self.events.len() > MAX_EVENTS {
                self.events.pop_back();
            }
            self.events_changed = true;
        }
        if let Some(a) = self.dec.take_audio() {
            out.audio = Some(a);
        }
        if now >= self.next_report {
            self.next_report = now + REPORT_SEC;
            self.publish(out);
        }
    }
}

impl Receiver for X40Rx {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn process(&mut self, iq: &[C32], out: &mut RxOutput) {
        if !self.ready || iq.is_empty() {
            return;
        }
        for c in iq.chunks(CHUNK) {
            self.feed_chunk(c, out);
        }
    }
    fn status(&self) -> RxStatus {
        let now = self.now();
        RxStatus {
            locked: now - self.last_good < DECODING_SEC,
            level_db: self.level_db,
            snr_db: if self.sink.ok > 0 {
                Some(self.sink.snr)
            } else {
                None
            },
            text: if self.headline.is_empty() {
                if now - self.last_energy < ENERGY_SEC {
                    "signal".to_owned()
                } else {
                    "no signal".to_owned()
                }
            } else {
                self.headline.clone()
            },
            decodes: self.decodes,
        }
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.sink = Sink::default();
        self.last_good = -1e9;
        self.last_energy = -1e9;
    }
    fn params(&self) -> Vec<Param> {
        self.dec.params()
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        self.dec.set_param(key, value)
    }
    fn set_tuning(&mut self, center: f64, offset: f64) {
        self.dec.set_center_hz(center + offset);
    }
}

/// Deterministic random numbers for the test signals (xorshift64*).
#[derive(Clone)]
pub struct Rng(u64, Option<f64>);

impl Rng {
    pub fn new(seed: u64) -> Self {
        Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1, None)
    }
    pub fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    /// Uniform in [0, 1).
    pub fn uniform(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }
    pub fn bit(&mut self) -> u8 {
        (self.next_u64() >> 63) as u8
    }
    /// Standard normal.
    pub fn gauss(&mut self) -> f64 {
        if let Some(v) = self.1.take() {
            return v;
        }
        let u1 = self.uniform().max(1e-300);
        let u2 = self.uniform();
        let r = (-2.0 * u1.ln()).sqrt();
        let (s, c) = (2.0 * PI * u2).sin_cos();
        self.1 = Some(r * s);
        r * c
    }
    /// Complex Gaussian noise of the given sigma per quadrature.
    pub fn cnoise(&mut self, sigma: f64) -> C32 {
        C32::new((sigma * self.gauss()) as f32, (sigma * self.gauss()) as f32)
    }
}

/// A generator that plays a precomputed loop of samples (with fresh noise each pass).
pub struct LoopGen {
    pub id: ModeId,
    pub buf: Vec<C32>,
    pub pos: usize,
    pub noise: f64,
    pub rng: Rng,
}

impl LoopGen {
    pub fn new(id: ModeId, buf: Vec<C32>, noise_sigma: f64, seed: u64) -> Self {
        LoopGen {
            id,
            buf,
            pos: 0,
            noise: noise_sigma,
            rng: Rng::new(seed),
        }
    }
}

impl onair_core::Generator for LoopGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [C32]) {
        if self.buf.is_empty() {
            out.iter_mut().for_each(|v| *v = C32::default());
            return;
        }
        for v in out.iter_mut() {
            let mut s = self.buf[self.pos];
            if self.noise > 0.0 {
                s += self.rng.cnoise(self.noise);
            }
            *v = s;
            self.pos += 1;
            if self.pos >= self.buf.len() {
                self.pos = 0;
            }
        }
    }
}

/// A generator built from a sample function of time (stateful closure).
pub struct FnGen<F: FnMut() -> C32 + Send> {
    pub id: ModeId,
    pub f: F,
}

impl<F: FnMut() -> C32 + Send> onair_core::Generator for FnGen<F> {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [C32]) {
        for v in out.iter_mut() {
            *v = (self.f)();
        }
    }
}

/// Phase-continuous FM modulator: integrate a frequency (Hz) per sample.
#[derive(Clone, Default)]
pub struct FmMod {
    pub ph: f64,
}

impl FmMod {
    pub fn step(&mut self, hz: f64, fs: f64) -> C32 {
        self.ph += 2.0 * PI * hz / fs;
        if self.ph > PI {
            self.ph -= 2.0 * PI;
        } else if self.ph < -PI {
            self.ph += 2.0 * PI;
        }
        C32::new(self.ph.cos() as f32, self.ph.sin() as f32)
    }
}

#[cfg(test)]
pub mod testutil {
    use super::*;
    use onair_core::Generator;

    /// Run a receiver over samples in blocks of `block`; returns all outputs merged.
    pub fn run(rx: &mut dyn Receiver, x: &[C32], block: usize) -> RxOutput {
        let mut all = RxOutput::default();
        let mut out = RxOutput::default();
        for c in x.chunks(block.max(1)) {
            out.clear();
            rx.process(c, &mut out);
            all.decodes.append(&mut out.decodes);
            all.text.append(&mut out.text);
            all.tables.append(&mut out.tables);
            all.images.append(&mut out.images);
        }
        all
    }

    /// The last table with this key suffix.
    pub fn last_table<'a>(o: &'a RxOutput, suffix: &str) -> Option<&'a TableOut> {
        o.tables.iter().rev().find(|t| t.key.ends_with(suffix))
    }

    /// The value of a fact in the last facts table.
    pub fn fact(o: &RxOutput, k: &str) -> String {
        last_table(o, "-facts")
            .and_then(|t| t.rows.iter().find(|r| r[0] == k).map(|r| r[1].clone()))
            .unwrap_or_default()
    }

    /// The number at the start of a fact (or -999).
    pub fn fact_num(o: &RxOutput, k: &str) -> f64 {
        let s = fact(o, k);
        let t: String = s
            .trim_start()
            .chars()
            .take_while(|c| c.is_ascii_digit() || *c == '.' || *c == '-' || *c == '+')
            .collect();
        t.parse().unwrap_or(-999.0)
    }

    /// The event lines without their time stamps (the time is that of the block the event was found in).
    pub fn events(o: &RxOutput) -> Vec<String> {
        o.text
            .iter()
            .map(|t| {
                t.text
                    .split_once(" s  ")
                    .map(|x| x.1)
                    .unwrap_or(&t.text)
                    .to_owned()
            })
            .collect()
    }

    pub fn status_text(o: &RxOutput) -> String {
        fact(o, "status")
    }

    /// Add complex noise of sigma per quadrature.
    pub fn add_noise(x: &mut [C32], sigma: f64, seed: u64) {
        let mut r = Rng::new(seed);
        for v in x.iter_mut() {
            *v += r.cnoise(sigma);
        }
    }

    /// Random, NaN, empty and huge input must not panic.
    pub fn robustness(mut rx: Box<dyn Receiver>, fs: f64) {
        let mut out = RxOutput::default();
        rx.process(&[], &mut out);
        let mut r = Rng::new(7);
        let n = (fs * 0.3) as usize;
        let x: Vec<C32> = (0..n).map(|_| r.cnoise(1.0)).collect();
        rx.process(&x, &mut out);
        let nan = vec![C32::new(f32::NAN, f32::INFINITY); 5000];
        rx.process(&nan, &mut out);
        let big = vec![C32::new(1e30, -1e30); 5000];
        rx.process(&big, &mut out);
        rx.process(&x, &mut out);
        let _ = rx.status();
        rx.reset();
        rx.process(&x[..1000.min(x.len())], &mut out);
    }

    /// Samples from a generator.
    pub fn gen_samples(g: &mut dyn Generator, n: usize) -> Vec<C32> {
        let mut v = vec![C32::default(); n];
        g.generate(&mut v);
        v
    }
}
