// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The frame every mode of this crate shares (port of `core/src/x40/x40_rx.cpp`, `x40_int.h`, `x40_dsp.h`; copied from the x40a crate):
//! a [`Decoder`] reads complex baseband and reports rows (events or decoded messages), counts and a headline with facts;
//! [`X40Rx`] turns that into the generic receiver output (decodes for decoders; tables and text for measurement modes).

use onair_core::{
    Complex32, Decode, ImageOut, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
    TextOut,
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

/// Hann window (periodic) of n points.
pub fn hann(n: usize) -> Vec<f32> {
    (0..n)
        .map(|i| (0.5 - 0.5 * (2.0 * PI * i as f64 / n as f64).cos()) as f32)
        .collect()
}

/// 4-term Blackman-Harris window (periodic) of n points.
pub fn blackman_harris(n: usize) -> Vec<f32> {
    (0..n)
        .map(|i| {
            let a = 2.0 * PI * i as f64 / n as f64;
            (0.35875 - 0.48829 * a.cos() + 0.14128 * (2.0 * a).cos() - 0.01168 * (3.0 * a).cos())
                as f32
        })
        .collect()
}

/// The element at rank `k` (0-based, clamped) of the values; reorders the slice. 0 for an empty slice.
pub fn rank_f64(v: &mut [f64], k: usize) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    let k = k.min(v.len() - 1);
    *v.select_nth_unstable_by(k, |a, b| a.total_cmp(b)).1
}

/// The element at rank `k` (0-based, clamped) of the values; reorders the slice. 0 for an empty slice.
pub fn rank_f32(v: &mut [f32], k: usize) -> f32 {
    if v.is_empty() {
        return 0.0;
    }
    let k = k.min(v.len() - 1);
    *v.select_nth_unstable_by(k, |a, b| a.total_cmp(b)).1
}

/// The upper median (element n / 2) of a copy of the values.
pub fn median_f64(v: &[f64]) -> f64 {
    let mut c = v.to_vec();
    let k = c.len() / 2;
    rank_f64(&mut c, k)
}

/// The upper median (element n / 2) of a copy of the values.
pub fn median_f32(v: &[f32]) -> f32 {
    let mut c = v.to_vec();
    let k = c.len() / 2;
    rank_f32(&mut c, k)
}

/// The fractional offset (-0.5 .. 0.5) of a peak from the log-parabola through three powers.
pub fn parabola(pa: f64, pb: f64, pc: f64) -> f64 {
    let (la, lb, lc) = ((pa + 1e-30).ln(), (pb + 1e-30).ln(), (pc + 1e-30).ln());
    let den = la - 2.0 * lb + lc;
    if den < -1e-12 {
        (0.5 * (la - lc) / den).clamp(-1.0, 1.0)
    } else {
        0.0
    }
}

/// Wrap a phase into (-pi, pi].
pub fn wrap_pi(mut d: f64) -> f64 {
    if !d.is_finite() {
        return 0.0;
    }
    d %= 2.0 * PI;
    if d > PI {
        d -= 2.0 * PI;
    } else if d <= -PI {
        d += 2.0 * PI;
    }
    d
}

/// A frequency as an offset from the centre: absolute in MHz when the tuned frequency is known, else in kHz.
pub fn freq_str(centre: f64, hz: f64, mhz_decimals: usize, khz_decimals: usize) -> String {
    if centre > 0.0 {
        format!("{:.*} MHz", mhz_decimals, (centre + hz) / 1e6)
    } else {
        format!("{:+.*} kHz", khz_decimals, hz / 1000.0)
    }
}

/// FM discriminator: the instantaneous frequency in Hz from the phase step between two samples.
#[inline]
pub fn fm_hz(a: C32, prev: C32, rate: f64) -> f64 {
    let d = a * prev.conj();
    (d.im as f64).atan2(d.re as f64) * rate / (2.0 * PI)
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
    /// A row with the frequency it is at (an offset from the centre, Hz).
    pub fn row_at(
        &mut self,
        kind: &str,
        id: impl Into<String>,
        text: impl Into<String>,
        level_db: f32,
        offset_hz: f64,
    ) {
        self.row_with(
            kind,
            id,
            text,
            level_db,
            vec![("offset_hz".to_owned(), format!("{offset_hz:.1}"))],
        );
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

/// A graph of a measurement: one or more curves, shown as a table of points and as a picture.
#[derive(Clone, Debug, Default)]
pub struct Plot {
    pub title: String,
    pub x: String,
    pub y: String,
    /// (name, points); a single curve may have an empty name.
    pub series: Vec<(String, Vec<(f64, f64)>)>,
}

impl Plot {
    pub fn new(title: &str, x: &str, y: &str) -> Self {
        Plot {
            title: title.to_owned(),
            x: x.to_owned(),
            y: y.to_owned(),
            series: Vec::new(),
        }
    }
    pub fn add(&mut self, name: impl Into<String>, pts: Vec<(f64, f64)>) {
        self.series.push((name.into(), pts));
    }
}

const PLOT_COLOURS: [[u8; 3]; 8] = [
    [90, 170, 250],
    [250, 160, 70],
    [120, 210, 120],
    [235, 95, 95],
    [190, 140, 240],
    [90, 210, 210],
    [230, 220, 90],
    [200, 200, 200],
];

/// Draw a plot as a small line chart (dark background, a frame, the curves auto-scaled).
pub fn render_plot(key: String, p: &Plot) -> Option<ImageOut> {
    const W: usize = 480;
    const H: usize = 220;
    const M: usize = 8;
    let pts = p
        .series
        .iter()
        .flat_map(|s| s.1.iter())
        .filter(|q| q.0.is_finite() && q.1.is_finite());
    let (mut x0, mut x1, mut y0, mut y1) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
    let mut n = 0;
    for &(x, y) in pts {
        x0 = x0.min(x);
        x1 = x1.max(x);
        y0 = y0.min(y);
        y1 = y1.max(y);
        n += 1;
    }
    if n < 2 {
        return None;
    }
    if x1 - x0 < 1e-12 {
        x1 = x0 + 1.0;
    }
    if y1 - y0 < 1e-9 {
        y0 -= 0.5;
        y1 += 0.5;
    }
    let pad = 0.05 * (y1 - y0);
    y0 -= pad;
    y1 += pad;
    let mut rgba = vec![0u8; W * H * 4];
    for px in rgba.chunks_mut(4) {
        px.copy_from_slice(&[18, 20, 24, 255]);
    }
    let mut put = |x: i64, y: i64, c: [u8; 3]| {
        if x >= 0 && y >= 0 && (x as usize) < W && (y as usize) < H {
            let i = (y as usize * W + x as usize) * 4;
            rgba[i..i + 3].copy_from_slice(&c);
        }
    };
    for x in M..W - M {
        put(x as i64, M as i64, [70, 70, 80]);
        put(x as i64, (H - M) as i64, [70, 70, 80]);
    }
    for y in M..H - M {
        put(M as i64, y as i64, [70, 70, 80]);
        put((W - M) as i64, y as i64, [70, 70, 80]);
    }
    let sx = |x: f64| M as f64 + (x - x0) / (x1 - x0) * (W - 2 * M) as f64;
    let sy = |y: f64| (H - M) as f64 - (y - y0) / (y1 - y0) * (H - 2 * M) as f64;
    for (si, (_, s)) in p.series.iter().enumerate() {
        let c = PLOT_COLOURS[si % PLOT_COLOURS.len()];
        let mut prev: Option<(i64, i64)> = None;
        for &(x, y) in s.iter() {
            if !(x.is_finite() && y.is_finite()) {
                prev = None;
                continue;
            }
            let q = (sx(x).round() as i64, sy(y).round() as i64);
            if let Some(a) = prev {
                // Bresenham
                let (mut xa, mut ya) = a;
                let (dx, dy) = ((q.0 - xa).abs(), -(q.1 - ya).abs());
                let (stx, sty) = (if xa < q.0 { 1 } else { -1 }, if ya < q.1 { 1 } else { -1 });
                let mut err = dx + dy;
                let mut guard = 0;
                loop {
                    put(xa, ya, c);
                    if (xa == q.0 && ya == q.1) || guard > 4 * (W + H) {
                        break;
                    }
                    guard += 1;
                    let e2 = 2 * err;
                    if e2 >= dy {
                        err += dy;
                        xa += stx;
                    }
                    if e2 <= dx {
                        err += dx;
                        ya += sty;
                    }
                }
            } else {
                put(q.0, q.1, c);
            }
            prev = Some(q);
        }
    }
    Some(ImageOut {
        key,
        title: format!(
            "{} ({}: {:.4} to {:.4}; {}: {:.4} to {:.4})",
            p.title,
            p.x,
            x0,
            x1,
            p.y,
            y0 + pad,
            y1 - pad
        ),
        width: W as u32,
        height: H as u32,
        rgba,
        partial: false,
    })
}

/// The headline and facts of a decoder (the C++ `X40Telemetry` part a decoder fills).
#[derive(Clone, Debug, Default)]
pub struct Tel {
    pub headline: String,
    pub facts: Vec<(String, String)>,
    pub plots: Vec<Plot>,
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
    reports: u64,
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
            reports: 0,
        }
    }

    fn now(&self) -> f64 {
        self.n_in as f64 / self.fs
    }

    fn publish(&mut self, out: &mut RxOutput) {
        self.reports += 1;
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
            let key = format!("{}-plot{}", self.id.0, i);
            let mut rows = Vec::new();
            for (name, pts) in &p.series {
                for (x, y) in pts {
                    rows.push(vec![name.clone(), format!("{x:.3}"), format!("{y:.3}")]);
                }
            }
            out.tables.push(TableOut {
                key: key.clone(),
                title: p.title.clone(),
                columns: vec!["curve".to_owned(), p.x.clone(), p.y.clone()],
                rows,
            });
            if self.reports.is_multiple_of(4)
                && let Some(img) = render_plot(key, p)
            {
                out.images.push(img);
            }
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

/// Noise shaped to a band of `bw` Hz at `offset` Hz with power `power` (flat in the band, steep edges): a stand-in for a
/// digital signal (OFDM, a wide data carrier) in the test signals. Made in the frequency domain, blocks of 8192 with half
/// overlap and power-complementary sine windows, so the edges are sharp to a few bins of fs / 8192.
pub struct BandNoise {
    mask: Vec<bool>,
    gain: f32,
    rng: Rng,
    cur: Vec<C32>,
    prev: Vec<C32>,
    win: Vec<f32>,
    pos: usize,
}

impl BandNoise {
    const M: usize = 8192;
    pub fn new(fs: f64, bw: f64, offset: f64, power: f64, seed: u64) -> Self {
        let m = Self::M;
        let mask: Vec<bool> = (0..m)
            .map(|k| {
                let f = if k < m / 2 {
                    k as f64
                } else {
                    k as f64 - m as f64
                } * fs
                    / m as f64;
                (f - offset).abs() <= bw / 2.0
            })
            .collect();
        let nb = mask.iter().filter(|&&b| b).count().max(1);
        BandNoise {
            mask,
            // the unnormalised transform of nb unit-variance bins has variance nb per sample
            gain: (power / nb as f64).sqrt() as f32,
            rng: Rng::new(seed),
            cur: vec![C32::default(); m],
            prev: vec![C32::default(); m],
            win: (0..m)
                .map(|n| (PI * (n as f64 + 0.5) / m as f64).sin() as f32)
                .collect(),
            pos: m / 2,
        }
    }
    fn block(&mut self) {
        let m = Self::M;
        std::mem::swap(&mut self.cur, &mut self.prev);
        for k in 0..m {
            self.cur[k] = if self.mask[k] {
                self.rng.cnoise(0.5f64.sqrt())
            } else {
                C32::default()
            };
        }
        fftx(&mut self.cur);
        let g = self.gain;
        for (v, w) in self.cur.iter_mut().zip(&self.win) {
            // conjugated: the forward transform puts bin k at -k
            *v = v.conj() * (g * w);
        }
        self.pos = 0;
    }
    pub fn sample(&mut self) -> C32 {
        if self.pos >= Self::M / 2 {
            self.block();
        }
        let v = self.cur[self.pos] + self.prev[self.pos + Self::M / 2];
        self.pos += 1;
        v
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
            for img in out.images.drain(..) {
                all.images.retain(|i| i.key != img.key);
                all.images.push(img);
            }
        }
        all
    }

    /// Run a receiver over `n` samples of a generator, made in pieces of 65536 and fed in blocks of `block`.
    pub fn run_gen(
        rx: &mut dyn Receiver,
        g: &mut dyn Generator,
        n: usize,
        block: usize,
    ) -> RxOutput {
        let mut all = RxOutput::default();
        let mut buf = vec![C32::default(); 65536];
        let mut done = 0;
        while done < n {
            let m = (n - done).min(buf.len());
            g.generate(&mut buf[..m]);
            let o = run(rx, &buf[..m], block);
            all.decodes.extend(o.decodes);
            all.text.extend(o.text);
            all.tables.extend(o.tables);
            for img in o.images {
                all.images.retain(|i| i.key != img.key);
                all.images.push(img);
            }
            done += m;
        }
        // keep only the newest table per key (a long run makes thousands)
        let mut seen = std::collections::HashSet::new();
        let mut keep = Vec::new();
        for t in all.tables.into_iter().rev() {
            if seen.insert(t.key.clone()) {
                keep.push(t);
            }
        }
        keep.reverse();
        all.tables = keep;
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
