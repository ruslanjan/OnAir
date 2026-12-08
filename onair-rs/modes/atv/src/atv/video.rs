// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Analog TV picture decoder (port of `atv_video_sync.cpp`,
//! `atv_video_colour.cpp`, `atv_video_picture.cpp`, simplified): detected
//! video in, pictures out.
//!
//!   sync slicer (levels from the signal) -> line phase-locked loop -> field
//!   sync (broad pulses) -> line numbers -> clamp and gain from the sync and
//!   the back porch -> chroma by product demodulation against a burst-locked
//!   oscillator (PAL with the delay-line average, NTSC) or by FM
//!   demodulation (SECAM) -> luminance as the rest -> RGB rows -> pictures.
//!
//! The input is any real video signal at `fs` whose level rises with the
//! brightness (sync lowest). The decoder also reads teletext, WSS and line 21
//! captions in the blanking lines.

use super::std::*;
use super::vbi;
use crate::util::{Iir1, SampleStore, design_complex, q8};
use onair_core::Complex32;
use onair_mode_tvcore::captions::CaptionDecoder;
use onair_mode_tvcore::teletext::TeletextDecoder;
use std::f64::consts::PI;

/// Colour decoding wanted.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ColourMode {
    Auto,
    Pal,
    Ntsc,
    Secam,
    Mono,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Mode {
    Search,
    Track,
}

/// Centred running mean over a (fractional) length `t` samples, twice: nulls
/// at every multiple of `fs / t`, so with `t` one subcarrier period it removes
/// both the luminance (moved to the subcarrier) and the double-frequency image
/// of a product demodulator. No delay.
fn mean2(x: &[(f32, f32)], t: f64, out: &mut Vec<(f32, f32)>) {
    let mut a: Vec<(f32, f32)> = x.to_vec();
    let mut s: Vec<(f64, f64)> = Vec::with_capacity(x.len() + 1);
    let t = t.max(1.0);
    for _ in 0..2 {
        s.clear();
        s.push((0.0, 0.0));
        let (mut r, mut i) = (0f64, 0f64);
        for v in &a {
            r += v.0 as f64;
            i += v.1 as f64;
            s.push((r, i));
        }
        let n = a.len();
        // cumulative sum at a fractional index (clamped at the ends)
        let at = |p: f64| -> (f64, f64) {
            let p = p.clamp(0.0, n as f64);
            let k = (p.floor() as usize).min(n.saturating_sub(1));
            let f = p - k as f64;
            let (a0, a1) = (s[k], s[(k + 1).min(n)]);
            (a0.0 + (a1.0 - a0.0) * f, a0.1 + (a1.1 - a0.1) * f)
        };
        for (k, v) in a.iter_mut().enumerate() {
            let c = k as f64 + 0.5;
            let (lo, hi) = ((c - t / 2.0).max(0.0), (c + t / 2.0).min(n as f64));
            let (p, q) = (at(lo), at(hi));
            let w = (hi - lo).max(1e-9);
            *v = (((q.0 - p.0) / w) as f32, ((q.1 - p.1) / w) as f32);
        }
    }
    *out = a;
}

/// What the decoder has found, for the status and the tables.
#[derive(Clone, Debug, Default)]
pub struct VideoInfo {
    pub line_locked: bool,
    pub field_locked: bool,
    pub lines: u32,
    pub line_hz: f64,
    pub colour: String,
    pub colour_on: bool,
    pub burst_level: f32,
    pub snr_db: f32,
    pub sync_quality: f32,
    pub fields: u64,
    pub frames: u64,
    pub wss: Option<u8>,
    pub ttx_packets: u64,
    pub positive: bool,
}

/// What the decoder gives the receiver.
#[derive(Default, Debug)]
pub struct VideoEvents {
    /// Complete pictures (RGBA, width, height).
    pub frames: Vec<(Vec<u8>, usize, usize)>,
    pub wss: Option<u8>,
    pub caption_pairs: Vec<(u8, u8)>,
}

pub struct VideoDecoder {
    fs: f64,
    store: SampleStore,
    /// The video smoothed over about 0.35 us (trailing), for the sync slicer.
    slow: SampleStore,
    ring: Vec<f32>,
    ring_pos: usize,
    ring_sum: f64,
    mode: Mode,
    /// Absolute position of 0H of the next line to decode.
    pos: f64,
    period: f64,
    scan_from: i64,
    pub polarity: f32,
    allow_flip: bool,
    fails: u32,
    // levels (input units after the polarity)
    tip: f32,
    blank: f32,
    thr: f32,
    levels_ok: bool,
    fm: bool,
    // line numbering
    lines: u32,
    line_no: Option<u32>,
    prev_broad: bool,
    vmismatch: u32,
    lines_since_vsync: u32,
    misses: u32,
    no_field: u32,
    sync_ok_win: u32,
    sync_win: u32,
    sync_quality: f32,
    // format
    pub sys_hint: Sys,
    pub colour_mode: ColourMode,
    fmt: Format,
    trial: usize,
    trial_lines: u32,
    trial_fails: u32,
    ntsc443: bool,
    burst_lock: f32,
    secam_alt: f32,
    sec_prev_r: Option<(u32, bool)>,
    // colour (PAL / NTSC)
    floc: f64,
    /// Oscillator phase at sample `phi_at`.
    phi: f64,
    phi_at: i64,
    zb_prev: (f32, f32),
    burst_amp: f32,
    palness: f32,
    sw: f32,
    sw_vote: f32,
    colour_on: bool,
    pub saturation: f32,
    pub hue_deg: f32,
    // line arrays
    xs: Vec<f32>,
    prod: Vec<(f32, f32)>,
    xa: Vec<(f32, f32)>,
    band: Vec<Complex32>,
    band_fc: f64,
    zl: Vec<(f32, f32)>,
    yrow: Vec<f32>,
    urow: Vec<f32>,
    vrow: Vec<f32>,
    prev_u: Vec<f32>,
    prev_v: Vec<f32>,
    prev_line: u32,
    sec_other: Vec<f32>,
    sec_other_is_r: Option<bool>,
    // picture
    frame: Vec<u8>,
    rows_done: [u32; 2],
    // VBI
    pub ttx: TeletextDecoder,
    pub captions: CaptionDecoder,
    wss: Option<u8>,
    wss_miss: u32,
    // stats
    noise_acc: f64,
    noise_n: u32,
    pub snr_db: f32,
    fields: u64,
    frames: u64,
    pub t_sec: f64,
    events: VideoEvents,
}

impl VideoDecoder {
    pub fn new(fs: f64) -> VideoDecoder {
        let fmt = Format::new(Sys::G, Colour::Mono).expect("format");
        let mut d = VideoDecoder {
            fs,
            store: SampleStore::default(),
            slow: SampleStore::default(),
            ring: vec![0.0; ((0.8e-6 * fs).round() as usize).clamp(1, 128)],
            ring_pos: 0,
            ring_sum: 0.0,
            mode: Mode::Search,
            pos: 0.0,
            period: fs / 15625.0,
            scan_from: 0,
            polarity: 1.0,
            allow_flip: true,
            fails: 0,
            tip: 0.0,
            blank: 0.0,
            thr: 0.0,
            levels_ok: false,
            fm: false,
            lines: 625,
            line_no: None,
            prev_broad: false,
            vmismatch: 0,
            lines_since_vsync: 0,
            misses: 0,
            no_field: 0,
            sync_ok_win: 0,
            sync_win: 0,
            sync_quality: 0.0,
            sys_hint: Sys::G,
            colour_mode: ColourMode::Auto,
            fmt,
            trial: 0,
            trial_lines: 0,
            trial_fails: 0,
            ntsc443: false,
            burst_lock: 0.0,
            secam_alt: 0.0,
            sec_prev_r: None,
            floc: 0.0,
            phi: 0.0,
            phi_at: 0,
            zb_prev: (0.0, 0.0),
            burst_amp: 0.0,
            palness: 0.0,
            sw: 1.0,
            sw_vote: 0.0,
            colour_on: false,
            saturation: 1.0,
            hue_deg: 0.0,
            xs: Vec::new(),
            prod: Vec::new(),
            xa: Vec::new(),
            band: Vec::new(),
            band_fc: 0.0,
            zl: Vec::new(),
            yrow: Vec::new(),
            urow: Vec::new(),
            vrow: Vec::new(),
            prev_u: Vec::new(),
            prev_v: Vec::new(),
            prev_line: 0,
            sec_other: Vec::new(),
            sec_other_is_r: None,
            frame: Vec::new(),
            rows_done: [0; 2],
            ttx: TeletextDecoder::new(0),
            captions: CaptionDecoder::new(),
            wss: None,
            wss_miss: 0,
            noise_acc: 0.0,
            noise_n: 0,
            snr_db: 0.0,
            fields: 0,
            frames: 0,
            t_sec: 0.0,
            events: VideoEvents::default(),
        };
        d.set_format(625);
        d
    }

    /// FM video (FPV): the black level follows each line (an AC coupled transmitter).
    pub fn set_fm(&mut self, on: bool) {
        self.fm = on;
    }

    /// Whether the decoder may turn the polarity round when it finds no sync.
    pub fn set_allow_flip(&mut self, on: bool) {
        self.allow_flip = on;
    }

    pub fn reset(&mut self) {
        let (fs, pol, hint, cm, sat, hue, fm, flip) = (
            self.fs,
            self.polarity,
            self.sys_hint,
            self.colour_mode,
            self.saturation,
            self.hue_deg,
            self.fm,
            self.allow_flip,
        );
        *self = VideoDecoder::new(fs);
        self.polarity = pol;
        self.sys_hint = hint;
        self.colour_mode = cm;
        self.saturation = sat;
        self.hue_deg = hue;
        self.fm = fm;
        self.allow_flip = flip;
    }

    fn us(&self) -> f64 {
        self.fs / 1e6
    }

    /// The format in use (system from the hint and the line count, colour as found).
    pub fn format(&self) -> &Format {
        &self.fmt
    }

    /// The colour decodings tried in turn: (encoding, the other subcarrier:
    /// PAL-N on 625 lines, PAL-M on 525).
    fn candidates(&self) -> Vec<(Colour, bool)> {
        let l525 = self.lines == 525;
        match self.colour_mode {
            ColourMode::Auto if l525 => vec![(Colour::Ntsc, false), (Colour::Pal, true)],
            ColourMode::Auto if Format::default_colour(self.sys_hint) == Colour::Secam => {
                vec![
                    (Colour::Secam, false),
                    (Colour::Pal, false),
                    (Colour::Pal, true),
                ]
            }
            ColourMode::Auto => vec![
                (Colour::Pal, false),
                (Colour::Secam, false),
                (Colour::Pal, true),
            ],
            ColourMode::Pal => vec![(Colour::Pal, l525)],
            ColourMode::Ntsc => vec![(Colour::Ntsc, false)],
            ColourMode::Secam => vec![(Colour::Secam, false)],
            ColourMode::Mono => vec![(Colour::Mono, false)],
        }
    }

    fn set_format(&mut self, lines: u32) {
        self.lines = lines;
        let cands = self.candidates();
        let (mut colour, alt) = cands[self.trial % cands.len()];
        let sys = if lines == 525 {
            Sys::M
        } else if alt || self.sys_hint == Sys::M {
            Sys::N
        } else {
            self.sys_hint
        };
        if colour == Colour::Pal
            && !alt
            && lines == 625
            && self.ntsc443
            && self.colour_mode == ColourMode::Auto
        {
            colour = Colour::Ntsc;
        }
        let f = Format::new(sys, colour)
            .or_else(|| Format::new(sys, Colour::Mono))
            .expect("format");
        let changed =
            f.lines != self.fmt.lines || f.colour != self.fmt.colour || f.sys != self.fmt.sys;
        self.lines = f.lines;
        if f.fsc_hz > 0.0 && (f.fsc_hz - self.floc_hz()).abs() > 2e3 {
            self.floc = f.fsc_hz / self.fs;
        }
        if self.frame.len() != f.pic_w * f.pic_h * 4 {
            self.frame = vec![0u8; f.pic_w * f.pic_h * 4];
            for p in self.frame.chunks_exact_mut(4) {
                p[3] = 255;
            }
            self.rows_done = [0; 2];
        }
        if changed {
            self.burst_lock = 0.0;
            self.secam_alt = 0.0;
            self.burst_amp = 0.0;
        }
        self.fmt = f;
    }

    /// Sets the colour decoding again (after a change of the setting).
    pub fn colour_changed(&mut self) {
        self.trial = 0;
        self.trial_lines = 0;
        self.ntsc443 = false;
        let l = self.lines;
        self.set_format(l);
    }

    fn floc_hz(&self) -> f64 {
        self.floc * self.fs
    }

    /// Feeds detected video.
    pub fn process(&mut self, v: &[f32]) {
        let pol = self.polarity;
        for &x in v {
            let x = if x.is_finite() {
                x.clamp(-1e3, 1e3)
            } else {
                0.0
            };
            let x = x * pol;
            self.store.push(x);
            self.ring_sum += (x - self.ring[self.ring_pos]) as f64;
            self.ring[self.ring_pos] = x;
            self.ring_pos = (self.ring_pos + 1) % self.ring.len();
            self.slow
                .push((self.ring_sum / self.ring.len() as f64) as f32);
        }
        self.t_sec += v.len() as f64 / self.fs;
        for _ in 0..4000 {
            match self.mode {
                Mode::Search => {
                    if !self.acquire() {
                        break;
                    }
                }
                Mode::Track => {
                    let need = self.pos + self.period + 40.0 * self.us() + 64.0;
                    if need >= self.store.end() as f64 {
                        break;
                    }
                    self.line();
                }
            }
        }
        // bounded memory
        let keep = if self.mode == Mode::Track {
            self.pos as i64 - 2 * self.period as i64
        } else {
            self.scan_from - 64
        };
        self.store.trim(keep);
        self.slow.trim(keep);
        if self.store.len() > 8 << 20 {
            self.store.keep_last(1 << 20);
            self.slow.keep_last(1 << 20);
            self.mode = Mode::Search;
            self.scan_from = self.store.base();
        }
    }

    pub fn take_events(&mut self) -> VideoEvents {
        std::mem::take(&mut self.events)
    }

    pub fn info(&self) -> VideoInfo {
        VideoInfo {
            line_locked: self.mode == Mode::Track,
            field_locked: self.line_no.is_some() && self.mode == Mode::Track,
            lines: if self.mode == Mode::Track {
                self.lines
            } else {
                0
            },
            line_hz: if self.mode == Mode::Track {
                self.fs / self.period
            } else {
                0.0
            },
            colour: self.fmt.name(),
            colour_on: self.colour_on,
            burst_level: if self.fmt.burst_amp > 0.0 {
                self.burst_amp / self.fmt.burst_amp as f32
            } else {
                0.0
            },
            snr_db: self.snr_db,
            sync_quality: self.sync_quality,
            fields: self.fields,
            frames: self.frames,
            wss: self.wss,
            ttx_packets: self.ttx.packets,
            positive: self.polarity > 0.0,
        }
    }

    // ---------------------------------------------------------------- acquisition

    fn acquire(&mut self) -> bool {
        let p625 = self.fs / 15625.0;
        let win = (34.0 * p625) as i64;
        if self.scan_from < self.store.base() {
            self.scan_from = self.store.base();
        }
        if self.store.end() - self.scan_from < win + 16 {
            return false;
        }
        let a = self.scan_from;
        // levels from the distribution
        let sd0 = self.slow_delay() as i64;
        let mut s: Vec<f32> = (0..win)
            .step_by(7)
            .map(|i| self.slow.get(a + i + sd0))
            .collect();
        s.sort_by(|x, y| x.total_cmp(y));
        let lo = s[s.len() * 3 / 100];
        let hi = s[s.len() * 97 / 100];
        let thr = lo + 0.15 * (hi - lo);
        // falling edges and the time below
        let us = self.us();
        let mut edges = Vec::new();
        let mut i = a + 2;
        let sd = self.slow_delay() as i64;
        let sm = |k: i64| self.slow.get(k + sd);
        let mut prev = sm(a + 1);
        while i < a + win {
            let c = sm(i);
            if prev >= thr && c < thr {
                // duration below
                let mut j = i;
                while j < a + win + 16 && sm(j) < thr && j - i < (40.0 * us) as i64 {
                    j += 1;
                }
                let d = (j - i) as f64 / us;
                let fr = (prev - thr) / (prev - c).max(1e-9);
                if (3.5..6.5).contains(&d) {
                    edges.push((i - 1) as f64 + fr as f64);
                }
                i = j;
                prev = sm(i);
                continue;
            }
            prev = c;
            i += 1;
        }
        let mut best = (0usize, 0f64, 0usize);
        for (pi, &p) in [p625, self.fs / (4.5e6 / 286.0)].iter().enumerate() {
            for (k, &e0) in edges.iter().enumerate() {
                let n = edges
                    .iter()
                    .filter(|&&e| {
                        let m = (e - e0) / p;
                        (m - m.round()).abs() * p < 0.4 * us
                    })
                    .count();
                if n > best.0 {
                    best = (n, e0, pi);
                }
                let _ = k;
            }
        }
        if best.0 < 20 || hi - lo < 1e-6 {
            self.scan_from += win / 2;
            self.fails += 1;
            if self.allow_flip && self.fails.is_multiple_of(2) {
                self.flip();
            }
            return true;
        }
        let p = if best.2 == 0 {
            p625
        } else {
            self.fs / (4.5e6 / 286.0)
        };
        // refine the period with a straight line through the matching edges
        let e0 = best.1;
        let pts: Vec<(f64, f64)> = edges
            .iter()
            .filter_map(|&e| {
                let m = (e - e0) / p;
                ((m - m.round()).abs() * p < 0.4 * us).then_some((m.round(), e))
            })
            .collect();
        let n = pts.len() as f64;
        let (sx, sy) = pts
            .iter()
            .fold((0.0, 0.0), |acc, q| (acc.0 + q.0, acc.1 + q.1));
        let (mx, my) = (sx / n, sy / n);
        let (mut num, mut den) = (0.0, 0.0);
        for q in &pts {
            num += (q.0 - mx) * (q.1 - my);
            den += (q.0 - mx) * (q.0 - mx);
        }
        let period = if den > 0.0 {
            (num / den).clamp(p * 0.995, p * 1.005)
        } else {
            p
        };
        let first = pts.iter().map(|q| q.0).fold(f64::MAX, f64::min);
        self.period = period;
        self.pos = my + (first - mx) * period;
        self.tip = lo;
        self.blank = lo + 0.3 * (hi - lo);
        self.thr = 0.5 * (self.tip + self.blank);
        self.levels_ok = false;
        self.mode = Mode::Track;
        self.misses = 0;
        self.fails = 0;
        self.line_no = None;
        self.set_format(if best.2 == 0 { 625 } else { 525 });
        true
    }

    fn flip(&mut self) {
        self.polarity = -self.polarity;
        self.store.negate();
        self.slow.negate();
        self.ring_sum = -self.ring_sum;
        for r in &mut self.ring {
            *r = -*r;
        }
    }

    /// Delay of the smoothed copy, samples.
    fn slow_delay(&self) -> f64 {
        (self.ring.len() as f64 - 1.0) / 2.0
    }

    fn mean(&self, from_us: f64, to_us: f64) -> f32 {
        let us = self.us();
        let a = (self.pos + from_us * us).round() as i64;
        let b = (self.pos + to_us * us).round() as i64;
        if b <= a {
            return self.store.get(a);
        }
        let mut s = 0.0;
        for k in a..b {
            s += self.store.get(k);
        }
        s / (b - a) as f32
    }

    fn std(&self, from_us: f64, to_us: f64) -> f32 {
        let us = self.us();
        let a = (self.pos + from_us * us).round() as i64;
        let b = (self.pos + to_us * us).round() as i64;
        let m = self.mean(from_us, to_us);
        let mut s = 0.0;
        for k in a..b.max(a + 1) {
            let d = self.store.get(k) - m;
            s += d * d;
        }
        (s / (b - a).max(1) as f32).sqrt()
    }

    /// Fraction of a stretch below the slicing level.
    fn low_fraction(&self, from_us: f64, to_us: f64) -> f32 {
        let us = self.us();
        let (mut n, mut lo) = (0, 0);
        let mut t = from_us;
        while t < to_us {
            n += 1;
            if self.slow.at(self.pos + t * us + self.slow_delay()) < self.thr {
                lo += 1;
            }
            t += 0.5;
        }
        lo as f32 / n.max(1) as f32
    }

    // ---------------------------------------------------------------- one line

    fn line(&mut self) {
        let us = self.us();
        // the leading edge near the prediction
        let sd = self.slow_delay();
        let sm = |x: f64| self.slow.at(x + sd);
        let (a, b) = (self.pos - 1.2 * us, self.pos + 1.2 * us);
        let mut best: Option<f64> = None;
        let mut x = a.floor();
        let mut prev = sm(x);
        while x < b {
            let c = sm(x + 1.0);
            if prev >= self.thr && c < self.thr {
                let fr = (prev - self.thr) / (prev - c).max(1e-9);
                let e = x + fr as f64;
                if best.is_none_or(|q| (e - self.pos).abs() < (q - self.pos).abs()) {
                    best = Some(e);
                }
            }
            prev = c;
            x += 1.0;
        }
        let mut found = false;
        if let Some(e) = best {
            let before = (sm(e - 0.8 * us) + sm(e - 0.5 * us)) * 0.5;
            let after = (sm(e + 1.0 * us) + sm(e + 2.0 * us)) * 0.5;
            if before > self.thr && after < self.thr {
                let err = e - self.pos;
                self.pos += 0.15 * err;
                self.period += 0.004 * err;
                found = true;
            }
        }
        let nominal = if self.lines == 525 {
            self.fs / (4.5e6 / 286.0)
        } else {
            self.fs / 15625.0
        };
        self.period = self.period.clamp(nominal * 0.998, nominal * 1.002);
        self.sync_win += 1;
        if found {
            self.sync_ok_win += 1;
            self.misses = 0;
        } else {
            self.misses += 1;
        }
        if self.sync_win >= 200 {
            self.sync_quality = self.sync_ok_win as f32 / self.sync_win as f32;
            self.sync_win = 0;
            self.sync_ok_win = 0;
        }
        // field sync: the first broad pulse
        let half = self.period / 2.0 / us;
        let broad = [
            self.low_fraction(1.0, half - 3.0) > 0.6,
            self.low_fraction(half + 1.0, 2.0 * half - 3.0) > 0.6,
        ];
        let mut vstart: Option<u32> = None;
        for (k, &br) in broad.iter().enumerate() {
            if br && !self.prev_broad {
                let bs = self.fmt.broad_start;
                let want = if k == 0 {
                    bs.iter().find(|&&h| h % 2 == 0)
                } else {
                    bs.iter().find(|&&h| h % 2 == 1)
                };
                if let Some(&h) = want {
                    vstart = Some(h / 2 + 1);
                }
            }
            self.prev_broad = br;
        }
        if let Some(l) = vstart {
            self.lines_since_vsync = 0;
            match self.line_no {
                Some(n) if n == l => self.vmismatch = 0,
                Some(_) => {
                    self.vmismatch += 1;
                    if self.vmismatch >= 2 {
                        self.line_no = Some(l);
                        self.vmismatch = 0;
                    }
                }
                None => self.line_no = Some(l),
            }
        } else {
            self.lines_since_vsync += 1;
            if self.lines_since_vsync > 3 * self.lines {
                self.line_no = None;
            }
        }
        // levels: sync tip and back porch on ordinary lines
        let ordinary = !broad[0] && !broad[1] && found;
        let (pa, pb) = if self.lines == 525 {
            (7.9, 9.0)
        } else {
            (8.2, 10.0)
        };
        if ordinary {
            let t = self.mean(0.6, 2.0);
            let bl = self.mean(pa, pb);
            let k = if !self.levels_ok {
                1.0
            } else if self.fm {
                0.5
            } else {
                0.05
            };
            if bl > t {
                self.tip += k * (t - self.tip);
                self.blank += k * (bl - self.blank);
                self.levels_ok = true;
                self.thr = 0.5 * (self.tip + self.blank);
                let n = self.std(0.6, 2.0);
                self.noise_acc += (n / (self.blank - self.tip).max(1e-9)) as f64;
                self.noise_n += 1;
                if self.noise_n >= 200 {
                    let rel = self.noise_acc / self.noise_n as f64;
                    // white is 1 / |sync| of the sync height above the blanking
                    let s = -self.fmt.sync_level;
                    self.snr_db = (-20.0 * (rel * s).max(1e-6).log10()) as f32;
                    self.noise_acc = 0.0;
                    self.noise_n = 0;
                }
            }
        }
        if let Some(l) = self.line_no {
            if self.levels_ok {
                self.decode_line(l);
            }
            let next = if l >= self.lines { 1 } else { l + 1 };
            self.line_no = Some(next);
        }
        self.pos += self.period;
        // no field sync for three fields: perhaps the polarity is wrong
        if self.line_no.is_none() {
            self.no_field += 1;
        } else {
            self.no_field = 0;
        }
        if self.allow_flip && self.no_field > 3 * self.lines / 2 {
            self.no_field = 0;
            self.flip();
            self.mode = Mode::Search;
            self.scan_from = self.pos as i64;
            return;
        }
        if self.misses > 60 {
            self.mode = Mode::Search;
            self.scan_from = self.pos as i64;
            self.line_no = None;
            self.colour_on = false;
        }
    }

    /// Normalised level (blanking 0, white about 1) of a raw sample value.
    fn norm(&self, v: f32) -> f32 {
        let s = -self.fmt.sync_level as f32;
        (v - self.blank) / (self.blank - self.tip).max(1e-9) * s
    }

    fn decode_line(&mut self, l: u32) {
        let f = self.fmt.clone();
        let rows = f.field_rows as u32;
        let (field, row) = if l >= f.first_line[0] && l < f.first_line[0] + rows {
            (Some(0usize), l - f.first_line[0])
        } else if l >= f.first_line[1] && l < f.first_line[1] + rows {
            (Some(1usize), l - f.first_line[1])
        } else {
            (None, 0)
        };
        // colour detection on the picture lines
        if field.is_some() {
            self.detect_colour();
        }
        // VBI
        if field.is_none() || (f.lines == 625 && l == 23) {
            let us = self.us();
            let pos = self.pos;
            let lvl = |t: f64| self.norm(self.store.at(pos + t * us));
            if f.lines == 625 {
                if l == 23 {
                    if let Some(a) = vbi::read_wss(&lvl) {
                        self.wss_miss = 0;
                        if self.wss != Some(a) {
                            self.wss = Some(a);
                            self.events.wss = Some(a);
                        }
                    } else {
                        self.wss_miss += 1;
                        if self.wss_miss > 400 {
                            self.wss = None;
                        }
                    }
                } else if let Some(u) = vbi::read_teletext(&lvl) {
                    self.ttx.feed_pes(&vbi::unit_pes(&u));
                }
            } else if l == 21
                && let Some(p) = vbi::read_cc(&lvl)
            {
                self.events.caption_pairs.push(p);
                self.captions.feed(&[0x04, p.0, p.1], self.t_sec);
            }
        }
        let Some(fd) = field else { return };
        self.picture_line(&f, l, fd, row as usize);
        let fr = &mut self.rows_done[fd];
        *fr += 1;
        if row + 1 == rows {
            self.fields += 1;
            if fd == 1 {
                self.frames += 1;
                let good = self.rows_done[0] > rows / 2 && self.rows_done[1] > rows / 2;
                if good {
                    self.events
                        .frames
                        .push((self.frame.clone(), f.pic_w, f.pic_h));
                    if self.events.frames.len() > 2 {
                        self.events.frames.remove(0);
                    }
                }
                self.rows_done = [0; 2];
            }
        }
    }

    /// Judges the colour decoding being tried, every 150 picture lines; on
    /// failure the next one is tried (as a TV set's automatic system).
    fn detect_colour(&mut self) {
        self.trial_lines += 1;
        if self.trial_lines < 150 {
            return;
        }
        self.trial_lines = 0;
        let ok = match self.fmt.colour {
            Colour::Pal | Colour::Ntsc => {
                self.burst_lock > 0.6 && self.burst_amp > 0.3 * self.fmt.burst_amp as f32
            }
            Colour::Secam => self.secam_alt > 0.7,
            Colour::Mono => false,
        };
        if ok {
            self.trial_fails = 0;
            // PAL or NTSC on 625 lines: the burst phase says
            if self.colour_mode == ColourMode::Auto
                && self.lines == 625
                && matches!(self.fmt.colour, Colour::Pal | Colour::Ntsc)
            {
                let ntsc = self.palness < 0.35;
                if ntsc != self.ntsc443 && self.fmt.sys != Sys::N {
                    self.ntsc443 = ntsc;
                    let l = self.lines;
                    self.set_format(l);
                }
            }
            return;
        }
        self.trial_fails += 1;
        let n = self.candidates().len();
        if n > 1 && self.trial_fails >= 2 {
            self.trial_fails = 0;
            self.trial = (self.trial + 1) % n;
            self.ntsc443 = false;
            let l = self.lines;
            self.set_format(l);
        }
    }

    /// The chroma band of the line as an analytic signal (positive
    /// frequencies only): the product with the oscillator then has no
    /// double-frequency image, which aliases into the band at low rates.
    fn analytic(&mut self, fc: f64) {
        if self.band.is_empty() || (fc - self.band_fc).abs() > 50e3 {
            let fs = self.fs;
            let (lo, hi) = ((fc - 1.5e6) / fs, ((fc + 1.5e6) / fs).min(0.47));
            let edge = 0.4e6 / fs;
            let d = move |f: f64| -> f64 {
                (((f - lo) / edge + 1.0).min((hi - f) / edge + 1.0)).clamp(0.0, 1.0)
            };
            self.band = design_complex(16, d, 5.0);
            self.band_fc = fc;
        }
        let h = &self.band;
        let half = h.len() / 2;
        let n = self.xs.len();
        self.xa.clear();
        for k in 0..n {
            let (mut re, mut im) = (0f32, 0f32);
            for (i, c) in h.iter().enumerate() {
                // tap i multiplies x[k + half - i]
                let j = k + half;
                if j < i || j - i >= n {
                    continue;
                }
                let x = self.xs[j - i];
                re += c.re * x;
                im += c.im * x;
            }
            self.xa.push((re, im));
        }
    }

    fn picture_line(&mut self, f: &Format, l: u32, field: usize, row: usize) {
        let us = self.us();
        let w = f.pic_w;
        let a0 = f.blank_end_us;
        let a1 = f.blank_end_us + f.active_us;
        // the stretch of samples worked on: from the burst to the end of the picture
        let s0 = (self.pos + 4.5 * us).floor() as i64;
        let s1 = (self.pos + (a1 + 0.5) * us).ceil() as i64;
        let n = (s1 - s0).max(1) as usize;
        self.xs.clear();
        for k in 0..n {
            let v = self.store.get(s0 + k as i64);
            self.xs.push(self.norm(v));
        }
        self.yrow.resize(w, 0.0);
        self.urow.resize(w, 0.0);
        self.vrow.resize(w, 0.0);
        let lpos = self.pos;
        let px_pos = |x: usize| -> f64 {
            (lpos + (a0 + (x as f64 + 0.5) / w as f64 * (a1 - a0)) * us) - s0 as f64
        };
        let colour = f.colour;
        let mut luma: Vec<f32> = self.xs.clone();
        let mut have_chroma = false;
        match colour {
            Colour::Pal | Colour::Ntsc if self.floc > 0.0 => {
                // product demodulation against the local subcarrier
                let wl = 2.0 * PI * self.floc;
                let fc_hz = self.floc_hz();
                // the oscillator runs on from the line before
                let ph0 = (self.phi + wl * (s0 - self.phi_at) as f64).rem_euclid(2.0 * PI);
                self.phi = ph0;
                self.phi_at = s0;
                self.analytic(fc_hz);
                self.prod.clear();
                for (k, a) in self.xa.iter().enumerate() {
                    let p = ph0 + wl * k as f64;
                    let (s, c) = p.sin_cos();
                    let (s, c) = (s as f32, c as f32);
                    self.prod
                        .push((2.0 * (a.0 * c + a.1 * s), 2.0 * (a.1 * c - a.0 * s)));
                }
                let mut zl = std::mem::take(&mut self.zl);
                mean2(&self.prod, 1.0 / self.floc, &mut zl);
                let d = 0usize;
                let get = |k: f64| -> (f32, f32) {
                    let i = (k + d as f64).round().clamp(0.0, (zl.len() - 1) as f64) as usize;
                    zl[i]
                };
                // burst
                let bs = f.burst_start_us;
                let be = bs + f.burst_cycles as f64 / f.fsc_hz.max(1.0) * 1e6;
                let (mut br, mut bi, mut bn) = (0f32, 0f32, 0);
                let mut t = bs + 0.6;
                while t < be - 0.4 {
                    let z = get(self.pos + t * us - s0 as f64);
                    br += z.0;
                    bi += z.1;
                    bn += 1;
                    t += 0.1;
                }
                let zb = (br / bn.max(1) as f32, bi / bn.max(1) as f32);
                let mag = zb.0.hypot(zb.1);
                let burst_line = f.burst_on_line(l);
                if burst_line && mag > 1e-4 {
                    self.burst_amp += 0.05 * (mag - self.burst_amp);
                    // the two-line mean points at +90 degrees for PAL and NTSC
                    let za = (zb.0 + self.zb_prev.0, zb.1 + self.zb_prev.1);
                    let e = (za.1 as f64).atan2(za.0 as f64) - PI / 2.0;
                    let e = (e + PI).rem_euclid(2.0 * PI) - PI;
                    self.phi += 0.25 * e;
                    self.burst_lock += 0.02 * (e.cos() as f32 - self.burst_lock);
                    self.floc += 0.004 * e / (2.0 * PI * self.period);
                    self.palness += 0.02 * ((zb.0.abs() / mag) - self.palness);
                    // PAL switch: alternates; the burst says which
                    self.sw = -self.sw;
                    let said = if zb.0 >= 0.0 { 1.0 } else { -1.0 };
                    self.sw_vote += 0.1 * (if said == self.sw { 1.0 } else { -1.0 } - self.sw_vote);
                    if self.sw_vote < -0.3 {
                        self.sw = -self.sw;
                        self.sw_vote = 0.3;
                    }
                }
                self.zb_prev = zb;
                let nominal = f.burst_amp as f32;
                self.colour_on = self.burst_amp > 0.25 * nominal && self.burst_lock > 0.5;
                if self.colour_on {
                    let g = nominal / self.burst_amp.max(1e-6) * self.saturation;
                    let (hs, hc) = (
                        self.hue_deg.to_radians().sin(),
                        self.hue_deg.to_radians().cos(),
                    );
                    let sw = if colour == Colour::Pal { self.sw } else { 1.0 };
                    // luminance: the composite less the chroma put back on its carrier
                    for (k, y) in luma.iter_mut().enumerate() {
                        let z = get(k as f64);
                        let p = ph0 + wl * k as f64;
                        let (s, c) = p.sin_cos();
                        *y -= z.0 * c as f32 - z.1 * s as f32;
                    }
                    for x in 0..w {
                        let z = get(px_pos(x));
                        // rotate by the hue (NTSC tint)
                        let (zr, zi) = (z.0 * hc - z.1 * hs, z.0 * hs + z.1 * hc);
                        self.urow[x] = -zi * g;
                        self.vrow[x] = zr * g * sw;
                    }
                    have_chroma = true;
                    // what is left of the subcarrier (the upper sideband is cut
                    // by the channel): a notch at the subcarrier, +-1/4 period
                    let q = 0.25 / self.floc;
                    let lin = |l: &[f32], p: f64| -> f32 {
                        let i = p.floor().clamp(0.0, (l.len() - 2) as f64) as usize;
                        let t = (p - i as f64).clamp(0.0, 1.0) as f32;
                        l[i] + (l[i + 1] - l[i]) * t
                    };
                    let src = luma.clone();
                    for (k, y) in luma.iter_mut().enumerate() {
                        *y = 0.5 * (lin(&src, k as f64 - q) + lin(&src, k as f64 + q));
                    }
                }
                self.zl = zl;
            }
            Colour::Secam => {
                let fc = SECAM_BELL_HZ;
                let fc_hz = fc;
                let wl = 2.0 * PI * fc / self.fs;
                let ph0 = 2.0 * PI * (fc / self.fs * s0 as f64).fract();
                self.analytic(fc_hz);
                self.prod.clear();
                for (k, a) in self.xa.iter().enumerate() {
                    let p = ph0 + wl * k as f64;
                    let (s, c) = p.sin_cos();
                    let (s, c) = (s as f32, c as f32);
                    self.prod
                        .push((2.0 * (a.0 * c + a.1 * s), 2.0 * (a.1 * c - a.0 * s)));
                }
                let mut zl = std::mem::take(&mut self.zl);
                mean2(&self.prod, self.fs / fc, &mut zl);
                let d = 0usize;
                // instantaneous frequency
                let mut fr = vec![0f32; zl.len()];
                for k in 1..zl.len() {
                    let (a, b) = (zl[k], zl[k - 1]);
                    let re = a.0 * b.0 + a.1 * b.1;
                    let im = a.1 * b.0 - a.0 * b.1;
                    fr[k] = (fc + (im as f64).atan2(re as f64) * self.fs / (2.0 * PI)) as f32;
                }
                let at = |k: f64| {
                    fr[((k + d as f64).round().clamp(1.0, (fr.len() - 1) as f64)) as usize]
                };
                // the lead-in tells the line's component
                let (mut lf, mut ln) = (0f64, 0);
                let mut t = 6.5;
                while t < a0 - 0.8 {
                    lf += at(self.pos + t * us - s0 as f64) as f64;
                    ln += 1;
                    t += 0.1;
                }
                let lead = lf / ln.max(1) as f64;
                let mag: f32 =
                    zl.iter().map(|z| z.0.hypot(z.1)).sum::<f32>() / zl.len().max(1) as f32;
                self.burst_amp += 0.05 * (mag - self.burst_amp);
                self.colour_on = self.secam_alt > 0.6;
                let is_r = (lead - SECAM_F0R).abs() < (lead - SECAM_F0B).abs();
                // a SECAM signal: the lead-in on one of the two rest
                // frequencies, alternating line by line
                let near = (lead - if is_r { SECAM_F0R } else { SECAM_F0B }).abs() < 50e3;
                let alt = matches!(self.sec_prev_r, Some((pl, pr)) if pl + 1 == l && pr != is_r);
                self.secam_alt += 0.02 * (if near && alt { 1.0 } else { 0.0 } - self.secam_alt);
                self.sec_prev_r = Some((l, is_r));
                let (f0, dev) = if is_r {
                    (SECAM_F0R, SECAM_DEV_R)
                } else {
                    (SECAM_F0B, SECAM_DEV_B)
                };
                // D' along the line, LF de-emphasis
                let mut de = Iir1::shelf(3.0 * SECAM_LF1_HZ, SECAM_LF1_HZ, 1.0, self.fs);
                de.settle(0.0);
                let k0 = (self.pos + SECAM_LEAD_IN_US * us - s0 as f64).max(0.0) as usize;
                let mut dl = vec![0f32; fr.len()];
                for k in k0..fr.len() {
                    let idx = (k + d).min(fr.len() - 1);
                    dl[k] = de.run(((fr[idx] as f64 - f0) / dev) as f32);
                }
                let mut comp = vec![0f32; w];
                for (x, c) in comp.iter_mut().enumerate() {
                    let k = px_pos(x).round().clamp(0.0, (dl.len() - 1) as f64) as usize;
                    *c = dl[k];
                }
                if self.colour_on {
                    // luminance: the composite less the subcarrier
                    for (k, y) in luma.iter_mut().enumerate() {
                        let i = (k + d).min(zl.len() - 1);
                        let z = zl[i];
                        let p = ph0 + wl * k as f64;
                        let (s, c) = p.sin_cos();
                        *y -= z.0 * c as f32 - z.1 * s as f32;
                    }
                    let other = if self.sec_other_is_r == Some(!is_r) && self.prev_line + 1 == l {
                        Some(self.sec_other.clone())
                    } else {
                        None
                    };
                    let sat = self.saturation;
                    for x in 0..w {
                        let (dr, db) = if is_r {
                            (comp[x], other.as_ref().map_or(0.0, |o| o[x]))
                        } else {
                            (other.as_ref().map_or(0.0, |o| o[x]), comp[x])
                        };
                        self.vrow[x] = 0.877 * (dr / -1.902) * sat;
                        self.urow[x] = 0.493 * (db / 1.505) * sat;
                    }
                    have_chroma = true;
                }
                self.sec_other = comp;
                self.sec_other_is_r = Some(is_r);
                self.zl = zl;
            }
            _ => {
                self.colour_on = false;
            }
        }
        // PAL: the delay-line average with the line before
        if have_chroma && colour == Colour::Pal {
            if self.prev_line + 1 == l && self.prev_u.len() == w {
                for x in 0..w {
                    let (u, v) = (self.urow[x], self.vrow[x]);
                    self.urow[x] = 0.5 * (u + self.prev_u[x]);
                    self.vrow[x] = 0.5 * (v + self.prev_v[x]);
                    self.prev_u[x] = u;
                    self.prev_v[x] = v;
                }
            } else {
                self.prev_u = self.urow.clone();
                self.prev_v = self.vrow.clone();
            }
        }
        self.prev_line = l;
        // luminance at the pixels
        for x in 0..w {
            let p = px_pos(x);
            let i = p.floor().clamp(0.0, (luma.len() - 2) as f64) as usize;
            let t = (p - i as f64).clamp(0.0, 1.0) as f32;
            self.yrow[x] = luma[i] + (luma[i + 1] - luma[i]) * t;
        }
        let setup = f.setup as f32;
        let r = 2 * row + field;
        if r >= f.pic_h {
            return;
        }
        let out = &mut self.frame[r * w * 4..(r + 1) * w * 4];
        for x in 0..w {
            let y = (self.yrow[x] - setup) / (1.0 - setup);
            let (u, v) = if have_chroma {
                (self.urow[x], self.vrow[x])
            } else {
                (0.0, 0.0)
            };
            let (rr, gg, bb) = yuv_to_rgb(y, u, v);
            out[4 * x] = q8(rr);
            out[4 * x + 1] = q8(gg);
            out[4 * x + 2] = q8(bb);
            out[4 * x + 3] = 255;
        }
    }
}

#[cfg(test)]
pub mod tests {
    use super::*;
    use crate::atv::card::{BARS_END, Pattern};
    use crate::atv::tx::Composite;
    use crate::util::Prng;

    /// Mean colour error (0..255) of the eight bars in a picture.
    pub fn bar_error(pic: &[u8], w: usize, h: usize) -> f32 {
        let mut err = 0.0;
        for (b, want) in EBU_BARS.iter().enumerate() {
            let (mut acc, mut n) = ([0f32; 3], 0);
            let y0 = (h as f64 * 0.15) as usize;
            let y1 = (h as f64 * BARS_END * 0.9) as usize;
            for y in y0..y1 {
                for x in (w * b / 8 + w / 40)..(w * (b + 1) / 8 - w / 40) {
                    for c in 0..3 {
                        acc[c] += pic[(y * w + x) * 4 + c] as f32;
                    }
                    n += 1;
                }
            }
            for c in 0..3 {
                err += (acc[c] / n as f32 - want[c] * 255.0).abs();
            }
        }
        err / 24.0
    }

    fn run(
        sys: Sys,
        colour: Colour,
        fs: f64,
        secs: f64,
        noise: f32,
    ) -> (VideoDecoder, Vec<(Vec<u8>, usize, usize)>) {
        let fmt = Format::new(sys, colour).unwrap();
        let mut c = Composite::new(fmt, Pattern::Card, fs, true, Some(8), true);
        let mut d = VideoDecoder::new(fs);
        d.sys_hint = sys;
        let mut rng = Prng::new(5);
        let mut pics = Vec::new();
        let n = (fs * secs) as usize;
        let mut buf = Vec::with_capacity(4096);
        for i in 0..n {
            buf.push(c.value(i as f64 / fs) + noise * rng.gauss() as f32);
            if buf.len() == 4096 {
                d.process(&buf);
                buf.clear();
                pics.extend(d.take_events().frames);
            }
        }
        (d, pics)
    }

    #[test]
    fn composite_decodes_every_colour_system() {
        let cases = [
            (Sys::G, Colour::Pal, "PAL B/G 625/50"),
            (Sys::M, Colour::Ntsc, "NTSC M 525/59.94"),
            (Sys::L, Colour::Secam, "SECAM L 625/50"),
            (Sys::N, Colour::Pal, "PAL-N 625/50"),
            (Sys::M, Colour::Pal, "PAL-M 525/59.94"),
            (Sys::G, Colour::Ntsc, "NTSC 4.43 B/G 625/50"),
        ];
        for (sys, col, name) in cases {
            let (d, pics) = run(sys, col, 10e6, if sys == Sys::M { 0.6 } else { 0.4 }, 0.0);
            let i = d.info();
            assert_eq!(i.colour, name);
            assert!(i.colour_on && i.field_locked, "{i:?}");
            let (p, w, h) = pics.last().expect("picture");
            let e = bar_error(p, *w, *h);
            assert!(e < 3.0, "{name}: bar error {e}");
            if sys == Sys::M && col == Colour::Ntsc {
                assert!(d.captions.at(d.t_sec).contains("ONAIR CAPTION 1"));
            }
            if sys == Sys::G {
                assert_eq!(i.wss, Some(8));
                assert!(i.ttx_packets > 50);
            }
        }
        // a black and white picture stays grey
        let (d, pics) = run(Sys::M, Colour::Mono, 10e6, 0.3, 0.0);
        assert!(!d.info().colour_on);
        assert!(!pics.is_empty());
    }
}
