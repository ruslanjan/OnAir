// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Analog TV receiver (port of `atv_rx.cpp`, `atv_vision.cpp`,
//! `atv_sound.cpp`): complex baseband of one channel in; pictures, sound,
//! teletext, captions and WSS out.
//!
//!   carrier search (spectrum: the vision carrier, then the sound carriers
//!   that tell the system) -> mix the vision carrier to 0 Hz -> carrier loop
//!   -> Nyquist (VSB) demodulation by a complex filter -> picture decoder.
//!   The sound carriers go to the FM (AM for L) chain, the A2 second carrier
//!   and the NICAM-728 receiver; the best gives the stereo output.

use super::sound::{A2Rx, FmChain, NICAM_SPACING_I_MHZ, NICAM_SPACING_MHZ, NicamRx};
use super::std::*;
use super::video::{ColourMode, VideoDecoder};
use crate::util::{design_complex, picture, power_db, sanitize};
use onair_core::{
    AudioBlock, Complex32, Decode, Error, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TableOut, TextOut,
};
use rustfft::FftPlanner;
use std::collections::BTreeMap;
use std::f64::consts::PI;

const FFT_N: usize = 8192;
const FFT_AVG: usize = 6;

/// The system names of the setting.
pub fn sys_label(s: Sys) -> &'static str {
    Format::new(s, Colour::Mono).map_or("?", |f| f.sys_name)
}

fn sys_of_label(l: &str) -> Option<Sys> {
    ALL_SYS.iter().copied().find(|&s| sys_label(s) == l)
}

/// The Nyquist (VSB) demodulator: video = Re{c * y}, c = even low-pass on the
/// real part and a Hilbert filter (ramped over the vestige) on the imaginary.
#[derive(Clone, Debug)]
pub struct Nyquist {
    /// Taps, newest sample last.
    c: Vec<Complex32>,
    hist: Vec<Complex32>,
    pos: usize,
}

impl Nyquist {
    /// `vest_hz`: the vestige; `bw_hz`: the video bandwidth (cut at
    /// 0.48 fs at most); `trap_hz`: a sound carrier inside the band.
    pub fn new(fs: f64, vest_hz: f64, bw_hz: f64, trap_hz: Option<f64>) -> Nyquist {
        let half = 40;
        let v = vest_hz / fs;
        let edge = 0.3e6 / fs;
        let bw = (bw_hz / fs).min(0.5 - edge);
        let trap = trap_hz.map(|t| t / fs);
        let cut = move |f: f64| -> f64 {
            let c = ((bw + edge - f) / edge).clamp(0.0, 1.0);
            match trap {
                Some(t) if t < 0.5 => c * ((f - t).abs() / (0.25e6 / fs)).min(1.0),
                _ => c,
            }
        };
        let rho = move |f: f64| (f / v.max(1e-9)).min(1.0);
        // C(f) = cut (1 + sgn(f) rho): the upper sideband twice, the vestige
        // folded flat, the other side (aliased sound carriers) rejected
        let mut c = design_complex(
            half,
            move |f| {
                if f >= 0.0 {
                    cut(f) * (1.0 + rho(f))
                } else {
                    cut(-f) * (1.0 - rho(-f))
                }
            },
            6.0,
        );
        c.reverse();
        let n = c.len();
        Nyquist {
            c,
            hist: vec![Complex32::new(0.0, 0.0); 2 * n],
            pos: 0,
        }
    }

    pub fn reset(&mut self) {
        for h in &mut self.hist {
            *h = Complex32::new(0.0, 0.0);
        }
    }

    pub fn process(&mut self, y: &[Complex32], out: &mut Vec<f32>) {
        let n = self.c.len();
        for &z in y {
            self.hist[self.pos] = z;
            self.hist[self.pos + n] = z;
            self.pos = (self.pos + 1) % n;
            let w = &self.hist[self.pos..self.pos + n];
            let mut acc = 0f32;
            for (c, x) in self.c.iter().zip(w) {
                acc += c.re * x.re - c.im * x.im;
            }
            out.push(acc);
        }
    }
}

/// Spectrum search for the carriers.
#[derive(Default)]
struct Search {
    fft_plan: Option<std::sync::Arc<dyn rustfft::Fft<f32>>>,
    buf: Vec<Complex32>,
    acc: Vec<f32>,
    n: usize,
}

/// What the search found.
#[derive(Clone, Copy, Debug)]
pub struct Found {
    pub vision_hz: f64,
    pub spacing_mhz: Option<f64>,
    pub vision_db: f32,
}

impl Search {
    /// Returns the averaged power spectrum (FFT order) when enough samples came.
    fn feed(&mut self, x: &[Complex32]) -> Option<Vec<f32>> {
        let fft = self
            .fft_plan
            .get_or_insert_with(|| FftPlanner::<f32>::new().plan_fft_forward(FFT_N))
            .clone();
        if self.acc.len() != FFT_N {
            self.acc = vec![0.0; FFT_N];
        }
        let mut res = None;
        for &z in x {
            self.buf.push(z);
            if self.buf.len() == FFT_N {
                let mut b: Vec<Complex32> = self
                    .buf
                    .iter()
                    .enumerate()
                    .map(|(i, v)| {
                        v * (0.5
                            - 0.5 * (2.0 * std::f32::consts::PI * i as f32 / FFT_N as f32).cos())
                    })
                    .collect();
                fft.process(&mut b);
                for (a, v) in self.acc.iter_mut().zip(&b) {
                    *a += v.norm_sqr();
                }
                self.buf.clear();
                self.n += 1;
                if self.n >= FFT_AVG {
                    res = Some(std::mem::replace(&mut self.acc, vec![0.0; FFT_N]));
                    self.n = 0;
                }
            }
        }
        res
    }
}

/// Finds the vision carrier and the sound spacing in a power spectrum.
pub fn find_carriers(
    p: &[f32],
    fs: f64,
    lo_hz: f64,
    hi_hz: f64,
    spacings: &[f64],
) -> Option<Found> {
    let n = p.len();
    if n == 0 {
        return None;
    }
    let bin =
        |f: f64| -> usize { ((f / fs * n as f64).round() as i64).rem_euclid(n as i64) as usize };
    let hz = |k: usize| -> f64 {
        let k = if k >= n / 2 {
            k as f64 - n as f64
        } else {
            k as f64
        };
        k * fs / n as f64
    };
    let mut sorted: Vec<f32> = p.to_vec();
    sorted.sort_by(|a, b| a.total_cmp(b));
    let floor = sorted[n / 2].max(1e-30);
    let (mut best, mut bp) = (None, 0f32);
    let mut f = lo_hz;
    let step = fs / n as f64;
    while f <= hi_hz {
        let k = bin(f);
        if p[k] > bp {
            bp = p[k];
            best = Some(k);
        }
        f += step;
    }
    let k = best?;
    // a carrier stands well above the floor
    if bp < 300.0 * floor {
        return None;
    }
    // centre by the neighbours (Hann window: a parabola on the log)
    let (a, b, c) = (p[(k + n - 1) % n].max(1e-30), bp, p[(k + 1) % n].max(1e-30));
    let (la, lb, lc) = (a.ln(), b.ln(), c.ln());
    let d = 0.5 * (la - lc) / (la - 2.0 * lb + lc).min(-1e-9);
    let vision = hz(k) + d.clamp(-0.5, 0.5) as f64 * step;
    let mut sp = None;
    let mut sbest = 0f32;
    let peak = |f0: f64, w: f64| -> f32 {
        let mut m = 0f32;
        let mut g = f0 - w;
        while g <= f0 + w {
            m = m.max(p[bin(g)]);
            g += step;
        }
        m
    };
    for &s in spacings {
        let f0 = vision + s * 1e6;
        let m = peak(f0, 60e3);
        // a sound carrier stands alone (the colour subcarrier near 4.43 MHz
        // has its sidebands around it)
        let around = peak(f0 - 500e3, 80e3).max(peak(f0 + 500e3, 80e3));
        if m > 100.0 * floor && m > 30.0 * around && m > sbest {
            sbest = m;
            sp = Some(s);
        }
    }
    Some(Found {
        vision_hz: vision,
        spacing_mhz: sp,
        vision_db: 10.0 * (bp / floor).log10(),
    })
}

/// Which sound the receiver plays.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SoundPick {
    Auto,
    Mono,
    A2,
    Nicam,
}

pub struct AtvRx {
    id: ModeId,
    fs: f64,
    /// None: from the sound carrier.
    sys_set: Option<Sys>,
    sys: Sys,
    fmt: Format,
    pub found: Option<Found>,
    search: Search,
    searching: bool,
    lost_time: f64,
    // carrier loop
    nco: num_complex::Complex<f64>,
    step: num_complex::Complex<f64>,
    w: f64,
    w0: f64,
    acc: Complex32,
    acc_n: usize,
    renorm: u32,
    lock_err: f32,
    nyq: Nyquist,
    y: Vec<Complex32>,
    v: Vec<f32>,
    scratch: Vec<Complex32>,
    pub video: VideoDecoder,
    // sound
    fm: FmChain,
    a2: A2Rx,
    nicam: NicamRx,
    a1: Vec<f32>,
    l: Vec<f32>,
    r: Vec<f32>,
    nl: Vec<f32>,
    nr: Vec<f32>,
    pub sound_pick: SoundPick,
    dual: usize,
    pub sound_now: &'static str,
    // output
    frame_n: u64,
    every: u64,
    ttx_seen: BTreeMap<u16, u64>,
    caption: String,
    wss: Option<u8>,
    level_db: f32,
    table_t: f64,
    t: f64,
    decodes: u64,
}

impl AtvRx {
    pub fn new(id: ModeId, fs: f64) -> AtvRx {
        let sys = Sys::G;
        let fmt = Format::new(sys, Colour::Pal).expect("format");
        let mut r = AtvRx {
            id,
            fs,
            sys_set: None,
            sys,
            fmt: fmt.clone(),
            found: None,
            search: Search::default(),
            searching: true,
            lost_time: 0.0,
            nco: num_complex::Complex::new(1.0, 0.0),
            step: num_complex::Complex::new(1.0, 0.0),
            w: 0.0,
            w0: 0.0,
            acc: Complex32::new(0.0, 0.0),
            acc_n: 0,
            renorm: 0,
            lock_err: 1.0,
            nyq: Nyquist::new(fs, 0.75e6, 5e6, None),
            y: Vec::new(),
            v: Vec::new(),
            scratch: Vec::new(),
            video: VideoDecoder::new(fs),
            fm: FmChain::new(fs, 5.5e6),
            a2: A2Rx::new(fs, 5.5e6),
            nicam: NicamRx::new(fs, NICAM_SPACING_MHZ * 1e6, false),
            a1: Vec::new(),
            l: Vec::new(),
            r: Vec::new(),
            nl: Vec::new(),
            nr: Vec::new(),
            sound_pick: SoundPick::Auto,
            dual: 0,
            sound_now: "",
            frame_n: 0,
            every: 3,
            ttx_seen: BTreeMap::new(),
            caption: String::new(),
            wss: None,
            level_db: -120.0,
            table_t: 0.0,
            t: 0.0,
            decodes: 0,
        };
        r.apply_system(sys, None);
        r
    }

    /// Sets the system (the vision and sound chains follow).
    fn apply_system(&mut self, sys: Sys, spacing: Option<f64>) {
        self.sys = sys;
        let colour = Format::default_colour(sys);
        self.fmt = Format::new(sys, colour)
            .or_else(|| Format::new(sys, Colour::Mono))
            .expect("format");
        let f = &self.fmt;
        let trap = (f.sound_spacing_mhz * 1e6 < self.fs / 2.0).then_some(f.sound_spacing_mhz * 1e6);
        self.nyq = Nyquist::new(self.fs, f.vestigial_mhz * 1e6, f.video_bw_mhz * 1e6, trap);
        self.video.sys_hint = sys;
        self.video.polarity = if f.positive { 1.0 } else { -1.0 };
        self.video
            .set_allow_flip(self.sys_set.is_none() && spacing == Some(6.5));
        let sp = f.sound_spacing_mhz * 1e6;
        self.fm.set_carrier(sp);
        self.fm
            .set_system(f.sound_dev_khz, f.pre_emph_us, f.am_sound);
        self.fm.reset();
        self.a2.set_carrier1(sp);
        self.a2.reset();
        let wide = sys == Sys::I;
        let ns = if wide {
            NICAM_SPACING_I_MHZ
        } else {
            NICAM_SPACING_MHZ
        } * 1e6;
        self.nicam.set_carrier(ns, wide);
        self.nicam.reset();
    }

    /// Changes the system without touching the picture chain (it found the
    /// polarity itself).
    fn switch_sound_system(&mut self, sys: Sys) {
        self.sys = sys;
        let colour = Format::default_colour(sys);
        self.fmt = Format::new(sys, colour)
            .or_else(|| Format::new(sys, Colour::Mono))
            .expect("format");
        self.video.sys_hint = sys;
        let f = &self.fmt;
        self.fm
            .set_system(f.sound_dev_khz, f.pre_emph_us, f.am_sound);
        self.fm.reset();
        self.a2.reset();
        self.nicam.reset();
    }

    fn start_search(&mut self) {
        self.searching = true;
        self.search = Search::default();
        self.found = None;
        self.lost_time = 0.0;
    }

    fn found(&mut self, f: Found) {
        // the system: set, or from the sound spacing
        let sys = match (self.sys_set, f.spacing_mhz) {
            (Some(s), _) => s,
            (None, Some(sp)) if (sp - 4.5).abs() < 0.01 => Sys::M,
            (None, Some(sp)) if (sp - 6.0).abs() < 0.01 => Sys::I,
            (None, Some(sp)) if (sp - 6.5).abs() < 0.01 => Sys::DK,
            (None, _) => Sys::G,
        };
        self.apply_system(sys, f.spacing_mhz);
        self.w0 = 2.0 * PI * f.vision_hz / self.fs;
        self.w = self.w0;
        self.step = num_complex::Complex::from_polar(1.0, -self.w);
        self.found = Some(f);
        self.searching = false;
        self.lost_time = 0.0;
        self.lock_err = 1.0;
        self.nyq.reset();
        self.video.reset();
        self.video.polarity = if self.fmt.positive { 1.0 } else { -1.0 };
    }

    /// The vision carrier to 0 Hz with the carrier loop.
    fn mix(&mut self, x: &[Complex32]) {
        self.y.clear();
        let blk = 256usize;
        for &z in x {
            let m = Complex32::new(self.nco.re as f32, self.nco.im as f32);
            let y = z * m;
            self.y.push(y);
            self.nco *= self.step;
            self.acc += y;
            self.acc_n += 1;
            if self.acc_n == blk {
                let a = self.acc;
                let e = if a.norm_sqr() > 0.0 {
                    a.im.atan2(a.re) as f64
                } else {
                    0.0
                };
                // phase step and frequency
                let kp = 0.2;
                let ki = 0.004;
                self.w += ki * e / blk as f64;
                let lim = 2.0 * PI * 30e3 / self.fs;
                self.w = self.w.clamp(self.w0 - lim, self.w0 + lim);
                self.nco *= num_complex::Complex::from_polar(1.0, -kp * e);
                self.step = num_complex::Complex::from_polar(1.0, -self.w);
                self.lock_err += 0.02 * ((e.abs() as f32) - self.lock_err);
                self.acc = Complex32::new(0.0, 0.0);
                self.acc_n = 0;
                self.renorm += 1;
                if self.renorm >= 16 {
                    self.nco /= self.nco.norm().max(1e-12);
                    self.renorm = 0;
                }
            }
        }
    }

    fn sound(&mut self, out: &mut RxOutput) {
        self.a1.clear();
        let y = std::mem::take(&mut self.y);
        self.fm.process(&y, &mut self.a1);
        self.l.clear();
        self.r.clear();
        let fm_ok = self.fm.level_db > -90.0;
        let a2_on = !self.fmt.am_sound
            && self.sound_pick != SoundPick::Mono
            && self.sound_pick != SoundPick::Nicam;
        if a2_on {
            self.a2
                .process(&y, &self.a1, self.dual, &mut self.l, &mut self.r);
        }
        self.nl.clear();
        self.nr.clear();
        let nicam_on = self.sound_pick != SoundPick::Mono && self.sound_pick != SoundPick::A2;
        if nicam_on {
            self.nicam
                .process(&y, self.dual, &mut self.nl, &mut self.nr);
        }
        self.y = y;
        let (l, r, what): (&[f32], &[f32], &'static str) = if nicam_on && self.nicam.audio_valid() {
            (
                &self.nl,
                &self.nr,
                if self.nicam.st.mode == 0 {
                    "NICAM stereo"
                } else {
                    "NICAM"
                },
            )
        } else if a2_on && self.a2.carrier2 && self.a2.mode >= 0 && !self.l.is_empty() {
            (
                &self.l,
                &self.r,
                ["A2 mono", "A2 stereo", "A2 dual"][self.a2.mode.clamp(0, 2) as usize],
            )
        } else if fm_ok {
            (
                &self.a1,
                &self.a1,
                if self.fmt.am_sound {
                    "AM mono"
                } else {
                    "FM mono"
                },
            )
        } else {
            (&[], &[], "")
        };
        self.sound_now = what;
        let n = l.len().min(r.len());
        if n > 0 {
            let mut s = Vec::with_capacity(2 * n);
            for i in 0..n {
                s.push(l[i].clamp(-1.0, 1.0));
                s.push(r[i].clamp(-1.0, 1.0));
            }
            out.audio = Some(AudioBlock {
                rate: 48_000,
                channels: 2,
                samples: s,
            });
        }
    }

    fn outputs(&mut self, out: &mut RxOutput) {
        let ev = self.video.take_events();
        let info = self.video.info();
        if self.sys_set.is_none() && info.field_locked {
            // 6.5 MHz sound: D/K (negative) or L (positive, AM sound)
            let sp = self.found.and_then(|f| f.spacing_mhz);
            if sp == Some(6.5) && info.positive != self.fmt.positive {
                let s = if info.positive { Sys::L } else { Sys::DK };
                self.switch_sound_system(s);
            }
        }
        for (rgba, w, h) in ev.frames {
            self.frame_n += 1;
            if !self.frame_n.is_multiple_of(self.every) {
                continue;
            }
            let aspect = match self.wss {
                Some(a) if matches!(a & 7, 1 | 2 | 4 | 7) => 16.0 / 9.0,
                _ => 4.0 / 3.0,
            };
            out.images
                .push(picture("video", &info.colour, w, h, &rgba, 960, aspect));
        }
        if let Some(a) = ev.wss {
            self.wss = Some(a);
            self.decodes += 1;
            out.decodes.push(
                Decode::new(self.id, format!("WSS: {}", super::vbi::wss_aspect_name(a)))
                    .field("aspect", super::vbi::wss_aspect_name(a))
                    .field("bits", format!("{a:04b}")),
            );
        }
        // teletext pages
        for p in self.video.ttx.pages() {
            if let Some(pg) = self.video.ttx.page(p, None) {
                if !pg.complete {
                    continue;
                }
                let seen = self.ttx_seen.get(&p).copied();
                if seen != Some(pg.version) {
                    if self.ttx_seen.len() < 2000 {
                        self.ttx_seen.insert(p, pg.version);
                    }
                    let text = pg.text();
                    if seen.is_none() {
                        self.decodes += 1;
                        let title = text.lines().next().unwrap_or("").trim().to_owned();
                        out.decodes.push(
                            Decode::new(self.id, format!("Teletext P{p}: {title}"))
                                .field("page", p.to_string())
                                .field("subcode", pg.subcode),
                        );
                    }
                    out.text.push(TextOut {
                        channel: format!("teletext P{p}"),
                        text,
                    });
                }
            }
        }
        // captions
        if !ev.caption_pairs.is_empty() {
            let c = self.video.captions.at(self.video.t_sec);
            if c != self.caption {
                if !c.trim().is_empty() {
                    self.decodes += 1;
                    out.decodes.push(Decode::new(
                        self.id,
                        format!("Caption: {}", c.replace('\n', " / ")),
                    ));
                    out.text.push(TextOut {
                        channel: "captions".into(),
                        text: format!("{c}\n"),
                    });
                }
                self.caption = c;
            }
        }
        if self.t - self.table_t > 1.0 {
            self.table_t = self.t;
            let ns = &self.nicam.st;
            let mut rows = vec![
                vec!["System".into(), info.colour.clone()],
                vec![
                    "Line lock".into(),
                    format!(
                        "{} ({:.0} % of syncs)",
                        info.line_locked,
                        info.sync_quality * 100.0
                    ),
                ],
                vec!["Line rate".into(), format!("{:.2} Hz", info.line_hz)],
                vec!["Video SNR".into(), format!("{:.1} dB", info.snr_db)],
                vec![
                    "Colour".into(),
                    format!("{} (burst {:.2})", info.colour_on, info.burst_level),
                ],
                vec![
                    "Modulation".into(),
                    if info.positive {
                        "positive"
                    } else {
                        "negative"
                    }
                    .into(),
                ],
                vec!["Sound".into(), self.sound_now.into()],
                vec![
                    "Sound carrier".into(),
                    format!("{:.1} dBFS", self.fm.level_db),
                ],
                vec![
                    "NICAM".into(),
                    format!(
                        "lock {} mode {} frames {} parity errors {}",
                        ns.locked, ns.mode, ns.frames, ns.parity_bad
                    ),
                ],
                vec![
                    "A2".into(),
                    format!(
                        "carrier {} mode {} pilot {:.1} dB",
                        self.a2.carrier2, self.a2.mode, self.a2.pilot_db
                    ),
                ],
                vec!["Teletext packets".into(), info.ttx_packets.to_string()],
            ];
            if let Some(f) = self.found {
                rows.push(vec![
                    "Vision carrier".into(),
                    format!(
                        "{:+.1} kHz (expected {:+.1} kHz)",
                        (f.vision_hz + (self.w - self.w0) * self.fs / (2.0 * PI)) / 1e3,
                        self.fmt.vision_offset_hz() / 1e3
                    ),
                ]);
            }
            out.tables.push(TableOut {
                key: "atv".into(),
                title: "Analog TV".into(),
                columns: vec!["Item".into(), "Value".into()],
                rows,
            });
        }
    }

    fn spacings(&self) -> Vec<f64> {
        match self.sys_set {
            Some(s) => vec![Format::new(s, Colour::Mono).map_or(5.5, |f| f.sound_spacing_mhz)],
            None => SPACINGS_MHZ.to_vec(),
        }
    }
}

impl Receiver for AtvRx {
    fn mode(&self) -> ModeId {
        self.id
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let mut scratch = std::mem::take(&mut self.scratch);
        let x: &[Complex32] = if sanitize(iq, &mut scratch) {
            &scratch
        } else {
            iq
        };
        let lv = power_db(x);
        self.level_db += 0.1 * (lv - self.level_db);
        self.t += x.len() as f64 / self.fs;
        if self.searching {
            if let Some(p) = self.search.feed(x) {
                let (lo, hi) = (-self.fs * 0.45, self.fs * 0.2);
                if let Some(f) = find_carriers(&p, self.fs, lo, hi, &self.spacings()) {
                    self.found(f);
                }
            }
            self.scratch = scratch;
            return;
        }
        self.mix(x);
        self.scratch = scratch;
        self.v.clear();
        let mut v = std::mem::take(&mut self.v);
        let y = std::mem::take(&mut self.y);
        self.nyq.process(&y, &mut v);
        self.y = y;
        self.video.process(&v);
        self.v = v;
        self.sound(out);
        self.outputs(out);
        // lost: search again
        let info = self.video.info();
        if info.line_locked {
            self.lost_time = 0.0;
        } else {
            self.lost_time += iq.len() as f64 / self.fs;
            if self.lost_time > 1.0 {
                self.start_search();
            }
        }
    }

    fn status(&self) -> RxStatus {
        let i = self.video.info();
        let mut text = if self.searching {
            "searching for a vision carrier".to_owned()
        } else if !i.line_locked {
            "no line sync".to_owned()
        } else {
            format!(
                "{} {}",
                i.colour,
                if i.colour_on { "colour" } else { "no colour" }
            )
        };
        if !self.sound_now.is_empty() {
            text.push_str(", ");
            text.push_str(self.sound_now);
        }
        if i.ttx_packets > 0 {
            text.push_str(&format!(", teletext {} pages", self.ttx_seen.len()));
        }
        RxStatus {
            locked: i.line_locked && i.field_locked,
            level_db: self.level_db,
            snr_db: i.line_locked.then_some(i.snr_db),
            text,
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        self.video.reset();
        self.fm.reset();
        self.a2.reset();
        self.nicam.reset();
        self.nyq.reset();
        self.ttx_seen.clear();
        self.caption.clear();
        self.wss = None;
        self.start_search();
    }

    fn params(&self) -> Vec<Param> {
        let mut sys: Vec<&str> = vec!["Auto"];
        sys.extend(ALL_SYS.iter().map(|&s| sys_label(s)));
        let sys_v = self.sys_set.map_or("Auto", sys_label);
        let col = match self.video.colour_mode {
            ColourMode::Auto => "Auto",
            ColourMode::Pal => "PAL",
            ColourMode::Ntsc => "NTSC",
            ColourMode::Secam => "SECAM",
            ColourMode::Mono => "Mono",
        };
        let snd = match self.sound_pick {
            SoundPick::Auto => "Auto",
            SoundPick::Mono => "Mono",
            SoundPick::A2 => "A2",
            SoundPick::Nicam => "NICAM",
        };
        vec![
            Param::choice("system", "System", sys_v, &sys),
            Param::choice(
                "colour",
                "Colour",
                col,
                &["Auto", "PAL", "NTSC", "SECAM", "Mono"],
            ),
            Param::float(
                "saturation",
                "Saturation",
                self.video.saturation as f64,
                0.0,
                3.0,
            ),
            Param::float(
                "hue",
                "Hue (degrees)",
                self.video.hue_deg as f64,
                -180.0,
                180.0,
            ),
            Param::choice("sound", "Sound", snd, &["Auto", "Mono", "A2", "NICAM"]),
            Param::choice(
                "dual",
                "Dual sound",
                if self.dual == 0 { "A" } else { "B" },
                &["A", "B"],
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        if let Some(p) = self.params().into_iter().find(|p| p.key == key) {
            p.kind.check(value)?;
        } else {
            return Err(Error::Unsupported(format!("no setting \"{key}\"")));
        }
        match key {
            "system" => {
                self.sys_set = sys_of_label(value);
                self.reset();
            }
            "colour" => {
                self.video.colour_mode = match value {
                    "PAL" => ColourMode::Pal,
                    "NTSC" => ColourMode::Ntsc,
                    "SECAM" => ColourMode::Secam,
                    "Mono" => ColourMode::Mono,
                    _ => ColourMode::Auto,
                };
                self.video.colour_changed();
            }
            "saturation" => self.video.saturation = value.trim().parse().unwrap_or(1.0),
            "hue" => self.video.hue_deg = value.trim().parse().unwrap_or(0.0),
            "sound" => {
                self.sound_pick = match value {
                    "Mono" => SoundPick::Mono,
                    "A2" => SoundPick::A2,
                    "NICAM" => SoundPick::Nicam,
                    _ => SoundPick::Auto,
                }
            }
            "dual" => self.dual = usize::from(value == "B"),
            _ => {}
        }
        Ok(())
    }
}

#[cfg(test)]
pub mod tests {
    use super::*;
    use crate::atv::card::Pattern;
    use crate::atv::tx::{AtvGen, AtvGenConfig, Sound2};
    use crate::atv::video::tests::bar_error;
    use onair_core::{Generator, ImageOut};

    pub struct Run {
        pub rx: AtvRx,
        pub images: Vec<ImageOut>,
        pub decodes: Vec<String>,
        pub left: Vec<f32>,
        pub right: Vec<f32>,
    }

    pub fn run(cfg: AtvGenConfig, secs: f64, block: usize) -> Run {
        let fs = cfg.rate;
        let mut g = AtvGen::new(ModeId("analog_tv"), cfg).unwrap();
        let mut rx = AtvRx::new(ModeId("analog_tv"), fs);
        let mut buf = vec![Complex32::new(0.0, 0.0); block];
        let mut out = RxOutput::default();
        let mut r = Run {
            rx: AtvRx::new(ModeId("analog_tv"), fs),
            images: Vec::new(),
            decodes: Vec::new(),
            left: Vec::new(),
            right: Vec::new(),
        };
        let mut n = 0;
        while (n as f64) < secs * fs {
            g.generate(&mut buf);
            out.clear();
            rx.process(&buf, &mut out);
            r.images.append(&mut out.images);
            r.decodes
                .extend(out.decodes.iter().map(|d| d.summary.clone()));
            if let Some(a) = out.audio.take() {
                assert_eq!(a.channels, 2);
                for c in a.samples.chunks(2) {
                    r.left.push(c[0]);
                    r.right.push(c[1]);
                }
            }
            n += block;
        }
        r.rx = rx;
        r
    }

    /// Amplitude of a tone in the last half second of 48 kHz audio.
    pub fn tone(x: &[f32], f: f64) -> f64 {
        let x = &x[x.len().saturating_sub(24_000)..];
        if x.is_empty() {
            return 0.0;
        }
        let w = 2.0 * PI * f / 48_000.0;
        let (mut re, mut im) = (0.0, 0.0);
        for (i, &v) in x.iter().enumerate() {
            re += v as f64 * (w * i as f64).cos();
            im += v as f64 * (w * i as f64).sin();
        }
        2.0 * re.hypot(im) / x.len() as f64
    }

    fn last_bars(r: &Run) -> f32 {
        let im = r.images.last().expect("a picture");
        assert!(im.is_valid() && im.width <= 960);
        bar_error(&im.rgba, im.width as usize, im.height as usize)
    }

    fn has(r: &Run, s: &str) -> bool {
        r.decodes.iter().any(|d| d.contains(s))
    }

    #[test]
    fn pal_bg_nicam_teletext_cnr30() {
        let cfg = AtvGenConfig {
            cnr_db: 30.0,
            teletext: true,
            wss: Some(8),
            sound2: Sound2::NicamStereo,
            ..Default::default()
        };
        let r = run(cfg, 0.8, 4096);
        let i = r.rx.video.info();
        assert!(i.line_locked && i.field_locked && i.lines == 625, "{i:?}");
        assert_eq!(i.colour, "PAL B/G 625/50");
        let e = last_bars(&r);
        assert!(e < 6.0, "bar error {e}");
        assert!(has(&r, "Teletext P100: ONAIR TELETEXT"), "{:?}", r.decodes);
        assert!(has(&r, "Teletext P101"));
        assert!(has(&r, "WSS: box 14:9 centre"));
        assert_eq!(r.rx.sound_now, "NICAM stereo");
        let (l1, l15, r1, r15) = (
            tone(&r.left, 1000.0),
            tone(&r.left, 1500.0),
            tone(&r.right, 1000.0),
            tone(&r.right, 1500.0),
        );
        assert!(
            l1 > 0.1 && l15 < 0.02 && r15 > 0.1 && r1 < 0.02,
            "{l1} {l15} {r1} {r15}"
        );
        // pictures at most about 10 per second
        assert!(r.images.len() <= 8, "{}", r.images.len());
        let st = r.rx.status();
        assert!(st.locked && st.snr_db.unwrap_or(0.0) > 20.0, "{st:?}");
    }

    #[test]
    fn ntsc_m_captions_fm_cnr30() {
        let cfg = AtvGenConfig {
            sys: Sys::M,
            colour: Colour::Ntsc,
            cnr_db: 30.0,
            captions: true,
            sound: 1,
            ..Default::default()
        };
        let r = run(cfg, 0.8, 4096);
        let i = r.rx.video.info();
        assert!(i.line_locked && i.lines == 525, "{i:?}");
        assert_eq!(i.colour, "NTSC M 525/59.94");
        let e = last_bars(&r);
        assert!(e < 8.0, "bar error {e}");
        assert!(has(&r, "Caption: ONAIR CAPTION 1"), "{:?}", r.decodes);
        assert_eq!(r.rx.sound_now, "FM mono");
        let t = tone(&r.left, 1000.0);
        assert!(t > 0.2, "{t}");
    }

    #[test]
    fn secam_l_positive_am_sound() {
        let cfg = AtvGenConfig {
            sys: Sys::L,
            colour: Colour::Secam,
            cnr_db: 35.0,
            sound: 1,
            ..Default::default()
        };
        let r = run(cfg, 0.8, 4096);
        let i = r.rx.video.info();
        assert!(i.line_locked && i.positive, "{i:?}");
        assert_eq!(i.colour, "SECAM L 625/50");
        let e = last_bars(&r);
        assert!(e < 8.0, "bar error {e}");
        assert_eq!(r.rx.sound_now, "AM mono");
        let t = tone(&r.left, 1000.0);
        assert!(t > 0.2, "{t}");
    }

    #[test]
    fn pal_dk_a2_frequency_and_clock_offset() {
        let cfg = AtvGenConfig {
            sys: Sys::DK,
            cnr_db: 35.0,
            cfo_hz: 150e3,
            sro_ppm: 40.0,
            sound2: Sound2::A2Stereo,
            ..Default::default()
        };
        let r = run(cfg, 1.0, 4096);
        let i = r.rx.video.info();
        assert!(i.line_locked && !i.positive, "{i:?}");
        assert_eq!(i.colour, "PAL D/K 625/50");
        let e = last_bars(&r);
        assert!(e < 6.0, "bar error {e}");
        assert_eq!(r.rx.sound_now, "A2 stereo");
        let (l1, r15) = (tone(&r.left, 1000.0), tone(&r.right, 1500.0));
        assert!(
            l1 > 3.0 * tone(&r.left, 1500.0) && r15 > 3.0 * tone(&r.right, 1000.0),
            "{l1} {r15}"
        );
    }

    #[test]
    fn locks_at_cnr_20() {
        let cfg = AtvGenConfig {
            sys: Sys::I,
            cnr_db: 20.0,
            pattern: Pattern::Bars,
            ..Default::default()
        };
        let r = run(cfg, 0.6, 4096);
        let i = r.rx.video.info();
        assert!(i.line_locked && i.colour_on, "{i:?}");
        let e = last_bars(&r);
        assert!(e < 20.0, "bar error {e}");
    }

    #[test]
    fn block_sizes_give_the_same_decodes() {
        let mut sets = Vec::new();
        for b in [1usize, 37, 4096] {
            let cfg = AtvGenConfig {
                sys: Sys::I,
                teletext: true,
                wss: Some(3),
                ..Default::default()
            };
            let r = run(cfg, 0.35, b);
            let mut d = r.decodes.clone();
            d.sort();
            sets.push(d);
        }
        assert!(
            sets[0].iter().any(|d| d.starts_with("Teletext P100")),
            "{:?}",
            sets[0]
        );
        assert_eq!(sets[0], sets[1]);
        assert_eq!(sets[1], sets[2]);
    }

    #[test]
    fn bad_input_does_not_panic() {
        let mut rx = AtvRx::new(ModeId("analog_tv"), 10e6);
        let mut out = RxOutput::default();
        rx.process(&[], &mut out);
        let mut rng = crate::util::Prng::new(9);
        let mut v = vec![Complex32::new(0.0, 0.0); 100_000];
        for _ in 0..8 {
            rng.add_noise(&mut v, 1.0);
            rx.process(&v, &mut out);
        }
        let nan = vec![Complex32::new(f32::NAN, f32::INFINITY); 70_000];
        rx.process(&nan, &mut out);
        let big = vec![Complex32::new(1e30, -1e30); 70_000];
        rx.process(&big, &mut out);
        assert!(!rx.status().locked);
        for p in rx.params() {
            assert!(rx.set_param(&p.key, &p.value).is_ok());
        }
        assert!(rx.set_param("system", "nonsense").is_err());
        assert!(rx.set_param("system", "M").is_ok());
        rx.process(&v, &mut out);
    }

    #[test]
    fn vsb_chain_is_flat() {
        let fs: f64 = 10e6;
        let fmt = Format::new(Sys::G, Colour::Pal).unwrap();
        let g = AtvGen::new(ModeId("x"), AtvGenConfig::default()).unwrap();
        let vsb = g.vsb_taps();
        let mut ny = Nyquist::new(fs, fmt.vestigial_mhz * 1e6, fmt.video_bw_mhz * 1e6, None);
        for fm in [0.2, 0.6, 0.9, 1.5, 3.0, 4.0, 4.43] {
            let n = 3000;
            let e: Vec<f32> = (0..n)
                .map(|i| 1.0 + 0.1 * (2.0 * PI * fm * 1e6 * i as f64 / fs).cos() as f32)
                .collect();
            let y: Vec<Complex32> = (0..n)
                .map(|i| {
                    let mut z = Complex32::new(0.0, 0.0);
                    for (k, c) in vsb.iter().enumerate() {
                        let j = i as i64 - (vsb.len() - 1 - k) as i64;
                        if j >= 0 {
                            z += c * e[j as usize];
                        }
                    }
                    z
                })
                .collect();
            let mut v = Vec::new();
            ny.reset();
            ny.process(&y, &mut v);
            let s = &v[500..];
            let m = s.iter().sum::<f32>() / s.len() as f32;
            let a = (2.0 * s.iter().map(|x| (x - m) * (x - m)).sum::<f32>() / s.len() as f32)
                .sqrt()
                / 0.1;
            assert!((a - 1.0).abs() < 0.05, "{fm} MHz: {a}");
        }
    }
}
