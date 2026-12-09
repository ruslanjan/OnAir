// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Receiver frequency self-calibration: measure the oscillator error of the
//! radio (ppm) against references of known frequency, and give the number
//! for the "ppm" setting of the radio.
//!
//! Sign: a positive ppm means that the clock of the radio runs fast, and a
//! signal shows below its true frequency. One oscillator sets the LO and the
//! sample clock, thus a tone of true frequency `fnom` shows at
//! `fnom / (1 + ppm 1e-6)`: `ppm = (fnom / measured - 1) * 1e6`.
//!
//! Parts: [`ToneMeter`] (a steady carrier in IQ), [`FmPilotMeter`] (the 19 kHz
//! stereo pilot of an FM station), [`from_freq_error`] (an error that another
//! decoder measured), [`combine`], [`Store`] (history per radio serial),
//! [`Wizard`] (the stages of the dialog), [`LiveCal`] (the live feed), and the
//! helpers of the calibration dialog: [`fit_tone_by_phase`], [`PpmAverager`],
//! [`check_ppm`], [`quick_check`], [`DriftTrack`] and the reference lists.

use crate::util::{Cf, fft};
use num_complex::Complex64 as Cd;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::f64::consts::PI;

fn wrap_pi(mut x: f64) -> f64 {
    if !x.is_finite() {
        return 0.0;
    }
    x -= 2.0 * PI * (x / (2.0 * PI)).round();
    x
}

/// One measurement of the clock error.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Estimate {
    pub valid: bool,
    /// The error of the radio (positive: the clock is fast).
    pub ppm: f64,
    /// 1-sigma of `ppm` (without the error of the reference itself).
    pub sigma_ppm: f64,
    /// Signal time used.
    pub seconds: f64,
    /// Tone power against the noise in the block bandwidth (rough).
    pub snr_db: f64,
    /// Which reference.
    pub source: String,
}

// ------------------------------------------------------------------ ToneMeter

/// A steady tone in IQ (or in a real signal). `expected_hz`: where the tone
/// is in the baseband for a perfect clock (nominal - centre); `center_hz`:
/// the tuning of the radio; `search_ppm`: the largest error to look for.
#[derive(Debug, Clone)]
pub struct ToneMeter {
    fs: f64,
    exp: f64,
    ctr: f64,
    nom: f64,
    search_ppm: f64,
    dec: usize,
    fsd: f64,
    block_sec: f64,
    block_len: usize,
    acq_len: usize,
    up_acc: Cd,
    down_acc: Cd,
    prev_down: Cd,
    rot: Cd,
    step_rot: Cd,
    dec_n: usize,
    have_first: bool,
    mix_n: u64,
    mix_step: f64,
    ph: f64,
    seconds: f64,
    acquired: bool,
    fine: f64,
    acq: Vec<Cd>,
    blk: Cd,
    blk_n: usize,
    z: Vec<Cd>,
}

/// The most block sums that a meter keeps (at 50 ms a block: about 14 hours).
const MAX_BLOCKS: usize = 1 << 20;

impl ToneMeter {
    pub fn new(fs: f64, expected_hz: f64, center_hz: f64, search_ppm: f64) -> ToneMeter {
        let fs = if fs.is_finite() && fs > 0.0 { fs } else { 1.0 };
        let nom = expected_hz + center_hz;
        let win = search_ppm.abs() * 1e-6 * nom.abs() * 1.5 + 60.0;
        let dec = ((fs / (2.4 * win)).floor() as usize).max(1);
        let fsd = fs / dec as f64;
        let block_len = ((0.05 * fsd).round() as usize).max(1);
        let mix_step = 2.0 * PI * expected_hz / fs;
        ToneMeter {
            fs,
            exp: expected_hz,
            ctr: center_hz,
            nom,
            search_ppm: search_ppm.abs(),
            dec,
            fsd,
            block_sec: block_len as f64 / fsd,
            block_len,
            acq_len: ((0.5 * fsd).ceil() as usize).max(64),
            up_acc: Cd::default(),
            down_acc: Cd::default(),
            prev_down: Cd::default(),
            rot: Cd::new(1.0, 0.0),
            step_rot: Cd::from_polar(1.0, -mix_step),
            dec_n: 0,
            have_first: false,
            mix_n: 0,
            mix_step,
            ph: 0.0,
            seconds: 0.0,
            acquired: false,
            fine: 0.0,
            acq: Vec::new(),
            blk: Cd::default(),
            blk_n: 0,
            z: Vec::new(),
        }
    }

    pub fn seconds(&self) -> f64 {
        self.seconds
    }
    pub fn acquired(&self) -> bool {
        self.acquired
    }
    pub fn rate(&self) -> f64 {
        self.fs
    }

    /// A real signal (demodulated audio or FM MPX).
    pub fn push_real(&mut self, x: &[f32]) {
        let t: Vec<Cf> = x.iter().map(|&r| Cf::new(r, 0.0)).collect();
        self.push(&t);
    }

    pub fn push(&mut self, x: &[Cf]) {
        // Mix by -expected, then a triangular (sinc^2) low pass of length
        // 2 dec with a hop of dec.
        for v in x {
            let (re, im) = if v.re.is_finite() && v.im.is_finite() {
                (v.re as f64, v.im as f64)
            } else {
                (0.0, 0.0)
            };
            if self.mix_n & 1023 == 0 {
                self.rot = Cd::from_polar(1.0, -self.mix_step * self.mix_n as f64);
            }
            let m = Cd::new(re, im) * self.rot;
            self.rot *= self.step_rot;
            self.mix_n += 1;
            let up = (self.dec_n + 1) as f64 / (self.dec + 1) as f64;
            self.up_acc += m * up;
            self.down_acc += m * (1.0 - up);
            self.dec_n += 1;
            if self.dec_n >= self.dec {
                let out = (self.up_acc + self.prev_down) / self.dec as f64;
                let first = !self.have_first;
                self.prev_down = self.down_acc;
                self.up_acc = Cd::default();
                self.down_acc = Cd::default();
                self.dec_n = 0;
                self.have_first = true;
                if !first {
                    self.process(out);
                }
            }
        }
    }

    fn process(&mut self, d: Cd) {
        self.seconds += 1.0 / self.fsd;
        if !self.acquired {
            self.acq.push(d);
            if self.acq.len() >= self.acq_len {
                self.acquire();
            }
            return;
        }
        self.track(d);
    }

    fn acquire(&mut self) {
        let m = self.acq.len();
        let n = (m * 4).next_power_of_two();
        let mut a = vec![Cd::default(); n];
        for (i, v) in self.acq.iter().enumerate() {
            a[i] = v * (0.5 - 0.5 * (2.0 * PI * i as f64 / m as f64).cos());
        }
        fft(&mut a, false);
        let bin = self.fsd / n as f64;
        let lim = (self.fsd / 2.0 - bin)
            .min(self.search_ppm * 1e-6 * self.nom.abs() * 1.5 + 40.0)
            .max(0.0);
        let kl = (lim / bin).floor() as i64;
        let ni = n as i64;
        let at = |k: i64| a[(((k % ni) + ni) % ni) as usize].norm_sqr();
        let (mut best, mut bk) = (-1.0, 0i64);
        for k in -kl..=kl {
            let p = at(k);
            if p > best {
                best = p;
                bk = k;
            }
        }
        let l = (at(bk - 1) + 1e-300).ln();
        let c = (best + 1e-300).ln();
        let r = (at(bk + 1) + 1e-300).ln();
        let den = l - 2.0 * c + r;
        let frac = if den < 0.0 {
            (0.5 * (l - r) / den).clamp(-0.5, 0.5)
        } else {
            0.0
        };
        self.fine = (bk as f64 + frac) * bin;
        self.acquired = true;
        self.ph = 0.0;
        let keep = std::mem::take(&mut self.acq);
        for d in keep {
            self.track(d);
        }
    }

    fn track(&mut self, d: Cd) {
        self.blk += d * Cd::from_polar(1.0, -self.ph);
        self.ph += 2.0 * PI * self.fine / self.fsd;
        if self.ph > 2.0 * PI {
            self.ph -= 2.0 * PI;
        } else if self.ph < -2.0 * PI {
            self.ph += 2.0 * PI;
        }
        self.blk_n += 1;
        if self.blk_n >= self.block_len {
            if self.z.len() < MAX_BLOCKS {
                self.z.push(self.blk);
            }
            self.blk = Cd::default();
            self.blk_n = 0;
        }
    }

    /// The estimate so far; valid after about a second of a clear tone.
    pub fn estimate(&self) -> Estimate {
        let mut e = Estimate {
            seconds: self.seconds,
            ..Default::default()
        };
        let k = self.z.len();
        if !self.acquired || k < 8 {
            return e;
        }
        // The phase of the block sums grows by 2 pi dF block_sec: unwrap and
        // fit a line.
        let mut ph = vec![0.0; k];
        ph[0] = self.z[0].arg();
        for i in 1..k {
            ph[i] = ph[i - 1] + wrap_pi(self.z[i].arg() - self.z[i - 1].arg());
        }
        let mx = (k - 1) as f64 / 2.0;
        let my = ph.iter().sum::<f64>() / k as f64;
        let (mut sxx, mut sxy) = (0.0, 0.0);
        for (i, p) in ph.iter().enumerate() {
            let dx = i as f64 - mx;
            sxx += dx * dx;
            sxy += dx * (p - my);
        }
        let slope = sxy / sxx;
        let ss: f64 = ph
            .iter()
            .enumerate()
            .map(|(i, p)| {
                let r = p - my - slope * (i as f64 - mx);
                r * r
            })
            .sum();
        let sphi = (ss / (k - 2) as f64).sqrt();
        if !(sphi <= 1.0) {
            return e; // no steady tone
        }
        let df = slope / (2.0 * PI * self.block_sec);
        let sig_f = (sphi / sxx.sqrt()) / (2.0 * PI * self.block_sec);
        let meas = self.ctr + self.exp + self.fine + df;
        if meas <= 0.0 || self.nom <= 0.0 {
            return e;
        }
        e.valid = true;
        e.ppm = (self.nom / meas - 1.0) * 1e6;
        e.sigma_ppm = sig_f / self.nom * 1e6;
        e.snr_db = 10.0 * (1.0 / (2.0 * (sphi * sphi).max(1e-9))).log10();
        e
    }
}

// ------------------------------------------------------------------ FM pilot

/// The 19 kHz stereo pilot of an FM station. Baseband IQ centred on the
/// station, at least 76 kHz.
#[derive(Debug, Clone)]
pub struct FmPilotMeter {
    tone: ToneMeter,
    fs: f64,
    prev: Cf,
}

impl FmPilotMeter {
    pub fn new(fs: f64) -> FmPilotMeter {
        FmPilotMeter {
            tone: ToneMeter::new(fs, 19000.0, 0.0, 100.0),
            fs,
            prev: Cf::new(1.0, 0.0),
        }
    }
    pub fn push(&mut self, x: &[Cf]) {
        let mut y = Vec::with_capacity(x.len());
        for &v in x {
            let v = if v.re.is_finite() && v.im.is_finite() {
                v
            } else {
                Cf::new(0.0, 0.0)
            };
            let p = v * self.prev.conj();
            y.push((p.im.atan2(p.re) as f64 * self.fs / (2.0 * PI)) as f32);
            self.prev = v;
        }
        self.tone.push_real(&y);
    }
    pub fn estimate(&self) -> Estimate {
        let mut e = self.tone.estimate();
        e.source = "FM stereo pilot".into();
        e
    }
}

// ------------------------------------------------------------------ other references

/// An error that another decoder measured: the carrier should be at
/// `nominal_hz` and is at `measured_hz` (both absolute), +- `sigma_hz`.
pub fn from_freq_error(
    source: &str,
    nominal_hz: f64,
    measured_hz: f64,
    sigma_hz: f64,
    seconds: f64,
) -> Estimate {
    let mut e = Estimate {
        source: source.into(),
        seconds,
        ..Default::default()
    };
    if !(nominal_hz > 0.0) || !(measured_hz > 0.0) {
        return e;
    }
    e.valid = true;
    e.ppm = (nominal_hz / measured_hz - 1.0) * 1e6;
    e.sigma_ppm = sigma_hz.abs() / nominal_hz * 1e6;
    e
}

/// A cell carrier on the 100 kHz raster at `center_hz`, found `cfo_hz` away.
/// The carriers of the operators are good to about 0.05 ppm. Not valid when
/// the offset is more than a clock error can give (60 ppm).
pub fn from_cell(center_hz: f64, cfo_hz: f64, sigma_hz: f64) -> Estimate {
    let mut e = from_freq_error(
        "cell carrier",
        center_hz,
        center_hz + cfo_hz,
        sigma_hz.max(0.05e-6 * center_hz),
        0.0,
    );
    if e.valid && e.ppm.abs() > 60.0 {
        e.valid = false;
    }
    e
}

/// GPS L1 C/A: the tracked carrier minus its predicted Doppler.
pub fn from_gps_carrier(residual_hz: f64, sigma_hz: f64) -> Estimate {
    let l1 = 1575.42e6;
    let mut e = from_freq_error(
        "GPS L1",
        l1,
        l1 + residual_hz,
        sigma_hz.max(0.05e-6 * l1),
        0.0,
    );
    if e.valid && e.ppm.abs() > 60.0 {
        e.valid = false;
    }
    e
}

/// Several estimates into one: from three estimates up, those further than
/// max(3 sigma, 0.3 ppm) from the median are dropped (a reference that is
/// off), the rest get a weight of 1 / sigma^2.
pub fn combine(v: &[Estimate]) -> Estimate {
    let ok: Vec<&Estimate> = v
        .iter()
        .filter(|e| e.valid && e.sigma_ppm >= 0.0 && e.ppm.is_finite())
        .collect();
    let mut r = Estimate::default();
    if ok.is_empty() {
        return r;
    }
    let mut p: Vec<f64> = ok.iter().map(|e| e.ppm).collect();
    p.sort_by(f64::total_cmp);
    let med = if p.len() % 2 == 1 {
        p[p.len() / 2]
    } else {
        0.5 * (p[p.len() / 2 - 1] + p[p.len() / 2])
    };
    let (mut sw, mut swp, mut secs, mut snr, mut used) = (0.0, 0.0, 0.0, -1e9f64, 0);
    let mut src = String::new();
    for e in &ok {
        if ok.len() >= 3 && (e.ppm - med).abs() > (3.0 * e.sigma_ppm).max(0.3) {
            continue;
        }
        let w = 1.0 / (e.sigma_ppm * e.sigma_ppm).max(1e-6);
        sw += w;
        swp += w * e.ppm;
        secs += e.seconds;
        snr = snr.max(e.snr_db);
        used += 1;
        if !e.source.is_empty() && !src.contains(&e.source) {
            if !src.is_empty() {
                src.push_str(", ");
            }
            src.push_str(&e.source);
        }
    }
    if used == 0 {
        return r;
    }
    r.valid = true;
    r.ppm = swp / sw;
    r.sigma_ppm = (1.0 / sw).sqrt();
    r.seconds = secs;
    r.snr_db = snr;
    r.source = src;
    r
}

fn atsc_lower_edge(ch: i32) -> f64 {
    match ch {
        2..=4 => 54e6 + (ch - 2) as f64 * 6e6,
        5 => 76e6,
        6 => 82e6,
        7..=13 => 174e6 + (ch - 7) as f64 * 6e6,
        14..=36 => 470e6 + (ch - 14) as f64 * 6e6,
        _ => 0.0,
    }
}

/// US ATSC channels 2..36: the pilot, 309.440559 kHz above the lower edge
/// (0 for other channels).
pub fn atsc_pilot_hz(ch: i32) -> f64 {
    let lo = atsc_lower_edge(ch);
    if lo > 0.0 { lo + 309_440.559 } else { 0.0 }
}

// ------------------------------------------------------------------ Store

/// One measurement in the history of a radio.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Entry {
    pub serial: String,
    pub utc: f64,
    pub ppm: f64,
    pub sigma_ppm: f64,
    /// -999: not known.
    pub temp_c: f64,
    pub source: String,
}

/// The history of each radio, as text lines (the same format as the C++
/// file: serial, utc, ppm, sigma, temperature, source; tab separated).
#[derive(Debug, Clone, Default)]
pub struct Store {
    e: Vec<Entry>,
}

fn clean(s: &str) -> String {
    s.replace(['\t', '\n', '\r'], " ")
}

impl Store {
    pub fn add(&mut self, e: Entry) {
        self.e.push(e);
    }
    pub fn len(&self) -> usize {
        self.e.len()
    }
    pub fn is_empty(&self) -> bool {
        self.e.is_empty()
    }
    /// Oldest first.
    pub fn history(&self, serial: &str) -> Vec<Entry> {
        let mut r: Vec<Entry> = self
            .e
            .iter()
            .filter(|e| e.serial == serial)
            .cloned()
            .collect();
        r.sort_by(|a, b| a.utc.total_cmp(&b.utc));
        r
    }
    pub fn latest(&self, serial: &str) -> Option<Entry> {
        self.history(serial).pop()
    }
    /// Warm-up drift: the slope of ppm against time (ppm per minute) over
    /// the measurements in the last `window_sec` before the newest one.
    /// None with fewer than 3 points or less than 30 s.
    pub fn drift(&self, serial: &str, window_sec: f64) -> Option<f64> {
        let h = self.history(serial);
        let t1 = h.last()?.utc;
        let w: Vec<&Entry> = h.iter().filter(|e| e.utc >= t1 - window_sec).collect();
        if w.len() < 3 || w[w.len() - 1].utc - w[0].utc < 30.0 {
            return None;
        }
        let n = w.len() as f64;
        let mt = w.iter().map(|e| e.utc).sum::<f64>() / n;
        let mp = w.iter().map(|e| e.ppm).sum::<f64>() / n;
        let (mut sxx, mut sxy) = (0.0, 0.0);
        for e in &w {
            sxx += (e.utc - mt) * (e.utc - mt);
            sxy += (e.utc - mt) * (e.ppm - mp);
        }
        (sxx > 0.0).then(|| sxy / sxx * 60.0)
    }
    /// The number to apply: the newest measurement, or the inverse-variance
    /// mean of the last hour when the clock has settled.
    pub fn value(&self, serial: &str) -> Option<f64> {
        let h = self.history(serial);
        let last = h.last()?;
        let settled = self.drift(serial, 3600.0).is_some_and(|d| d.abs() < 0.01);
        if !settled {
            return Some(last.ppm);
        }
        let (mut sw, mut swp) = (0.0, 0.0);
        for e in h.iter().filter(|e| e.utc >= last.utc - 3600.0) {
            let w = 1.0 / (e.sigma_ppm * e.sigma_ppm).max(1e-6);
            sw += w;
            swp += w * e.ppm;
        }
        Some(swp / sw)
    }
    pub fn to_text(&self) -> String {
        let mut r = String::from("# serial\tutc\tppm\tsigmaPpm\ttempC\tsource\n");
        for e in &self.e {
            r.push_str(&format!(
                "{}\t{:.0}\t{:.4}\t{:.4}\t{:.1}\t{}\n",
                clean(&e.serial),
                e.utc,
                e.ppm,
                e.sigma_ppm,
                e.temp_c,
                clean(&e.source)
            ));
        }
        r
    }
    /// Lines that do not parse are skipped.
    pub fn from_text(text: &str) -> Store {
        let mut s = Store::default();
        for line in text.lines() {
            if line.is_empty() || line.starts_with('#') {
                continue;
            }
            let c: Vec<&str> = line.split('\t').collect();
            if c.len() < 4 {
                continue;
            }
            let num = |s: &str| s.trim().parse::<f64>().unwrap_or(0.0);
            s.e.push(Entry {
                serial: c[0].into(),
                utc: num(c[1]),
                ppm: num(c[2]),
                sigma_ppm: num(c[3]),
                temp_c: c.get(4).map(|v| num(v)).unwrap_or(-999.0),
                source: c.get(5).map(|v| v.to_string()).unwrap_or_default(),
            });
        }
        s
    }
}

/// Put a ppm into the settings of a radio (key "ppm"; removed when 0 or out
/// of range), the format that the source reads.
pub fn apply_ppm(radio: &mut BTreeMap<String, String>, ppm: f64) {
    if !(ppm > -1000.0 && ppm < 1000.0) || ppm.abs() < 0.0005 {
        radio.remove("ppm");
        return;
    }
    // %.4g
    let digits = 4 - 1 - ppm.abs().log10().floor() as i32;
    let s = format!("{:.*}", digits.max(0) as usize, ppm);
    let s = if s.contains('.') {
        s.trim_end_matches('0').trim_end_matches('.').to_string()
    } else {
        s
    };
    radio.insert("ppm".into(), s);
}

// ------------------------------------------------------------------ LiveCal

/// The kind of live reference.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum LiveKind {
    /// An FM station: mixed to the centre, filtered to about 200 kHz, and
    /// the stereo pilot measured.
    FmStation,
    /// A steady carrier (an ATSC pilot, a beacon, a test oscillator).
    Carrier,
}

/// The live feed of the calibration dialog: raw blocks from the radio (any
/// rate, any centre). A change of rate or centre starts again.
#[derive(Debug, Clone)]
pub struct LiveCal {
    kind: LiveKind,
    hz: f64,
    rate: f64,
    center: f64,
    fm: Option<FmPilotMeter>,
    tone: Option<ToneMeter>,
    taps: Vec<f32>,
    hist: Vec<Cf>,
    dec: usize,
    phase: usize,
    rot: Cd,
    step: Cd,
    n: u64,
    seconds: f64,
}

impl LiveCal {
    pub fn new(kind: LiveKind, absolute_hz: f64) -> LiveCal {
        LiveCal {
            kind,
            hz: absolute_hz,
            rate: 0.0,
            center: 0.0,
            fm: None,
            tone: None,
            taps: Vec::new(),
            hist: Vec::new(),
            dec: 1,
            phase: 0,
            rot: Cd::new(1.0, 0.0),
            step: Cd::new(1.0, 0.0),
            n: 0,
            seconds: 0.0,
        }
    }
    pub fn kind(&self) -> LiveKind {
        self.kind
    }
    pub fn seconds(&self) -> f64 {
        self.seconds
    }

    pub fn push(&mut self, x: &[Cf], rate: f64, center: f64) {
        if !(rate > 0.0) || !rate.is_finite() || !center.is_finite() {
            return;
        }
        if rate != self.rate || center != self.center || (self.fm.is_none() && self.tone.is_none())
        {
            self.rate = rate;
            self.center = center;
            self.seconds = 0.0;
            self.fm = None;
            self.tone = None;
            let b = self.hz - center;
            match self.kind {
                LiveKind::Carrier => self.tone = Some(ToneMeter::new(rate, b, center, 100.0)),
                LiveKind::FmStation => {
                    self.dec = ((rate / 240_000.0).floor() as usize).max(1);
                    let fo = rate / self.dec as f64;
                    if fo < 128_000.0 {
                        return; // too slow for an FM channel
                    }
                    self.fm = Some(FmPilotMeter::new(fo));
                    let nt = 8 * self.dec + 1;
                    let fc = 95_000.0 / rate;
                    let mut taps: Vec<f64> = (0..nt)
                        .map(|i| {
                            let t = i as f64 - (nt - 1) as f64 / 2.0;
                            let h = if t == 0.0 {
                                2.0 * fc
                            } else {
                                (2.0 * PI * fc * t).sin() / (PI * t)
                            };
                            h * (0.54 - 0.46 * (2.0 * PI * i as f64 / (nt - 1) as f64).cos())
                        })
                        .collect();
                    let sum: f64 = taps.iter().sum();
                    taps.iter_mut().for_each(|v| *v /= sum);
                    self.taps = taps.into_iter().map(|v| v as f32).collect();
                    self.hist = vec![Cf::new(0.0, 0.0); nt - 1];
                    self.phase = 0;
                    self.n = 0;
                    self.step = Cd::from_polar(1.0, -2.0 * PI * b / rate);
                }
            }
        }
        self.seconds += x.len() as f64 / rate;
        if let Some(t) = &mut self.tone {
            t.push(x);
            return;
        }
        let Some(fm) = &mut self.fm else { return };
        let mut buf = std::mem::take(&mut self.hist);
        buf.reserve(x.len());
        for v in x {
            if self.n & 4095 == 0 {
                self.rot = Cd::from_polar(
                    1.0,
                    -2.0 * PI * (self.hz - self.center) / rate * self.n as f64,
                );
            }
            let (re, im) = if v.re.is_finite() && v.im.is_finite() {
                (v.re as f64, v.im as f64)
            } else {
                (0.0, 0.0)
            };
            let m = Cd::new(re, im) * self.rot;
            self.rot *= self.step;
            self.n += 1;
            buf.push(Cf::new(m.re as f32, m.im as f32));
        }
        let nt = self.taps.len();
        let mut out = Vec::new();
        let mut i = self.phase;
        while i + nt <= buf.len() {
            let mut acc = Cf::new(0.0, 0.0);
            for (k, t) in self.taps.iter().enumerate() {
                acc += buf[i + k] * *t;
            }
            out.push(acc);
            i += self.dec;
        }
        self.phase = i - (buf.len() + 1 - nt);
        self.hist = buf[buf.len() + 1 - nt..].to_vec();
        if !out.is_empty() {
            fm.push(&out);
        }
    }

    pub fn estimate(&self) -> Estimate {
        if let Some(f) = &self.fm {
            f.estimate()
        } else if let Some(t) = &self.tone {
            let mut e = t.estimate();
            e.source = "carrier".into();
            e
        } else {
            Estimate::default()
        }
    }
}

// ------------------------------------------------------------------ Wizard

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Stage {
    Idle,
    Searching,
    Integrating,
    Done,
    Failed,
}

/// The stages of the calibration dialog.
#[derive(Debug, Clone)]
pub struct Wizard {
    target: f64,
    give_up: f64,
    progress: f64,
    stage: Stage,
    res: Estimate,
}

impl Default for Wizard {
    fn default() -> Self {
        Wizard::new(0.2, 120.0)
    }
}

impl Wizard {
    pub fn new(target_sigma_ppm: f64, give_up_sec: f64) -> Wizard {
        Wizard {
            target: target_sigma_ppm,
            give_up: give_up_sec,
            progress: 0.0,
            stage: Stage::Idle,
            res: Estimate::default(),
        }
    }
    pub fn start(&mut self) {
        self.stage = Stage::Searching;
        self.progress = 0.0;
        self.res = Estimate::default();
    }
    pub fn stage(&self) -> Stage {
        self.stage
    }
    /// 0..1.
    pub fn progress(&self) -> f64 {
        self.progress
    }
    pub fn result(&self) -> &Estimate {
        &self.res
    }
    /// Give the running estimate and the seconds since the start.
    pub fn update(&mut self, e: &Estimate, sec: f64) -> Stage {
        if matches!(self.stage, Stage::Idle | Stage::Done | Stage::Failed) {
            return self.stage;
        }
        if !e.valid {
            self.stage = if sec > self.give_up {
                Stage::Failed
            } else {
                Stage::Searching
            };
            self.progress = 0.0;
            return self.stage;
        }
        self.stage = Stage::Integrating;
        self.res = e.clone();
        self.progress = (self.target / e.sigma_ppm.max(1e-9)).sqrt().clamp(0.0, 1.0);
        if e.sigma_ppm <= self.target {
            self.stage = Stage::Done;
            self.progress = 1.0;
        } else if sec > self.give_up {
            // A result worse than the target is still given under 1 ppm.
            if e.sigma_ppm < 1.0 {
                self.stage = Stage::Done;
                self.progress = 1.0;
            } else {
                self.stage = Stage::Failed;
            }
        }
        self.stage
    }
    pub fn status(&self) -> String {
        match self.stage {
            Stage::Idle => "Ready.".into(),
            Stage::Searching => "Looking for a reference signal.".into(),
            Stage::Integrating => format!(
                "Measuring: {:+.2} ppm, uncertainty {:.2} ppm.",
                self.res.ppm, self.res.sigma_ppm
            ),
            Stage::Done => format!(
                "Done: {:+.2} ppm (uncertainty {:.2} ppm).",
                self.res.ppm, self.res.sigma_ppm
            ),
            Stage::Failed => "No usable reference signal was found.".into(),
        }
    }
}

// ------------------------------------------------------------------ ppmcal helpers

/// ppm from a typed pair: the carrier should be at `expected` and shows at
/// `observed` (the manual method).
pub fn ppm_from_observed(expected: f64, observed: f64) -> f64 {
    if !(expected > 0.0) || !(observed > 0.0) {
        return 0.0;
    }
    (expected / observed - 1.0) * 1e6
}

/// Fractional peak position around bin `k` (a parabola through the log of
/// k-1, k, k+1): k + delta, delta in [-0.5, 0.5].
pub fn parabolic_peak(m: &[f32], k: usize) -> f64 {
    if k == 0 || k + 1 >= m.len() {
        return k as f64;
    }
    if !(m[k - 1] > 0.0 && m[k] > 0.0 && m[k + 1] > 0.0) {
        return k as f64;
    }
    let (a, b, c) = (
        (m[k - 1] as f64).ln(),
        (m[k] as f64).ln(),
        (m[k + 1] as f64).ln(),
    );
    let den = a - 2.0 * b + c;
    if den >= 0.0 {
        return k as f64;
    }
    k as f64 + (0.5 * (a - c) / den).clamp(-0.5, 0.5)
}

/// The strongest bin, refined by [`parabolic_peak`]. -1 for an empty input.
pub fn peak_bin(m: &[f32]) -> f64 {
    if m.is_empty() {
        return -1.0;
    }
    let mut k = 0;
    for i in 1..m.len() {
        if m[i] > m[k] {
            k = i;
        }
    }
    parabolic_peak(m, k)
}

/// The result of [`fit_tone_by_phase`].
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct ToneFit {
    pub valid: bool,
    /// The tone frequency minus `approx_hz`.
    pub offset_hz: f64,
    pub sigma_hz: f64,
    pub snr_db: f64,
}

fn fit_stage(x: &[Cf], fs: f64, approx: f64, block_len: usize) -> ToneFit {
    let mut r = ToneFit::default();
    let nb = x.len() / block_len.max(1);
    if nb < 4 {
        return r;
    }
    let w = -2.0 * PI * approx / fs;
    let mut ph = vec![0.0; nb];
    for (b, p) in ph.iter_mut().enumerate() {
        let mut s = Cd::default();
        for i in 0..block_len {
            let j = b * block_len + i;
            s += Cd::new(x[j].re as f64, x[j].im as f64) * Cd::from_polar(1.0, w * j as f64);
        }
        *p = s.arg();
    }
    for b in 1..nb {
        ph[b] = ph[b - 1] + wrap_pi(ph[b] - ph[b - 1]);
    }
    let dt = block_len as f64 / fs;
    let (mut st, mut sp, mut stt, mut stp) = (0.0, 0.0, 0.0, 0.0);
    for (b, p) in ph.iter().enumerate() {
        let t = b as f64 * dt;
        st += t;
        sp += p;
        stt += t * t;
        stp += t * p;
    }
    let n = nb as f64;
    let den = n * stt - st * st;
    if !(den > 0.0) {
        return r;
    }
    let slope = (n * stp - st * sp) / den;
    let icpt = (sp - slope * st) / n;
    let res: f64 = ph
        .iter()
        .enumerate()
        .map(|(b, p)| {
            let e = p - (icpt + slope * b as f64 * dt);
            e * e
        })
        .sum();
    let s2 = (res / (n - 2.0).max(1.0)).max(1e-14);
    r.valid = true;
    r.offset_hz = slope / (2.0 * PI);
    r.sigma_hz = (s2 * n / den).sqrt() / (2.0 * PI);
    r.snr_db = 10.0 * (1.0 / (2.0 * s2)).log10();
    r
}

/// Pilot phase tracking: a coarse lag-1 phase step, then finer block phase
/// line fits. The answer is relative to `approx_hz`. `block_len` 0: 20 ms.
pub fn fit_tone_by_phase(x: &[Cf], fs: f64, approx_hz: f64, block_len: usize) -> ToneFit {
    if !(fs > 0.0) || x.len() < 64 || x.iter().any(|v| !v.re.is_finite() || !v.im.is_finite()) {
        return ToneFit::default();
    }
    let block_len = if block_len == 0 {
        ((fs * 0.02) as usize).max(16)
    } else {
        block_len
    };
    let mut acc = Cd::default();
    for i in 1..x.len() {
        acc += Cd::new(x[i].re as f64, x[i].im as f64)
            * Cd::new(x[i - 1].re as f64, x[i - 1].im as f64).conj();
    }
    let mut mix = acc.arg() * fs / (2.0 * PI);
    let mut b = 16;
    while b < block_len {
        let t = fit_stage(x, fs, mix, b);
        if !t.valid {
            return ToneFit::default();
        }
        mix += t.offset_hz;
        b *= 8;
    }
    let mut r = fit_stage(x, fs, mix, block_len);
    if r.valid {
        r.offset_hz += mix - approx_hz;
    }
    r
}

/// Inverse-variance running mean. The sigma of the mean is the larger of the
/// formal one and the scatter of the samples.
#[derive(Debug, Clone, Copy, Default)]
pub struct PpmAverager {
    n: usize,
    sw: f64,
    swx: f64,
    swxx: f64,
    sw2: f64,
}

impl PpmAverager {
    pub fn reset(&mut self) {
        *self = PpmAverager::default();
    }
    pub fn add(&mut self, ppm: f64, sigma: f64) {
        if !ppm.is_finite() {
            return;
        }
        let s = sigma.max(1e-6);
        let w = 1.0 / (s * s);
        self.n += 1;
        self.sw += w;
        self.swx += w * ppm;
        self.swxx += w * ppm * ppm;
        self.sw2 += w * w;
    }
    pub fn count(&self) -> usize {
        self.n
    }
    pub fn mean(&self) -> f64 {
        if self.sw > 0.0 {
            self.swx / self.sw
        } else {
            0.0
        }
    }
    pub fn sigma(&self) -> f64 {
        if self.n == 0 {
            return 1e9;
        }
        let formal = (1.0 / self.sw).sqrt();
        if self.n < 2 {
            return formal;
        }
        let m = self.mean();
        let denom = self.sw - self.sw2 / self.sw;
        if !(denom > 0.0) {
            return formal;
        }
        let v = (self.swxx - 2.0 * m * self.swx + m * m * self.sw).max(0.0) / denom;
        let neff = self.sw * self.sw / self.sw2;
        formal.max((v / neff.max(1.0)).sqrt())
    }
    pub fn ci95(&self) -> f64 {
        1.96 * self.sigma()
    }
    pub fn confident(&self, target_ci95: f64) -> bool {
        self.n >= 3 && self.ci95() < target_ci95
    }
}

/// Does the radio have a TCXO?
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Tcxo {
    Unknown,
    No,
    Yes,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Sanity {
    pub accepted: bool,
    pub notes: Vec<String>,
}

/// Limits: a TCXO radio over 50 ppm, or any known radio over 300 ppm, is
/// refused. Notes for a sub-carrier and a wide interval.
pub fn check_ppm(ppm: f64, tcxo: Tcxo, sub_carrier: bool, ci95: f64) -> Sanity {
    let mut s = Sanity {
        accepted: true,
        notes: Vec::new(),
    };
    let a = ppm.abs();
    if !ppm.is_finite() {
        s.accepted = false;
        s.notes.push("The measurement is not a number.".into());
        return s;
    }
    if tcxo == Tcxo::Yes && a > 50.0 {
        s.accepted = false;
        s.notes.push(format!("{ppm:.1} ppm is too much for a radio with a TCXO (a few ppm at most): the wrong channel or reference?"));
    } else if tcxo != Tcxo::Unknown && a > 300.0 {
        s.accepted = false;
        s.notes.push(format!(
            "{ppm:.0} ppm is more than any crystal: the wrong channel or reference?"
        ));
    } else if tcxo == Tcxo::Unknown && a > 300.0 {
        s.notes.push(format!("{ppm:.0} ppm is very large and it is not known if this radio has a TCXO: check the reference before you apply it."));
    }
    if tcxo == Tcxo::No && a > 100.0 && a <= 300.0 {
        s.notes
            .push("More than 100 ppm is high for a plain crystal: check the reference.".into());
    }
    if sub_carrier {
        s.notes.push("This signal is a sub-carrier (a pilot or an offset tone): the error of the station adds to the result. Do the measurement again on two or three stations.".into());
    }
    if ci95 > 0.5 {
        s.notes
            .push("The measurement is still wide: let it run longer.".into());
    }
    s
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum QuickVerdict {
    Good,
    Warm,
    Off,
}

#[derive(Debug, Clone, PartialEq)]
pub struct QuickResult {
    pub verdict: QuickVerdict,
    pub delta_ppm: f64,
    pub text: String,
}

/// One short measurement with the correction already applied.
pub fn quick_check(residual: f64, sigma: f64) -> QuickResult {
    let lim = 0.3f64.max(3.0 * sigma);
    let a = residual.abs();
    let (verdict, text) = if a <= lim {
        (
            QuickVerdict::Good,
            format!("The correction is still good: {residual:+.2} ppm is left (+-{sigma:.2})."),
        )
    } else if a <= 2.0 {
        (
            QuickVerdict::Warm,
            format!(
                "{residual:+.2} ppm is left: the radio has drifted (warm-up?). Measure again after the radio has been on for 10 minutes."
            ),
        )
    } else {
        (
            QuickVerdict::Off,
            format!(
                "{residual:+.2} ppm is left: the correction is wrong, do the full calibration."
            ),
        )
    };
    QuickResult {
        verdict,
        delta_ppm: residual,
        text,
    }
}

/// The drift graph: a point every `interval` seconds, the slope by weighted
/// least squares.
#[derive(Debug, Clone)]
pub struct DriftTrack {
    dur: f64,
    iv: f64,
    t: Vec<f64>,
    p: Vec<f64>,
    s: Vec<f64>,
}

impl Default for DriftTrack {
    fn default() -> Self {
        DriftTrack::new(600.0, 30.0)
    }
}

impl DriftTrack {
    pub fn new(duration_sec: f64, interval_sec: f64) -> DriftTrack {
        DriftTrack {
            dur: duration_sec,
            iv: interval_sec,
            t: Vec::new(),
            p: Vec::new(),
            s: Vec::new(),
        }
    }
    pub fn reset(&mut self) {
        self.t.clear();
        self.p.clear();
        self.s.clear();
    }
    pub fn due(&self, t: f64) -> bool {
        self.t.last().is_none_or(|l| t - l >= self.iv)
    }
    pub fn add(&mut self, t: f64, ppm: f64, sigma: f64) {
        if self.t.last().is_some_and(|&l| t <= l) || !t.is_finite() || !ppm.is_finite() {
            return;
        }
        self.t.push(t);
        self.p.push(ppm);
        self.s.push(sigma.max(1e-6));
    }
    pub fn finished(&self, t: f64) -> bool {
        self.t.first().is_some_and(|f| t - f >= self.dur)
    }
    /// (seconds from the first point, ppm, sigma).
    pub fn points(&self) -> Vec<(f64, f64, f64)> {
        let t0 = self.t.first().copied().unwrap_or(0.0);
        (0..self.t.len())
            .map(|i| (self.t[i] - t0, self.p[i], self.s[i]))
            .collect()
    }
    /// ppm per minute; None with fewer than 3 points.
    pub fn slope(&self) -> Option<f64> {
        if self.t.len() < 3 {
            return None;
        }
        let (mut sw, mut st, mut sp, mut stt, mut stp) = (0.0, 0.0, 0.0, 0.0, 0.0);
        for i in 0..self.t.len() {
            let w = 1.0 / (self.s[i] * self.s[i]);
            let t = (self.t[i] - self.t[0]) / 60.0;
            sw += w;
            st += w * t;
            sp += w * self.p[i];
            stt += w * t * t;
            stp += w * t * self.p[i];
        }
        let den = sw * stt - st * st;
        (den > 0.0).then(|| (sw * stp - st * sp) / den)
    }
    pub fn note(&self) -> String {
        match self.slope() {
            None => "Not enough points yet.".into(),
            Some(m) if m.abs() < 0.02 => {
                format!("Steady ({m:+.3} ppm per minute): the radio has settled.")
            }
            Some(m) => format!(
                "Drifting {m:+.3} ppm per minute: the radio is still warming up. Measure again when this is near zero."
            ),
        }
    }
}

// ------------------------------------------------------------------ references

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum RefKind {
    FmPilot,
    Carrier,
    DecoderOffset,
    GsmFcch,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RefChannel {
    pub group: String,
    pub label: String,
    /// The absolute frequency to compare against (FM: the station carrier).
    pub nominal_hz: f64,
    pub kind: RefKind,
    /// Not a main carrier: the error of the transmitter adds in.
    pub sub_carrier: bool,
    pub note: String,
}

fn mk(g: &str, l: String, hz: f64, k: RefKind, sub: bool, note: &str) -> RefChannel {
    RefChannel {
        group: g.into(),
        label: l,
        nominal_hz: hz,
        kind: k,
        sub_carrier: sub,
        note: note.into(),
    }
}

/// 87.5 to 108.0 MHz, 100 kHz raster.
pub fn fm_channels() -> Vec<RefChannel> {
    (875..=1080)
        .map(|k| {
            mk(
                "FM",
                format!("FM {:.1} MHz", k as f64 / 10.0),
                k as f64 * 1e5,
                RefKind::FmPilot,
                true,
                "19 kHz stereo pilot of the station",
            )
        })
        .collect()
}

/// US channels 2..36: the pilots.
pub fn atsc_channels() -> Vec<RefChannel> {
    (2..=36)
        .map(|ch| {
            mk(
                "ATSC",
                format!("ATSC ch {ch} pilot"),
                atsc_pilot_hz(ch),
                RefKind::Carrier,
                false,
                "pilot 309.44 kHz above the lower channel edge",
            )
        })
        .collect()
}

/// VHF 7 MHz channels 5..12 and UHF 8 MHz channels 21..60 (centres).
pub fn dvbt_channels() -> Vec<RefChannel> {
    let mut v: Vec<RefChannel> = (5..=12)
        .map(|ch| {
            mk(
                "DVB-T",
                format!("DVB-T VHF ch {ch} (7 MHz)"),
                177.5e6 + (ch - 5) as f64 * 7e6,
                RefKind::DecoderOffset,
                false,
                "",
            )
        })
        .collect();
    v.extend((21..=60).map(|ch| {
        mk(
            "DVB-T",
            format!("DVB-T UHF ch {ch} (8 MHz)"),
            474e6 + (ch - 21) as f64 * 8e6,
            RefKind::DecoderOffset,
            false,
            "",
        )
    }));
    v
}

/// Band III blocks 5A..13F.
pub fn dab_blocks() -> Vec<RefChannel> {
    const A: [f64; 8] = [
        174.928, 181.936, 188.928, 195.936, 202.928, 209.936, 216.928, 223.936,
    ];
    const F13: [f64; 6] = [230.784, 232.496, 234.208, 235.776, 237.488, 239.200];
    let mut v = Vec::new();
    for (i, a) in A.iter().enumerate() {
        for (l, c) in "ABCD".chars().enumerate() {
            v.push(mk(
                "DAB",
                format!("DAB {}{c}", 5 + i),
                (a + l as f64 * 1.712) * 1e6,
                RefKind::DecoderOffset,
                false,
                "",
            ));
        }
    }
    for (l, f) in F13.iter().enumerate() {
        v.push(mk(
            "DAB",
            format!("DAB 13{}", (b'A' + l as u8) as char),
            f * 1e6,
            RefKind::DecoderOffset,
            false,
            "",
        ));
    }
    v
}

/// GSM 900 ARFCN 1..124 and DCS 1800 ARFCN 512..885: the FCCH tone, 67.708
/// kHz above the carrier.
pub fn gsm_channels() -> Vec<RefChannel> {
    let fcch = 1_625_000.0 / 24.0;
    let note = "FCCH burst tone of the base station";
    let mut v: Vec<RefChannel> = (1..=124)
        .map(|n| {
            mk(
                "GSM",
                format!("GSM 900 ARFCN {n} FCCH"),
                935e6 + 0.2e6 * n as f64 + fcch,
                RefKind::GsmFcch,
                false,
                note,
            )
        })
        .collect();
    v.extend((512..=885).map(|n| {
        mk(
            "GSM",
            format!("GSM 1800 ARFCN {n} FCCH"),
            1805.2e6 + 0.2e6 * (n - 512) as f64 + fcch,
            RefKind::GsmFcch,
            false,
            note,
        )
    }));
    v
}

/// Time signal carriers.
pub fn time_carriers() -> Vec<RefChannel> {
    let mut v = Vec::new();
    for f in [2.5, 5.0, 10.0, 15.0, 20.0] {
        v.push(mk(
            "Time",
            format!("WWV/WWVH {f:.1} MHz"),
            f * 1e6,
            RefKind::Carrier,
            false,
            "",
        ));
    }
    for f in [3.33, 7.85, 14.67] {
        v.push(mk(
            "Time",
            format!("CHU {f:.2} MHz"),
            f * 1e6,
            RefKind::Carrier,
            false,
            "",
        ));
    }
    for (l, f) in [
        ("BPM 10 MHz", 10e6),
        ("DCF77 77.5 kHz", 77_500.0),
        ("MSF 60 kHz", 60_000.0),
        ("WWVB 60 kHz", 60_000.0),
        ("JJY 40 kHz", 40_000.0),
        ("JJY 60 kHz", 60_000.0),
        ("BPC 68.5 kHz", 68_500.0),
        ("RBU 66.67 kHz", 200_000.0 / 3.0),
    ] {
        v.push(mk("Time", l.into(), f, RefKind::Carrier, false, ""));
    }
    v
}

/// An AM broadcast carrier that the user types.
pub fn am_carrier(hz: f64) -> RefChannel {
    mk(
        "AM",
        format!("AM carrier {:.3} kHz", hz / 1e3),
        hz,
        RefKind::Carrier,
        false,
        "a broadcast carrier of known frequency",
    )
}

pub fn all_references() -> Vec<RefChannel> {
    let mut v = fm_channels();
    v.extend(atsc_channels());
    v.extend(dvbt_channels());
    v.extend(dab_blocks());
    v.extend(gsm_channels());
    v.extend(time_carriers());
    v
}

/// One-shot measurement on a clip: a carrier at `absolute_hz` (or an FM
/// station there), in a clip at `rate` with `center` at DC.
pub fn measure_clip(
    x: &[Cf],
    rate: f64,
    center: f64,
    kind: LiveKind,
    absolute_hz: f64,
) -> Estimate {
    let mut l = LiveCal::new(kind, absolute_hz);
    for c in x.chunks(16384) {
        l.push(c, rate, center);
    }
    l.estimate()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::util::Rng;

    /// A tone at `f_true` absolute, seen by a radio with `ppm` error tuned to
    /// `center`: it shows at f_true / (1 + ppm 1e-6) - center in baseband.
    fn radio_tone(n: usize, fs: f64, center: f64, f_true: f64, ppm: f64, snr_db: f64) -> Vec<Cf> {
        let f = f_true / (1.0 + ppm * 1e-6) - center;
        let mut rng = Rng::new(7);
        let a = 1.0f64;
        let np = a * a / 10f64.powf(snr_db / 10.0);
        (0..n)
            .map(|i| {
                let ph = 2.0 * PI * f * i as f64 / fs;
                Cf::new(ph.cos() as f32, ph.sin() as f32) + rng.noise(np)
            })
            .collect()
    }

    #[test]
    fn tone_meter_finds_the_ppm() {
        // 10 MHz WWV carrier, radio at 9.99 MHz, +12.5 ppm, 48 kHz, 4 s.
        let fs = 48_000.0;
        let x = radio_tone(4 * 48_000, fs, 9.99e6, 10e6, 12.5, 10.0);
        let mut m = ToneMeter::new(fs, 10e3, 9.99e6, 100.0);
        for c in x.chunks(1000) {
            m.push(c);
        }
        let e = m.estimate();
        assert!(e.valid, "{e:?}");
        assert!((e.ppm - 12.5).abs() < 0.05, "{e:?}");
        assert!(e.sigma_ppm < 0.05);
        // Negative error and a carrier above the centre by 3 kHz.
        let x = radio_tone(3 * 48_000, fs, 9.997e6, 10e6, -33.0, 20.0);
        let e = measure_clip(&x, fs, 9.997e6, LiveKind::Carrier, 10e6);
        assert!(e.valid && (e.ppm + 33.0).abs() < 0.05, "{e:?}");
    }

    #[test]
    fn fm_pilot_gives_the_ppm() {
        // FM station at 100 MHz, radio tuned 300 kHz below, 1.2 Msps; the
        // pilot deviates 7.5 kHz. Radio +20 ppm.
        let fs = 1.2e6;
        let n = (fs * 3.0) as usize;
        let ppm = 20.0;
        let k = 1.0 / (1.0 + ppm * 1e-6);
        let fc = 100e6 * k - 99.7e6;
        let fp = 19_000.0 * k;
        let mut ph = 0.0f64;
        let mut rng = Rng::new(3);
        let x: Vec<Cf> = (0..n)
            .map(|i| {
                let t = i as f64 / fs;
                let inst = fc + 7500.0 * (2.0 * PI * fp * t).sin();
                ph += 2.0 * PI * inst / fs;
                Cf::new(ph.cos() as f32, ph.sin() as f32) + rng.noise(0.01)
            })
            .collect();
        let e = measure_clip(&x, fs, 99.7e6, LiveKind::FmStation, 100e6);
        assert!(e.valid, "{e:?}");
        assert!((e.ppm - ppm).abs() < 0.5, "{e:?}");
    }

    #[test]
    fn combine_drops_a_bad_reference() {
        let mk = |p: f64, s: f64| Estimate {
            valid: true,
            ppm: p,
            sigma_ppm: s,
            source: format!("r{p}"),
            ..Default::default()
        };
        let r = combine(&[mk(5.0, 0.1), mk(5.2, 0.1), mk(9.0, 0.1)]);
        assert!(r.valid && (r.ppm - 5.1).abs() < 1e-9, "{r:?}");
        assert!(!r.source.contains("r9"));
        assert!(!combine(&[]).valid);
        let c = from_cell(806e6, -806.0 * 3.0, 0.0);
        assert!(c.valid && (c.ppm - 3.0).abs() < 0.01);
        assert!(!from_cell(806e6, 1e6, 0.0).valid);
        let g = from_gps_carrier(-1575.42 * 2.0, 5.0);
        assert!(g.valid && (g.ppm - 2.0).abs() < 0.01);
        assert!((atsc_pilot_hz(14) - 470_309_440.559).abs() < 1e-3);
        assert_eq!(atsc_pilot_hz(99), 0.0);
    }

    #[test]
    fn store_text_round_trip_and_drift() {
        let mut s = Store::default();
        for i in 0..5 {
            s.add(Entry {
                serial: "A1".into(),
                utc: 1000.0 + 60.0 * i as f64,
                ppm: 10.0 + 0.1 * i as f64,
                sigma_ppm: 0.05,
                temp_c: -999.0,
                source: "FM\tpilot".into(),
            });
        }
        let d = s.drift("A1", 3600.0).unwrap();
        assert!((d - 0.1).abs() < 1e-9);
        assert_eq!(s.value("A1"), Some(10.4)); // still drifting: newest
        let t = Store::from_text(&s.to_text());
        assert_eq!(t.len(), 5);
        assert_eq!(t.history("A1")[2].source, "FM pilot");
        assert!(Store::from_text("garbage\n\t\n").is_empty());
        let mut st = Store::default();
        for i in 0..4 {
            st.add(Entry {
                serial: "B".into(),
                utc: 60.0 * i as f64,
                ppm: if i % 2 == 0 { 1.0 } else { 1.002 },
                sigma_ppm: 0.1,
                ..Default::default()
            });
        }
        assert!((st.value("B").unwrap() - 1.001).abs() < 1e-6);
        let mut m = BTreeMap::new();
        apply_ppm(&mut m, 12.345678);
        assert_eq!(m["ppm"], "12.35");
        apply_ppm(&mut m, 0.0);
        assert!(m.is_empty());
    }

    #[test]
    fn wizard_stages() {
        let mut w = Wizard::new(0.2, 60.0);
        w.start();
        assert_eq!(w.update(&Estimate::default(), 1.0), Stage::Searching);
        let mut e = Estimate {
            valid: true,
            ppm: 3.0,
            sigma_ppm: 0.8,
            ..Default::default()
        };
        assert_eq!(w.update(&e, 5.0), Stage::Integrating);
        assert!((w.progress() - 0.5).abs() < 1e-9);
        e.sigma_ppm = 0.1;
        assert_eq!(w.update(&e, 9.0), Stage::Done);
        assert!(w.status().contains("+3.00"));
        let mut w = Wizard::new(0.2, 10.0);
        w.start();
        assert_eq!(w.update(&Estimate::default(), 11.0), Stage::Failed);
    }

    #[test]
    fn ppmcal_helpers() {
        assert!((ppm_from_observed(10e6, 10e6 / (1.0 + 5e-6)) - 5.0).abs() < 1e-6);
        assert_eq!(ppm_from_observed(0.0, 1.0), 0.0);
        let m = [1.0f32, 4.0, 8.0, 4.0, 1.0];
        assert!((peak_bin(&m) - 2.0).abs() < 1e-9);
        let m = [1.0f32, 4.0, 8.0, 6.0, 1.0];
        assert!(peak_bin(&m) > 2.0 && peak_bin(&m) < 2.5);
        assert_eq!(peak_bin(&[]), -1.0);
        // A tone 1234.5 Hz, approx 1200.
        let fs = 48_000.0;
        let x = radio_tone(48_000, fs, 0.0, 1234.5, 0.0, 20.0);
        let f = fit_tone_by_phase(&x, fs, 1200.0, 0);
        assert!(f.valid && (f.offset_hz - 34.5).abs() < 0.01, "{f:?}");
        let mut a = PpmAverager::default();
        for p in [1.0, 1.1, 0.9, 1.0] {
            a.add(p, 0.01);
        }
        assert!((a.mean() - 1.0).abs() < 1e-9);
        assert!(a.sigma() > 0.03 && a.sigma() < 0.1);
        assert!(a.confident(0.1) && !a.confident(0.05));
        assert!(!check_ppm(80.0, Tcxo::Yes, false, 0.1).accepted);
        assert!(check_ppm(500.0, Tcxo::Unknown, true, 1.0).notes.len() == 3);
        assert_eq!(quick_check(0.1, 0.05).verdict, QuickVerdict::Good);
        assert_eq!(quick_check(1.0, 0.05).verdict, QuickVerdict::Warm);
        assert_eq!(quick_check(5.0, 0.05).verdict, QuickVerdict::Off);
        let mut d = DriftTrack::default();
        for i in 0..5 {
            d.add(30.0 * i as f64, 2.0 + 0.05 * i as f64, 0.01);
        }
        assert!((d.slope().unwrap() - 0.1).abs() < 1e-9);
        assert!(d.note().contains("warming"));
        assert_eq!(fm_channels().len(), 206);
        assert_eq!(dab_blocks().len(), 38);
        assert_eq!(gsm_channels().len(), 124 + 374);
        assert!(all_references().len() > 800);
    }

    #[test]
    fn bad_input_does_not_panic() {
        let mut m = ToneMeter::new(f64::NAN, 0.0, 0.0, 100.0);
        m.push(&[Cf::new(f32::NAN, 1.0); 100]);
        let _ = m.estimate();
        let mut l = LiveCal::new(LiveKind::FmStation, 100e6);
        l.push(&[], 48_000.0, 100e6); // too slow: nothing
        l.push(&[Cf::new(1.0, 0.0); 10], 1e6, 100e6);
        l.push(&[Cf::new(f32::INFINITY, 0.0); 1], 1e6, 100e6);
        assert!(!l.estimate().valid);
        assert!(!fit_tone_by_phase(&[Cf::new(f32::NAN, 0.0); 100], 1e3, 0.0, 0).valid);
    }
}
