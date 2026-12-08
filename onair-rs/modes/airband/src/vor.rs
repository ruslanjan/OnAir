// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! VOR and ILS (port of `core/src/vor/vor_rx.cpp` and `vor_gen.cpp`, ICAO Annex 10 Volume I 3.1 and 3.3).
//!
//! The channel arrives at 50 kHz with the dial frequency at 0 Hz. The carrier is found (FFT, +-8 kHz) and moved to 0 Hz,
//! filtered +-12.5 kHz and envelope detected. From the envelope:
//!  - VOR: the 30 Hz AM and the 30 Hz FM of the 9960 Hz subcarrier are measured against the same 30 Hz phasor over 0.5 s
//!    blocks (Hann) every 0.25 s; the radial is phase(FM 30 Hz) - phase(AM 30 Hz). A Doppler VOR gives the same answer.
//!  - ILS: the depths of the 90 and 150 Hz AM; DDM = m90 - m150 (localizer, glide slope); marker beacons (400 / 1300 /
//!    3000 Hz keyed AM) with their keying.
//!  - The 1020 Hz identification read as Morse ([`IdentReader`]); the voice (ATIS) played 300 - 3000 Hz.

use crate::common::*;
use crate::ident::{IdentEvent, IdentReader};
use onair_core::{
    AudioBlock, Decode, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use std::collections::VecDeque;
use std::f64::consts::PI;

pub const VOR_ID: ModeId = ModeId("vor");
pub const ILS_ID: ModeId = ModeId("ils");
/// The receiver's input rate.
pub const RATE: f64 = 50_000.0;

const BLOCK_SEC: f64 = 0.5;
const HIST: usize = 20;
const MARKER_HZ: [f64; 3] = [400.0, 1300.0, 3000.0];
const MARKER_NAMES: [&str; 3] = ["outer", "middle", "inner"];

/// What the receiver measures.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NavFunction {
    Vor,
    Localizer,
    Glideslope,
    Marker,
}

impl NavFunction {
    pub fn name(self) -> &'static str {
        match self {
            NavFunction::Vor => "VOR",
            NavFunction::Localizer => "Localizer",
            NavFunction::Glideslope => "Glide slope",
            NavFunction::Marker => "Marker beacon",
        }
    }
}

/// One of the 40 ILS localizer channels (108.10 - 111.95 MHz, odd tenths, 50 kHz steps), within 5 kHz.
pub fn ils_is_localizer(mhz: f64) -> bool {
    if !(108.095..=111.955).contains(&mhz) {
        return false;
    }
    let k = (mhz * 20.0).round();
    if (mhz * 20.0 - k).abs() * 50.0 > 5.0 {
        return false;
    }
    let tenths = ((k / 2.0).floor() as i64) % 10;
    tenths % 2 == 1
}

/// What a setting measures at a dial frequency: `ils` false = VOR; true = localizer, glide slope or marker by the
/// frequency (localizer when unknown).
pub fn nav_function_for(ils: bool, dial_hz: f64) -> NavFunction {
    if !ils {
        return NavFunction::Vor;
    }
    let mhz = dial_hz / 1e6;
    if (328.6..=335.4).contains(&mhz) {
        NavFunction::Glideslope
    } else if (74.5..=75.5).contains(&mhz) {
        NavFunction::Marker
    } else {
        NavFunction::Localizer
    }
}

fn circ_std_deg(v: &VecDeque<f64>) -> f64 {
    if v.len() < 2 {
        return 0.0;
    }
    let (mut s, mut c) = (0.0, 0.0);
    for &d in v {
        s += (d * PI / 180.0).sin();
        c += (d * PI / 180.0).cos();
    }
    let r = (s.hypot(c) / v.len() as f64).min(1.0);
    (-2.0 * r.max(1e-12).ln()).max(0.0).sqrt() * 180.0 / PI
}

/// The measurements, refreshed every 0.25 s.
#[derive(Clone, Debug, Default)]
pub struct NavState {
    pub function: Option<NavFunction>,
    pub acquired: bool,
    pub cfo_hz: f64,
    pub cnr_db: f32,
    pub vor_valid: bool,
    pub radial_deg: f64,
    pub radial_raw_deg: f64,
    pub radial_std_deg: f64,
    pub am30: f64,
    pub fm_dev_hz: f64,
    pub sub9960: f64,
    pub ils_valid: bool,
    pub m90: f64,
    pub m150: f64,
    pub ddm: f64,
    pub ddm_std: f64,
    /// 0 none, 1 outer, 2 middle, 3 inner.
    pub marker: usize,
    pub marker_depth: f32,
    /// 0 not known, 1 dashes, 2 dot-dash, 3 dots.
    pub marker_keying: u8,
    pub marker_keying_ok: bool,
    pub ident: String,
    pub blocks_ok: u64,
    pub blocks_bad: u64,
}

pub struct VorRx {
    id: ModeId,
    ils: bool,
    ils_force: u8,
    dial: f64,
    ident_filter: bool,
    // carrier
    fft_buf: Vec<C64>,
    fft_n: usize,
    far: u32,
    rot: C64,
    h2: DecimFir,
    carrier: f64,
    n1: u64,
    // tone paths
    lp_a: DecimFir,
    lp_b: DecimFir,
    lp_id: DecimFir,
    fs2: f64,
    n2: u64,
    prev_b: C64,
    prev_a: f64,
    buf_a: VecDeque<f64>,
    buf_aavg: VecDeque<f64>,
    buf_fm: VecDeque<f64>,
    mag_b: VecDeque<f64>,
    block_len: usize,
    hop: usize,
    block_start: u64,
    radials: VecDeque<f64>,
    ddms: VecDeque<f64>,
    rad_smooth: C64,
    have_ddm: bool,
    // marker
    mk_acc: [C64; 3],
    mk_n: usize,
    mk_len: usize,
    mk_depth: [f32; 3],
    mk_hold: [f32; 3],
    mk_on: [bool; 3],
    mk_run: [u32; 3],
    mk_on_len: [VecDeque<u32>; 3],
    last_marker: (usize, bool),
    // ident
    idr: IdentReader,
    // audio
    hp1: Bq,
    hp2: Bq,
    lp1: Bq,
    lp2: Bq,
    lp3: Bq,
    notch: Bq,
    aud: Vec<f32>,
    to48: ToAudio,
    // report
    power: f64,
    n_power: u64,
    level_db: f32,
    pub st: NavState,
    decodes: u64,
    pending: Vec<Decode>,
    table_due: bool,
}

impl VorRx {
    pub fn new(ils: bool) -> VorRx {
        let fs1 = RATE;
        let d3 = (fs1 / 2500.0).round().max(1.0) as usize;
        let fs2 = fs1 / d3 as f64;
        let d4 = (fs1 / 200.0).round().max(1.0) as usize;
        let fs3 = fs1 / d4 as f64;
        let h_a = lowpass(800.0 / fs1, (5.5 * fs1 / 500.0) as usize);
        let block_len = (BLOCK_SEC * fs2).round() as usize;
        let mut fft_n = 8192;
        while fft_n as f64 > fs1 * 0.25 && fft_n > 1024 {
            fft_n /= 2;
        }
        let mut idr = IdentReader::new(fs3);
        idr.min_depth = 0.03;
        VorRx {
            id: if ils { ILS_ID } else { VOR_ID },
            ils,
            ils_force: 0,
            dial: 0.0,
            ident_filter: true,
            fft_buf: Vec::with_capacity(fft_n),
            fft_n,
            far: 0,
            rot: C64::new(1.0, 0.0),
            h2: DecimFir::new(lowpass(12.5e3 / fs1, (5.5 * fs1 / 4.5e3) as usize), 1),
            carrier: 0.0,
            n1: 0,
            lp_a: DecimFir::new(h_a.clone(), d3),
            lp_b: DecimFir::new(h_a, d3),
            lp_id: DecimFir::new(lowpass(70.0 / fs1, (5.5 * fs1 / 70.0) as usize), d4),
            fs2,
            n2: 0,
            prev_b: C64::new(0.0, 0.0),
            prev_a: 0.0,
            buf_a: VecDeque::new(),
            buf_aavg: VecDeque::new(),
            buf_fm: VecDeque::new(),
            mag_b: VecDeque::new(),
            block_len,
            hop: block_len / 2,
            block_start: 0,
            radials: VecDeque::new(),
            ddms: VecDeque::new(),
            rad_smooth: C64::new(0.0, 0.0),
            have_ddm: false,
            mk_acc: [C64::new(0.0, 0.0); 3],
            mk_n: 0,
            mk_len: (0.025 * fs1).round() as usize,
            mk_depth: [0.0; 3],
            mk_hold: [0.0; 3],
            mk_on: [false; 3],
            mk_run: [0; 3],
            mk_on_len: Default::default(),
            last_marker: (0, false),
            idr,
            hp1: Bq::highpass(300.0, 0.707, fs1),
            hp2: Bq::highpass(300.0, 0.707, fs1),
            lp1: Bq::lowpass(3000.0, 0.707, fs1),
            lp2: Bq::lowpass(3000.0, 0.707, fs1),
            lp3: Bq::lowpass(3400.0, 0.6, fs1),
            notch: Bq::notch(1020.0, 4.0, fs1),
            aud: Vec::new(),
            to48: ToAudio::default(),
            power: 0.0,
            n_power: 0,
            level_db: -200.0,
            st: NavState {
                cnr_db: -99.0,
                ..NavState::default()
            },
            decodes: 0,
            pending: Vec::new(),
            table_due: false,
        }
    }

    pub fn func(&self) -> NavFunction {
        if !self.ils {
            return NavFunction::Vor;
        }
        match self.ils_force {
            1 => NavFunction::Localizer,
            2 => NavFunction::Glideslope,
            3 => NavFunction::Marker,
            _ => nav_function_for(true, self.dial),
        }
    }

    fn carrier_search(&mut self) {
        let n = self.fft_n;
        let mut a = std::mem::take(&mut self.fft_buf);
        let mut sw2 = 0.0;
        for (i, v) in a.iter_mut().enumerate() {
            let w = 0.5 - 0.5 * (TWO_PI * i as f64 / n as f64).cos();
            *v *= w;
            sw2 += w * w;
        }
        fft(&mut a);
        let p: Vec<f64> = a.iter().map(|v| v.norm_sqr()).collect();
        let bin = RATE / n as f64;
        let kmax = ((n as f64 / 2.0 - 3.0).min(8000.0 / bin)) as i64;
        let at = |k: i64| p[(k.rem_euclid(n as i64)) as usize];
        let (mut best, mut bp) = (0i64, -1.0);
        for k in -kmax..=kmax {
            if at(k) > bp {
                bp = at(k);
                best = k;
            }
        }
        let (y0, y1, y2) = (at(best - 1), at(best), at(best + 1));
        let den = y0 - 2.0 * y1 + y2;
        let frac = if den != 0.0 {
            0.5 * (y0 - y2) / den
        } else {
            0.0
        };
        let f = (best as f64 + frac.clamp(-0.5, 0.5)) * bin;
        let pc: f64 = (best - 2..=best + 2).map(at).sum();
        let a2 = pc / (n as f64 * sw2);
        let sigma2 = median(&p) / 2f64.ln() / sw2;
        let n25 = sigma2 * 25e3 / RATE;
        self.st.cnr_db = db(a2 / n25.max(1e-30)) as f32;
        a.clear();
        self.fft_buf = a;
        if self.st.cnr_db < 6.0 {
            if self.st.acquired && self.st.cnr_db < 0.0 {
                self.st.acquired = false;
            }
            return;
        }
        if !self.st.acquired {
            self.st.cfo_hz = f;
            self.st.acquired = true;
            self.far = 0;
            self.rot = C64::new(1.0, 0.0);
            return;
        }
        if (f - self.st.cfo_hz).abs() < 150.0 {
            self.st.cfo_hz += 0.3 * (f - self.st.cfo_hz);
            self.far = 0;
        } else {
            self.far += 1;
            if self.far >= 3 {
                self.st.cfo_hz = f;
                self.far = 0;
            }
        }
    }

    fn at_fs1(&mut self, y: C64) {
        self.n1 += 1;
        self.fft_buf.push(y);
        if self.fft_buf.len() >= self.fft_n {
            self.carrier_search();
        }
        if !self.st.acquired {
            return;
        }
        let w = -TWO_PI * self.st.cfo_hz / RATE;
        let z = y * self.rot;
        self.rot *= C64::new(w.cos(), w.sin());
        if self.n1 & 1023 == 0 {
            self.rot /= self.rot.norm().max(1e-30);
        }
        let Some(acc) = self.h2.push(z) else { return };
        let e = acc.norm();
        self.carrier = if self.carrier <= 0.0 {
            e
        } else {
            self.carrier + (e - self.carrier) * (1.0 / (0.2 * RATE))
        };
        let tn = self.n1 as f64 / RATE;
        let ph = |f: f64| {
            let a = -TWO_PI * (f * tn).fract();
            C64::new(a.cos(), a.sin())
        };
        if let Some(o) = self.lp_id.push(ph(1020.0) * e) {
            self.at_fs3(o);
        }
        let oa = self.lp_a.push(C64::new(e, 0.0));
        let ob = self.lp_b.push(ph(9960.0) * e);
        if let (Some(oa), Some(ob)) = (oa, ob) {
            self.at_fs2(oa.re, ob);
        }
        if self.func() != NavFunction::Vor {
            for k in 0..3 {
                self.mk_acc[k] += ph(MARKER_HZ[k]) * (e - self.carrier);
            }
            self.mk_n += 1;
            if self.mk_n >= self.mk_len {
                for k in 0..3 {
                    self.mk_depth[k] = (2.0 * self.mk_acc[k].norm()
                        / self.mk_n as f64
                        / self.carrier.max(1e-9)) as f32;
                    self.mk_hold[k] = (self.mk_hold[k] * 0.97).max(self.mk_depth[k]);
                    self.mk_acc[k] = C64::new(0.0, 0.0);
                    let on = if self.mk_on[k] {
                        self.mk_depth[k] > 0.2
                    } else {
                        self.mk_depth[k] > 0.35
                    };
                    if on != self.mk_on[k] {
                        if self.mk_on[k] {
                            self.mk_on_len[k].push_back(self.mk_run[k]);
                            if self.mk_on_len[k].len() > 8 {
                                self.mk_on_len[k].pop_front();
                            }
                        }
                        self.mk_on[k] = on;
                        self.mk_run[k] = 0;
                    }
                    if self.mk_run[k] < 1000 {
                        self.mk_run[k] += 1;
                    }
                }
                self.mk_n = 0;
            }
        }
        let mut x = e / self.carrier.max(1e-9) - 1.0;
        x = self.hp2.run(self.hp1.run(x));
        x = self.lp3.run(self.lp2.run(self.lp1.run(x)));
        if self.ident_filter {
            x = self.notch.run(x);
        }
        self.aud.push((1.5 * x) as f32);
    }

    fn at_fs3(&mut self, z: C64) {
        let m = (2.0 * z.norm() / self.carrier.max(1e-9)) as f32;
        if let IdentEvent::Confirmed(w) = self.idr.push(m) {
            self.st.ident = w.clone();
            let f = self.func();
            let mut d = Decode::new(self.id, format!("{} ident {}", f.name(), w))
                .field("ident", &w)
                .field("function", f.name())
                .field("wpm", format!("{:.1}", self.idr.wpm()));
            if self.dial > 0.0 {
                d = d.field("frequency_mhz", format!("{:.3}", self.dial / 1e6));
            }
            if self.st.vor_valid {
                d = d.field("radial_deg", format!("{:.1}", self.st.radial_deg));
                d.summary
                    .push_str(&format!(", radial {:.1}", self.st.radial_deg));
            }
            if self.st.ils_valid {
                d = d.field("ddm", format!("{:.4}", self.st.ddm));
                d.summary.push_str(&format!(", DDM {:+.3}", self.st.ddm));
            }
            self.pending.push(d);
        }
    }

    fn at_fs2(&mut self, a: f64, b: C64) {
        self.n2 += 1;
        let fm = (b * self.prev_b.conj()).arg() * self.fs2 / TWO_PI;
        let a_avg = 0.5 * (a + self.prev_a);
        self.prev_b = b;
        self.prev_a = a;
        if self.n2 < 3 {
            return;
        }
        if self.buf_a.is_empty() {
            self.block_start = self.n2;
        }
        self.buf_a.push_back(a);
        self.buf_aavg.push_back(a_avg);
        self.buf_fm.push_back(fm);
        self.mag_b.push_back(b.norm());
        if self.buf_a.len() < self.block_len {
            return;
        }
        self.measure();
        for _ in 0..self.hop {
            self.buf_a.pop_front();
            self.buf_aavg.pop_front();
            self.buf_fm.pop_front();
            self.mag_b.pop_front();
        }
        self.block_start += self.hop as u64;
    }

    fn tone(&self, v: &VecDeque<f64>, f: f64, mean: f64) -> (C64, f64) {
        let l = v.len();
        let mut q = C64::new(0.0, 0.0);
        let mut sw = 0.0;
        for (i, &x) in v.iter().enumerate() {
            let w = 0.5 - 0.5 * (TWO_PI * (i as f64 + 0.5) / l as f64).cos();
            let a = -TWO_PI * (f * (self.block_start + i as u64) as f64 / self.fs2).fract();
            q += C64::new(a.cos(), a.sin()) * (w * (x - mean));
            sw += w;
        }
        (q, sw)
    }

    fn marker_keying(&mut self, k: Option<usize>) {
        self.st.marker_keying = 0;
        self.st.marker_keying_ok = false;
        let Some(k) = k else { return };
        if self.mk_on_len[k].len() < 4 {
            return;
        }
        let (mut dots, mut dashes) = (0, 0);
        for &b in &self.mk_on_len[k] {
            let sec = b as f64 * 0.025;
            if sec < 0.18 {
                dots += 1;
            } else if sec > 0.25 && sec < 0.6 {
                dashes += 1;
            }
        }
        if dots + dashes + 1 < self.mk_on_len[k].len() {
            return;
        }
        self.st.marker_keying = if dashes > 0 && dots > 0 {
            2
        } else if dashes > 0 {
            1
        } else {
            3
        };
        self.st.marker_keying_ok = self.st.marker_keying as usize == k + 1;
    }

    fn markers(&mut self) -> bool {
        let mut best: Option<usize> = None;
        for k in 0..3 {
            if self.mk_hold[k] > 0.3 && best.is_none_or(|b| self.mk_hold[k] > self.mk_hold[b]) {
                best = Some(k);
            }
        }
        self.st.marker = best.map_or(0, |b| b + 1);
        self.st.marker_depth = best.map_or(0.0, |b| self.mk_hold[b]);
        self.marker_keying(best);
        let now = (self.st.marker, self.st.marker_keying_ok);
        if now.0 > 0 && now != self.last_marker && (now.1 || self.last_marker.0 != now.0) {
            let name = MARKER_NAMES[now.0 - 1];
            let mut d = Decode::new(
                self.id,
                format!(
                    "{} marker ({:.0} Hz){}",
                    name,
                    MARKER_HZ[now.0 - 1],
                    if now.1 { "" } else { ", keying not confirmed" }
                ),
            )
            .field("marker", name)
            .field("tone_hz", MARKER_HZ[now.0 - 1])
            .field("depth", format!("{:.2}", self.st.marker_depth))
            .field("keying_ok", now.1);
            if self.dial > 0.0 {
                d = d.field("frequency_mhz", format!("{:.3}", self.dial / 1e6));
            }
            self.pending.push(d);
        }
        if now.0 > 0 {
            self.last_marker = now;
        }
        best.is_some()
    }

    fn measure(&mut self) {
        let f = self.func();
        self.st.function = Some(f);
        let l = self.buf_a.len() as f64;
        let m_a = self.buf_a.iter().sum::<f64>() / l;
        let m_avg = self.buf_aavg.iter().sum::<f64>() / l;
        let m_f = self.buf_fm.iter().sum::<f64>() / l;
        let m_b = self.mag_b.iter().sum::<f64>() / l;
        let c = m_a.max(1e-12);
        let valid;
        match f {
            NavFunction::Vor => {
                let (qa, sw) = self.tone(&self.buf_aavg, 30.0, m_avg);
                let (qb, _) = self.tone(&self.buf_fm, 30.0, m_f);
                let am = 2.0 * qa.norm() / sw / c;
                let dev = 2.0 * qb.norm() / sw;
                let sub = 2.0 * m_b / c;
                self.st.am30 = am;
                self.st.fm_dev_hz = dev;
                self.st.sub9960 = sub;
                valid = am > 0.05 && sub > 0.05 && dev > 150.0;
                if valid {
                    let r = wrap360((qb * qa.conj()).arg() * 180.0 / PI);
                    self.radials.push_back(r);
                    if self.radials.len() > HIST {
                        self.radials.pop_front();
                    }
                    let u = C64::from_polar(1.0, r * PI / 180.0);
                    self.rad_smooth = if self.rad_smooth.norm() < 1e-9 {
                        u
                    } else {
                        self.rad_smooth + (u - self.rad_smooth) * 0.12
                    };
                    self.st.radial_raw_deg = r;
                    self.st.radial_deg = wrap360(self.rad_smooth.arg() * 180.0 / PI);
                    self.st.radial_std_deg = circ_std_deg(&self.radials);
                }
                self.st.vor_valid = valid;
                self.st.ils_valid = false;
            }
            NavFunction::Marker => {
                valid = self.markers();
                self.st.vor_valid = false;
                self.st.ils_valid = false;
            }
            _ => {
                let (q90, sw) = self.tone(&self.buf_a, 90.0, m_a);
                let (q150, _) = self.tone(&self.buf_a, 150.0, m_a);
                let m90 = 2.0 * q90.norm() / sw / c;
                let m150 = 2.0 * q150.norm() / sw / c;
                self.st.m90 = m90;
                self.st.m150 = m150;
                valid = m90 + m150 > 0.1;
                if valid {
                    let d = m90 - m150;
                    self.ddms.push_back(d);
                    if self.ddms.len() > HIST {
                        self.ddms.pop_front();
                    }
                    self.st.ddm = if self.have_ddm {
                        self.st.ddm + 0.25 * (d - self.st.ddm)
                    } else {
                        d
                    };
                    self.have_ddm = true;
                    let n = self.ddms.len() as f64;
                    let s: f64 = self.ddms.iter().sum();
                    let s2: f64 = self.ddms.iter().map(|v| v * v).sum();
                    self.st.ddm_std = if n > 1.0 {
                        (s2 / n - (s / n) * (s / n)).max(0.0).sqrt()
                    } else {
                        0.0
                    };
                }
                self.st.ils_valid = valid;
                self.st.vor_valid = false;
                self.markers();
            }
        }
        if valid {
            self.st.blocks_ok += 1;
        } else {
            self.st.blocks_bad += 1;
        }
        if self.n_power > 0 {
            self.level_db = db(self.power / self.n_power as f64) as f32;
        }
        self.power = 0.0;
        self.n_power = 0;
        self.table_due = true;
    }

    fn table(&self) -> TableOut {
        let s = &self.st;
        let mut rows: Vec<Vec<String>> = vec![
            vec!["Function".into(), self.func().name().into()],
            vec![
                "Carrier".into(),
                if s.acquired {
                    format!("{:+.0} Hz, C/N {:.1} dB", s.cfo_hz, s.cnr_db)
                } else {
                    "searching".into()
                },
            ],
        ];
        match self.func() {
            NavFunction::Vor => {
                rows.push(vec![
                    "Radial".into(),
                    if s.vor_valid {
                        format!(
                            "{:.1} deg (bearing to station {:.1}), spread {:.1}",
                            s.radial_deg,
                            wrap360(s.radial_deg + 180.0),
                            s.radial_std_deg
                        )
                    } else {
                        "-".into()
                    },
                ]);
                rows.push(vec![
                    "30 Hz".into(),
                    format!(
                        "AM {:.0} %, FM {:.0} Hz, subcarrier {:.0} %",
                        s.am30 * 100.0,
                        s.fm_dev_hz,
                        s.sub9960 * 100.0
                    ),
                ]);
            }
            NavFunction::Marker => {}
            _ => {
                rows.push(vec![
                    "DDM".into(),
                    if s.ils_valid {
                        format!("{:+.4} (spread {:.4})", s.ddm, s.ddm_std)
                    } else {
                        "-".into()
                    },
                ]);
                rows.push(vec![
                    "90 / 150 Hz".into(),
                    format!("{:.1} % / {:.1} %", s.m90 * 100.0, s.m150 * 100.0),
                ]);
            }
        }
        if self.func() != NavFunction::Vor {
            rows.push(vec![
                "Marker".into(),
                if s.marker > 0 {
                    format!(
                        "{} ({:.0} Hz), depth {:.0} %{}",
                        MARKER_NAMES[s.marker - 1],
                        MARKER_HZ[s.marker - 1],
                        s.marker_depth * 100.0,
                        if s.marker_keying_ok {
                            ", keying fits"
                        } else {
                            ""
                        }
                    )
                } else {
                    "-".into()
                },
            ]);
        }
        rows.push(vec![
            "Ident".into(),
            format!(
                "{} (reading {} {}, {:.1} WPM)",
                if s.ident.is_empty() { "-" } else { &s.ident },
                self.idr.partial(),
                if self.idr.key { "key down" } else { "" },
                self.idr.wpm()
            ),
        ]);
        TableOut {
            key: self.id.0.into(),
            title: if self.ils { "ILS".into() } else { "VOR".into() },
            columns: vec!["Item".into(), "Value".into()],
            rows,
        }
    }
}

impl Receiver for VorRx {
    fn mode(&self) -> ModeId {
        self.id
    }

    fn process(&mut self, iq: &[C32], out: &mut RxOutput) {
        for &x in iq {
            let x = clean(x, 2.0);
            self.power += x.norm_sqr() as f64;
            self.n_power += 1;
            self.at_fs1(C64::new(x.re as f64, x.im as f64));
        }
        out.decodes.append(&mut self.pending);
        self.decodes = self.decodes.saturating_add(out.decodes.len() as u64);
        if !self.aud.is_empty() {
            let mut pcm = Vec::with_capacity(self.aud.len());
            self.to48.push(&self.aud, RATE, true, &mut pcm);
            self.aud.clear();
            if !pcm.is_empty() {
                out.audio = Some(AudioBlock {
                    rate: 48_000,
                    channels: 1,
                    samples: pcm,
                });
            }
        }
        if self.table_due {
            self.table_due = false;
            out.tables.push(self.table());
        }
    }

    fn status(&self) -> RxStatus {
        let s = &self.st;
        let text = match self.func() {
            NavFunction::Vor if s.vor_valid => format!("radial {:.1}", s.radial_deg),
            NavFunction::Localizer | NavFunction::Glideslope if s.ils_valid => {
                format!("{} DDM {:+.3}", self.func().name(), s.ddm)
            }
            NavFunction::Marker if s.marker > 0 => {
                format!("{} marker", MARKER_NAMES[s.marker - 1])
            }
            f if s.acquired => format!("{}: carrier, no data", f.name()),
            _ => "no carrier".into(),
        };
        let text = if s.ident.is_empty() {
            text
        } else {
            format!("{} {}", s.ident, text)
        };
        RxStatus {
            locked: s.vor_valid || s.ils_valid || s.marker > 0,
            level_db: self.level_db,
            snr_db: if s.acquired { Some(s.cnr_db) } else { None },
            text,
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        let mut n = VorRx::new(self.ils);
        n.dial = self.dial;
        n.ils_force = self.ils_force;
        n.ident_filter = self.ident_filter;
        *self = n;
    }

    fn params(&self) -> Vec<Param> {
        let mut v = vec![Param::bool(
            "ident_filter",
            "Take the 1020 Hz ident out of the voice",
            self.ident_filter,
        )];
        if self.ils {
            let opts = ["auto", "localizer", "glide slope", "marker"];
            v.push(Param::choice(
                "function",
                "Measure",
                opts[self.ils_force as usize],
                &opts,
            ));
        }
        v
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        for p in self.params() {
            if p.key == key {
                p.kind.check(value)?;
                match key {
                    "ident_filter" => self.ident_filter = value == "true",
                    _ => {
                        self.ils_force = match value {
                            "localizer" => 1,
                            "glide slope" => 2,
                            "marker" => 3,
                            _ => 0,
                        }
                    }
                }
                return Ok(());
            }
        }
        Err(onair_core::Error::Unsupported(format!(
            "no setting \"{key}\""
        )))
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        let d = center + offset;
        self.dial = if d.is_finite() && d > 0.0 { d } else { 0.0 };
    }
}

// ------------------------------------------------------------------ generator

/// Test signal settings (see `vor_gen.h`).
#[derive(Clone, Debug)]
pub struct VorGenConfig {
    pub rate: f64,
    /// Carrier to noise in 25 kHz; >= 99: none.
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub amp: f64,
    pub seed: u64,
    /// 0 conventional VOR, 1 Doppler VOR, 2 localizer, 3 glide slope, 4 outer, 5 middle, 6 inner marker.
    pub kind: u8,
    pub radial_deg: f64,
    pub ddm: f64,
    pub tone30_hz: f64,
    pub sub_hz: f64,
    pub ident: String,
    pub ident_wpm: f64,
    pub ident_period: f64,
    pub ident_hz: f64,
    pub voice: bool,
    /// A reflection relative to the direct signal, dB (-99: none), its radial and its fading rate.
    pub refl_db: f64,
    pub refl_radial_deg: f64,
    pub refl_fade_hz: f64,
}

impl Default for VorGenConfig {
    fn default() -> Self {
        VorGenConfig {
            rate: RATE,
            snr_db: 40.0,
            cfo_hz: 0.0,
            amp: 0.2,
            seed: 1,
            kind: 0,
            radial_deg: 0.0,
            ddm: 0.0,
            tone30_hz: 30.0,
            sub_hz: 9960.0,
            ident: "DXB".into(),
            ident_wpm: 7.0,
            ident_period: 10.0,
            ident_hz: 1020.0,
            voice: true,
            refl_db: -99.0,
            refl_radial_deg: 0.0,
            refl_fade_hz: 0.0,
        }
    }
}

pub struct VorGen {
    id: ModeId,
    c: VorGenConfig,
    n: u64,
    carrier: C64,
    ph30: f64,
    ph_s: f64,
    ph_id: f64,
    ph90: f64,
    ph150: f64,
    ph_mk: f64,
    ph_refl: f64,
    sigma: f64,
    key: Vec<(f64, f64)>,
    key_len: f64,
    v1: Bq,
    v2: Bq,
    v_prev: f64,
    v_next: f64,
    v_phase: f64,
    v_rms: f64,
    syl: f64,
    rng: Noise,
    id_on: bool,
    mk_on: bool,
}

impl VorGen {
    pub fn new(id: ModeId, c: VorGenConfig) -> VorGen {
        let sigma = if c.snr_db >= 99.0 {
            0.0
        } else {
            (c.amp * c.amp / 10f64.powf(c.snr_db / 10.0) * c.rate / (2.0 * 25e3)).sqrt()
        };
        let (key, key_len) = if c.ident.is_empty() {
            (Vec::new(), 0.0)
        } else {
            morse_schedule(&c.ident, c.ident_wpm)
        };
        VorGen {
            id,
            n: 0,
            carrier: C64::new(1.0, 0.0),
            ph30: 0.0,
            ph_s: 0.0,
            ph_id: 0.0,
            ph90: 0.0,
            ph150: 0.0,
            ph_mk: 0.0,
            ph_refl: 1.0,
            sigma,
            key,
            key_len,
            v1: Bq::bandpass(700.0, 0.9, 16000.0),
            v2: Bq::bandpass(1600.0, 0.9, 16000.0),
            v_prev: 0.0,
            v_next: 0.0,
            v_phase: 1.0,
            v_rms: 0.05,
            syl: 0.0,
            rng: Noise::new(c.seed),
            id_on: false,
            mk_on: false,
            c,
        }
    }

    fn keyed(&self, t: f64) -> bool {
        if self.key.is_empty() || t < 0.5 {
            return false;
        }
        let tm = (t - 0.5) % self.c.ident_period.max(self.key_len + 0.5);
        self.key.iter().any(|&(a, b)| tm >= a && tm < b)
    }

    fn marker_keyed(&self, t: f64) -> bool {
        match self.c.kind {
            4 => t % 0.5 < 0.375,
            6 => t % (1.0 / 6.0) < 1.0 / 12.0,
            5 => {
                let m = t % (0.5 + 1.0 / 6.0);
                m < 0.375 || (0.5..0.5 + 1.0 / 12.0).contains(&m)
            }
            _ => false,
        }
    }

    fn voice_sample(&mut self) -> f64 {
        self.v_phase += 16000.0 / self.c.rate;
        while self.v_phase >= 1.0 {
            self.v_phase -= 1.0;
            self.v_prev = self.v_next;
            let w = self.rng.gauss();
            let y = self.v1.run(w) + 0.6 * self.v2.run(w);
            self.v_rms = 0.9995 * self.v_rms + 0.0005 * y * y;
            self.v_next = y / (self.v_rms + 1e-12).sqrt();
        }
        (self.v_prev + (self.v_next - self.v_prev) * self.v_phase) * self.syl * 0.45
    }

    fn envelope(&self, radial: f64, vox: f64) -> f64 {
        let r = radial.to_radians();
        let c = &self.c;
        let mut e = 1.0;
        match c.kind {
            0 => {
                e += 0.3 * (self.ph30 - r).cos() + 0.3 * (self.ph_s + 16.0 * self.ph30.sin()).cos()
            }
            1 => {
                e += 0.3 * self.ph30.cos() + 0.3 * (self.ph_s + 16.0 * (self.ph30 + r).sin()).cos()
            }
            2 => {
                e += (0.2 + c.ddm / 2.0) * self.ph90.cos() + (0.2 - c.ddm / 2.0) * self.ph150.cos()
            }
            3 => {
                e += (0.4 + c.ddm / 2.0) * self.ph90.cos() + (0.4 - c.ddm / 2.0) * self.ph150.cos()
            }
            _ => {}
        }
        if c.kind >= 4 {
            let f = match c.kind {
                4 => 400.0,
                5 => 1300.0,
                _ => 3000.0,
            };
            if self.mk_on {
                e += 0.95 * (self.ph_mk * f).cos();
            }
        } else {
            if self.id_on {
                e += 0.1 * self.ph_id.cos();
            }
            if c.kind <= 1 && c.voice {
                e += 0.2 * vox;
            }
        }
        e.max(0.0)
    }
}

impl Generator for VorGen {
    fn mode(&self) -> ModeId {
        self.id
    }

    fn generate(&mut self, out: &mut [C32]) {
        let rate = self.c.rate;
        let w_c = TWO_PI * self.c.cfo_hz / rate;
        let rot_c = C64::new(w_c.cos(), w_c.sin());
        let w30 = TWO_PI * self.c.tone30_hz / rate;
        let w_s = TWO_PI * self.c.sub_hz / rate;
        let w_id = TWO_PI * self.c.ident_hz / rate;
        let w90 = TWO_PI * 90.0 / rate;
        let w150 = TWO_PI * 150.0 / rate;
        let w_mk = TWO_PI / rate;
        let w_refl = TWO_PI * self.c.refl_fade_hz / rate;
        let a_refl = if self.c.refl_db > -98.0 {
            10f64.powf(self.c.refl_db / 20.0)
        } else {
            0.0
        };
        let wrap = |p: &mut f64, w: f64, top: f64| {
            *p += w;
            if *p >= top {
                *p -= top;
            }
        };
        for o in out.iter_mut() {
            if self.n & 63 == 0 {
                let t = self.n as f64 / rate;
                self.id_on = self.keyed(t);
                self.mk_on = self.marker_keyed(t);
                self.syl = (TWO_PI * 3.1 * t + 2.0 * (TWO_PI * 0.37 * t).sin())
                    .sin()
                    .max(0.0)
                    .powi(2);
                self.carrier /= self.carrier.norm();
            }
            let vox = if self.c.kind <= 1 && self.c.voice {
                self.voice_sample()
            } else {
                0.0
            };
            let mut s = self.carrier * (self.c.amp * self.envelope(self.c.radial_deg, vox));
            if a_refl > 0.0 {
                s += self.carrier
                    * C64::from_polar(1.0, self.ph_refl)
                    * (self.c.amp * a_refl * self.envelope(self.c.refl_radial_deg, vox));
            }
            if self.sigma > 0.0 {
                s += self.rng.cgauss(self.sigma);
            }
            *o = C32::new(s.re as f32, s.im as f32);
            self.n += 1;
            self.carrier *= rot_c;
            wrap(&mut self.ph30, w30, TWO_PI);
            wrap(&mut self.ph_s, w_s, TWO_PI);
            wrap(&mut self.ph_id, w_id, TWO_PI);
            wrap(&mut self.ph90, w90, TWO_PI);
            wrap(&mut self.ph150, w150, TWO_PI);
            wrap(&mut self.ph_mk, w_mk, TWO_PI * 10.0);
            wrap(&mut self.ph_refl, w_refl, TWO_PI);
        }
    }
}

/// The built-in VOR test signal: a conventional VOR on radial 135, ident DXB, 30 dB.
pub fn vor_test_gen() -> VorGen {
    VorGen::new(
        VOR_ID,
        VorGenConfig {
            radial_deg: 135.0,
            snr_db: 30.0,
            ..VorGenConfig::default()
        },
    )
}

/// The built-in ILS test signal: a localizer with DDM +0.05, ident IDXB, 30 dB.
pub fn ils_test_gen() -> VorGen {
    VorGen::new(
        ILS_ID,
        VorGenConfig {
            kind: 2,
            ddm: 0.05,
            ident: "IDXB".into(),
            voice: false,
            snr_db: 30.0,
            ..VorGenConfig::default()
        },
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(rx: &mut VorRx, g: &mut VorGen, secs: f64, block: usize) -> Vec<Decode> {
        let mut out = RxOutput::default();
        let mut v = Vec::new();
        let mut buf = vec![C32::default(); block];
        let mut done = 0usize;
        while done < (secs * RATE) as usize {
            g.generate(&mut buf);
            out.clear();
            rx.process(&buf, &mut out);
            v.append(&mut out.decodes);
            done += block;
        }
        v
    }

    fn vor_case(kind: u8, radial: f64, snr: f64, cfo: f64, sub_hz: f64) -> VorRx {
        let mut g = VorGen::new(
            VOR_ID,
            VorGenConfig {
                kind,
                radial_deg: radial,
                snr_db: snr,
                cfo_hz: cfo,
                sub_hz,
                tone30_hz: 30.0 * sub_hz / 9960.0,
                ..VorGenConfig::default()
            },
        );
        let mut rx = VorRx::new(false);
        let d = run(&mut rx, &mut g, 24.0, 4096);
        assert!(rx.st.vor_valid, "no radial");
        let err = ang_diff(rx.st.radial_deg, radial).abs();
        assert!(
            err < 1.5,
            "radial {} vs {radial} (snr {snr}, cfo {cfo})",
            rx.st.radial_deg
        );
        assert!(
            d.iter()
                .any(|x| x.fields.iter().any(|(k, v)| k == "ident" && v == "DXB")),
            "no ident: {d:?}"
        );
        rx
    }

    #[test]
    fn vor_radials() {
        for (r, snr) in [(0.0, 30.0), (135.0, 20.0), (271.5, 20.0)] {
            vor_case(0, r, snr, 0.0, 9960.0);
        }
    }

    #[test]
    fn vor_offset_doppler_and_clock() {
        // 3 kHz carrier offset, a Doppler VOR, and a 0.5 % fast clock of the 30 Hz and the subcarrier
        vor_case(0, 200.0, 20.0, 3000.0, 9960.0);
        vor_case(1, 45.0, 20.0, -1500.0, 9960.0);
        vor_case(0, 300.0, 20.0, 500.0, 9960.0 * 1.005);
    }

    #[test]
    fn localizer_and_glideslope() {
        let mut g = ils_test_gen();
        let mut rx = VorRx::new(true);
        rx.set_tuning(110.3e6, 0.0);
        let d = run(&mut rx, &mut g, 24.0, 4096);
        assert_eq!(rx.func(), NavFunction::Localizer);
        assert!(
            rx.st.ils_valid && (rx.st.ddm - 0.05).abs() < 0.004,
            "ddm {}",
            rx.st.ddm
        );
        assert!(d.iter().any(|x| x.summary.contains("IDXB")), "{d:?}");

        let mut g = VorGen::new(
            ILS_ID,
            VorGenConfig {
                kind: 3,
                ddm: -0.08,
                ident: String::new(),
                snr_db: 20.0,
                cfo_hz: -2000.0,
                ..VorGenConfig::default()
            },
        );
        let mut rx = VorRx::new(true);
        rx.set_tuning(332.0e6, 0.0);
        run(&mut rx, &mut g, 5.0, 4096);
        assert_eq!(rx.func(), NavFunction::Glideslope);
        assert!((rx.st.ddm + 0.08).abs() < 0.005, "ddm {}", rx.st.ddm);
    }

    #[test]
    fn markers() {
        for (kind, want) in [(4u8, 1usize), (5, 2), (6, 3)] {
            let mut g = VorGen::new(
                ILS_ID,
                VorGenConfig {
                    kind,
                    ident: String::new(),
                    snr_db: 25.0,
                    ..VorGenConfig::default()
                },
            );
            let mut rx = VorRx::new(true);
            rx.set_tuning(75.0e6, 0.0);
            let d = run(&mut rx, &mut g, 5.0, 4096);
            assert_eq!(rx.st.marker, want);
            assert!(rx.st.marker_keying_ok, "kind {kind}");
            assert!(!d.is_empty());
        }
    }

    #[test]
    fn block_sizes_agree() {
        let mut res = Vec::new();
        for b in [1usize, 37, 4096] {
            let mut g = vor_test_gen();
            let mut rx = VorRx::new(false);
            let d = run(&mut rx, &mut g, 18.0, b);
            res.push((
                d.iter().map(|x| x.summary.clone()).collect::<Vec<_>>(),
                (rx.st.radial_deg * 1e6).round(),
            ));
        }
        assert!(!res[0].0.is_empty());
        assert_eq!(res[0], res[1]);
        assert_eq!(res[0], res[2]);
    }

    #[test]
    fn bad_input() {
        for ils in [false, true] {
            let mut rx = VorRx::new(ils);
            let mut out = RxOutput::default();
            rx.process(&[], &mut out);
            rx.process(&vec![C32::new(f32::NAN, f32::INFINITY); 20000], &mut out);
            let mut n = Noise::new(3);
            let v: Vec<C32> = (0..60000)
                .map(|_| C32::new(n.gauss() as f32 * 1e6, n.gauss() as f32))
                .collect();
            rx.process(&v, &mut out);
            let _ = rx.status();
        }
        assert!(ils_is_localizer(110.3) && ils_is_localizer(108.15) && !ils_is_localizer(108.2));
        assert!(!ils_is_localizer(113.1));
    }
}
