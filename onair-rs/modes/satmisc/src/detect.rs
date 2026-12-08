// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Satellite carrier, channel and frame detection (port of `core/src/satmisc/satdetect_live.cpp`).
//!
//! Four methods, one per kind of system (see [`crate::systems`]):
//! * carriers: a [`LineTracker`] follows narrow lines; each is named from the system's channel list and, with orbital
//!   elements and a location loaded, matched to a satellite by its Doppler curve ([`crate::orbit::identify`]);
//! * channels: averaged spectra every 20 ms, the bins grouped into channels, a channel is active after two hits in a row;
//! * frame gap: the spectrum of the power envelope has lines at the frame rate and its harmonics (Starlink, 750 Hz);
//! * repeated sequence: the product of the signal and itself one frame earlier, folded over the frame (OneWeb, 1 ms).

use crate::common::{FwdFft, clean, db, hann, parse_f64};
use crate::line_tracker::{LineTrack, LineTracker, LineTrackerConfig};
use crate::orbit::{DopplerSample, IdOptions, Observer, Sat, identify, parse_tles};
use crate::systems::{Method, SatSystem};
use onair_core::{
    Complex32, Decode, Hz, ModeId, Param, Receiver, RxOutput, RxStatus, TableOut, TextOut,
};
use std::time::{SystemTime, UNIX_EPOCH};

const MAX_LINES: usize = 32;
const MAX_CHANS: usize = 48;
const PUB_SEC: f64 = 0.5;
/// Most bytes read from a TLE file.
const MAX_TLE_BYTES: u64 = 32 << 20;

fn log2_for(rate: f64, bin_hz: f64, lo: u32, hi: u32) -> u32 {
    let mut l = lo;
    while l < hi && rate / f64::from(1u32 << l) > bin_hz {
        l += 1;
    }
    l
}

/// A carrier as shown.
#[derive(Clone, Debug, Default)]
pub struct SdLine {
    pub id: u32,
    pub offset_hz: f64,
    pub mhz: f64,
    pub snr_db: f32,
    pub dur_sec: f64,
    pub drift_hz_s: f64,
    pub active: bool,
    pub channel: String,
    pub sat: String,
    pub norad: u64,
    pub rms_hz: f64,
    pub ambiguous: bool,
}

/// A channel as shown.
#[derive(Clone, Debug, Default)]
pub struct SdChan {
    pub offset_hz: f64,
    pub mhz: f64,
    pub width_hz: f64,
    pub snr_db: f32,
    pub duty: f32,
    pub bursts: u32,
    pub last_sec: f64,
    pub active: bool,
    pub channel: String,
}

/// The frame detector's state.
#[derive(Clone, Debug, Default)]
pub struct SdFrame {
    pub level_db: f32,
    pub measured_hz: f64,
    pub detected: bool,
}

#[derive(Clone, Copy, Default)]
struct ChanState {
    run: u32,
    duty: f32,
    on: bool,
    bursts: u32,
    snr: f32,
    width: f32,
    last: f64,
}

#[derive(Clone, Debug)]
struct Ident {
    track: u32,
    sat: String,
    norad: u64,
    rms: f64,
    ambiguous: bool,
    at_sec: f64,
}

const LAGS: usize = 3;

pub struct SatDetectRx {
    sys: &'static SatSystem,
    rate: f64,
    centre: f64,
    thr_req: f64,
    start_utc: f64,
    base_utc: Option<f64>,
    sats: Vec<Sat>,
    observer: Option<Observer>,
    lat: f64,
    lon: f64,
    alt_m: f64,
    tle_file: String,
    tle_note: String,
    n_in: u64,
    next_pub: u64,
    ok: u64,
    level: f64,
    note_sent: bool,
    // carriers
    lines: LineTracker,
    ended: Vec<SdLine>,
    reported: Vec<u32>,
    idents: Vec<Ident>,
    last_id_sec: f64,
    // channels
    chans: Vec<ChanState>,
    ch_n: usize,
    ch_m: usize,
    ch_count: usize,
    ch_fill: usize,
    ch_per_bin: usize,
    ch_buf: Vec<Complex32>,
    ch_work: Vec<Complex32>,
    ch_win: Vec<f32>,
    ch_acc: Vec<f32>,
    ch_fft: Option<FwdFft>,
    // frame gap
    env: Vec<f32>,
    env_fill: usize,
    env_decim: usize,
    env_acc: usize,
    env_sum: f32,
    env_rate: f64,
    env_avg: Vec<f32>,
    env_count: u32,
    env_fft: Option<FwdFft>,
    env_work: Vec<Complex32>,
    env_win: Vec<f32>,
    frame: SdFrame,
    // repeated sequence
    dly: Vec<Complex32>,
    dly_pos: usize,
    dly_len: usize,
    fold_bins: usize,
    fold_pos: usize,
    fold_n: u64,
    fold_acc: [Complex32; LAGS],
    fold_pow: f32,
    fold: [Vec<f32>; LAGS],
    fold_count: u32,
}

impl SatDetectRx {
    pub fn new(sys: &'static SatSystem) -> SatDetectRx {
        let mut r = SatDetectRx {
            sys,
            rate: sys.rate,
            centre: sys.def_mhz * 1e6,
            thr_req: 0.0,
            start_utc: 0.0,
            base_utc: None,
            sats: Vec::new(),
            observer: None,
            lat: 0.0,
            lon: 0.0,
            alt_m: 0.0,
            tle_file: String::new(),
            tle_note: String::new(),
            n_in: 0,
            next_pub: 0,
            ok: 0,
            level: 0.0,
            note_sent: false,
            lines: LineTracker::default(),
            ended: Vec::new(),
            reported: Vec::new(),
            idents: Vec::new(),
            last_id_sec: 0.0,
            chans: Vec::new(),
            ch_n: 0,
            ch_m: 1,
            ch_count: 0,
            ch_fill: 0,
            ch_per_bin: 1,
            ch_buf: Vec::new(),
            ch_work: Vec::new(),
            ch_win: Vec::new(),
            ch_acc: Vec::new(),
            ch_fft: None,
            env: Vec::new(),
            env_fill: 0,
            env_decim: 1,
            env_acc: 0,
            env_sum: 0.0,
            env_rate: 0.0,
            env_avg: Vec::new(),
            env_count: 0,
            env_fft: None,
            env_work: Vec::new(),
            env_win: Vec::new(),
            frame: SdFrame::default(),
            dly: Vec::new(),
            dly_pos: 0,
            dly_len: 1,
            fold_bins: 64,
            fold_pos: 0,
            fold_n: 0,
            fold_acc: [Complex32::new(0.0, 0.0); LAGS],
            fold_pow: 0.0,
            fold: [Vec::new(), Vec::new(), Vec::new()],
            fold_count: 0,
        };
        r.setup();
        r
    }

    /// The same receiver at another input rate (tests).
    pub fn with_rate(sys: &'static SatSystem, rate: f64) -> SatDetectRx {
        let mut r = SatDetectRx::new(sys);
        if rate.is_finite() && rate >= 1000.0 {
            r.rate = rate;
            r.setup();
        }
        r
    }

    /// Orbital elements and the receiving place, for the Doppler match.
    pub fn set_satellites(&mut self, sats: Vec<Sat>, obs: Observer) {
        self.sats = sats;
        self.lat = obs.lat_deg;
        self.lon = obs.lon_deg;
        self.alt_m = obs.alt_km * 1000.0;
        self.observer = Some(obs);
    }

    /// Unix time of the first sample (0: the clock at the first sample).
    pub fn set_start_utc(&mut self, t: f64) {
        self.start_utc = if t.is_finite() && t > 0.0 { t } else { 0.0 };
        self.base_utc = (self.start_utc > 0.0).then_some(self.start_utc);
    }

    pub fn frame_state(&self) -> &SdFrame {
        &self.frame
    }

    fn thr(&self) -> f64 {
        if self.thr_req > 0.0 {
            self.thr_req
        } else {
            self.sys.threshold_db
        }
    }

    fn setup(&mut self) {
        self.n_in = 0;
        self.next_pub = 0;
        self.ok = 0;
        self.ended.clear();
        self.reported.clear();
        self.idents.clear();
        self.last_id_sec = 0.0;
        self.base_utc = (self.start_utc > 0.0).then_some(self.start_utc);
        let rate = self.rate;
        match self.sys.method {
            Method::Carrier => {
                let l2 = log2_for(rate, self.sys.bin_hz, 8, 20);
                let n = f64::from(1u32 << l2);
                let bin = rate / n;
                let c = LineTrackerConfig {
                    rate,
                    fft_log2: l2,
                    average: ((0.25 * rate / (n / 2.0)).round() as usize).max(1),
                    threshold_db: self.thr(),
                    min_dur_sec: 5.0,
                    min_points: 8,
                    gap_sec: 5.0,
                    max_slope_hz_s: 8e-6 * self.sys.def_mhz * 1e3 * 4.0 + 20.0 * bin,
                    ..LineTrackerConfig::default()
                };
                self.lines.configure(c);
            }
            Method::Channel => {
                let n = 1usize << log2_for(rate, self.sys.bin_hz, 8, 18);
                self.ch_n = n;
                self.ch_fill = 0;
                self.ch_buf = vec![Complex32::new(0.0, 0.0); n];
                self.ch_work = vec![Complex32::new(0.0, 0.0); n];
                self.ch_win = hann(n);
                self.ch_acc = vec![0.0; n];
                self.ch_count = 0;
                self.ch_m = ((0.02 * rate / n as f64) as usize).max(2);
                self.ch_per_bin =
                    ((self.sys.channel_hz / (rate / n as f64)).round() as usize).max(1);
                self.chans = vec![ChanState::default(); n / self.ch_per_bin + 1];
                self.ch_fft = Some(FwdFft::new(n));
            }
            Method::FrameGap => {
                self.frame = SdFrame {
                    measured_hz: 0.0,
                    ..SdFrame::default()
                };
                self.env_decim = ((rate / 200e3) as usize).max(1);
                self.env_rate = rate / self.env_decim as f64;
                let n = 1usize << 16;
                self.env = vec![0.0; n];
                self.env_avg = vec![0.0; n];
                self.env_work = vec![Complex32::new(0.0, 0.0); n];
                self.env_win = hann(n);
                self.env_fft = Some(FwdFft::new(n));
                self.env_fill = 0;
                self.env_acc = 0;
                self.env_sum = 0.0;
                self.env_count = 0;
            }
            Method::RepeatSeq => {
                self.frame = SdFrame::default();
                self.dly_len = ((rate / self.sys.frame_hz).round() as usize).max(4);
                self.dly = vec![Complex32::new(0.0, 0.0); self.dly_len + 1];
                self.dly_pos = 0;
                self.fold_bins = 64;
                for f in self.fold.iter_mut() {
                    *f = vec![0.0; self.fold_bins];
                }
                self.fold_n = 0;
                self.fold_pos = 0;
                self.fold_acc = [Complex32::new(0.0, 0.0); LAGS];
                self.fold_pow = 0.0;
                self.fold_count = 0;
            }
        }
    }

    fn now_sec(&self) -> f64 {
        self.n_in as f64 / self.rate
    }

    fn channel_name(&self, offset_hz: f64) -> String {
        if self.centre <= 0.0 {
            return String::new();
        }
        let mhz = (self.centre + offset_hz) / 1e6;
        // a low orbit's Doppler keeps a carrier within about 25 ppm of its channel
        let mut bd = 0.0035f64.max(3e-5 * mhz);
        let mut best = "";
        for c in self.sys.channels {
            let d = (c.mhz - mhz).abs();
            if d < bd {
                bd = d;
                best = c.name;
            }
        }
        best.to_owned()
    }

    fn mhz_of(&self, offset_hz: f64) -> f64 {
        if self.centre > 0.0 {
            (self.centre + offset_hz) / 1e6
        } else {
            0.0
        }
    }

    fn line_of(&self, tr: &LineTrack, active: bool) -> SdLine {
        let mut l = SdLine {
            id: tr.id,
            offset_hz: tr.last_hz(),
            snr_db: tr.peak_snr_db,
            dur_sec: tr.duration_sec(),
            active,
            ..SdLine::default()
        };
        l.mhz = self.mhz_of(l.offset_hz);
        l.channel = self.channel_name(l.offset_hz);
        if tr.pts.len() >= 2 {
            let m = tr.pts.len().min(16);
            let a = tr.pts[tr.pts.len() - m];
            let b = tr.pts[tr.pts.len() - 1];
            if b.t > a.t {
                l.drift_hz_s = (b.hz - a.hz) / (b.t - a.t);
            }
        }
        if let Some(id) = self.idents.iter().find(|i| i.track == tr.id) {
            l.sat = id.sat.clone();
            l.norad = id.norad;
            l.rms_hz = id.rms;
            l.ambiguous = id.ambiguous;
        }
        l
    }

    /// Match a track to a satellite; Some when one fits.
    fn match_track(&self, tr: &LineTrack) -> Option<Ident> {
        if !self.sys.tle_match
            || tr.duration_sec() < 30.0
            || self.centre <= 0.0
            || self.sats.is_empty()
        {
            return None;
        }
        let obs = self.observer?;
        let base = self.base_utc?;
        let v: Vec<DopplerSample> = tr
            .pts
            .iter()
            .map(|q| DopplerSample {
                t: base + q.t,
                hz: q.hz,
            })
            .collect();
        let first = tr.pts.first()?.hz;
        let o = IdOptions {
            ref_hz: self.centre + first,
            fit_offset: true,
            good_rms_hz: 60.0,
            ..IdOptions::default()
        };
        let r = identify(&self.sats, &obs, &v, &o);
        let b = r.ranked.first().filter(|_| r.ok)?;
        Some(Ident {
            track: tr.id,
            sat: b.name.clone(),
            norad: b.norad,
            rms: b.rms_hz,
            ambiguous: r.ambiguous,
            at_sec: tr.end_sec,
        })
    }

    fn id_decode(&self, l: &SdLine) -> Decode {
        let mut d = Decode::new(
            ModeId(self.sys.id),
            format!(
                "{:.4} MHz is {} (NORAD {}), fit {:.0} Hz rms{}",
                l.mhz,
                l.sat,
                l.norad,
                l.rms_hz,
                if l.ambiguous { ", ambiguous" } else { "" }
            ),
        )
        .field("satellite", &l.sat)
        .field("norad", l.norad)
        .field("rms_hz", format!("{:.1}", l.rms_hz))
        .field("ambiguous", l.ambiguous);
        if l.mhz > 0.0 {
            d = d.field("mhz", format!("{:.5}", l.mhz));
        }
        d
    }

    fn line_decode(&self, l: &SdLine) -> Decode {
        let place = if l.mhz > 0.0 {
            format!("{:.5} MHz", l.mhz)
        } else {
            format!("{:+.0} Hz", l.offset_hz)
        };
        let ch = if l.channel.is_empty() {
            String::new()
        } else {
            format!(" ({})", l.channel)
        };
        Decode::new(
            ModeId(self.sys.id),
            format!(
                "Carrier at {place}{ch}, SNR {:.0} dB, drift {:+.1} Hz/s",
                l.snr_db, l.drift_hz_s
            ),
        )
        .field("offset_hz", format!("{:.1}", l.offset_hz))
        .field("mhz", format!("{:.5}", l.mhz))
        .field("snr_db", format!("{:.1}", l.snr_db))
        .field("drift_hz_s", format!("{:.2}", l.drift_hz_s))
        .field("channel", &l.channel)
    }

    fn carrier(&mut self, x: &[Complex32], out: &mut RxOutput) {
        self.lines.push(x);
        for tr in self.lines.take_finished() {
            let had = self.idents.iter().any(|i| i.track == tr.id);
            if let Some(id) = self.match_track(&tr) {
                self.idents.retain(|i| i.track != tr.id);
                self.idents.push(id);
            }
            let l = self.line_of(&tr, false);
            if !self.reported.contains(&tr.id) {
                out.decodes.push(self.line_decode(&l));
            }
            if !had && !l.sat.is_empty() {
                out.decodes.push(self.id_decode(&l));
            }
            self.reported.retain(|&i| i != tr.id);
            self.idents.retain(|i| i.track != tr.id);
            self.ok += 1;
            self.ended.insert(0, l);
            self.ended.truncate(MAX_LINES / 2);
        }
        // confirmed carriers: one decode each
        let fresh: Vec<SdLine> = self
            .lines
            .active()
            .iter()
            .filter(|t| {
                t.duration_sec() >= 5.0 && t.pts.len() >= 8 && !self.reported.contains(&t.id)
            })
            .map(|t| self.line_of(t, true))
            .collect();
        for l in fresh {
            if self.reported.len() >= 256 {
                self.reported.remove(0);
            }
            self.reported.push(l.id);
            out.decodes.push(self.line_decode(&l));
        }
        // active carriers: the two strongest long ones are matched every 10 s of signal
        let t = self.lines.time_sec();
        if self.sys.tle_match && !self.sats.is_empty() && t - self.last_id_sec >= 10.0 {
            self.last_id_sec = t;
            let mut cand: Vec<&LineTrack> = self
                .lines
                .active()
                .iter()
                .filter(|t| t.duration_sec() >= 30.0)
                .collect();
            cand.sort_by(|a, b| b.peak_snr_db.total_cmp(&a.peak_snr_db));
            let found: Vec<Ident> = cand
                .iter()
                .take(2)
                .filter_map(|t| self.match_track(t))
                .collect();
            for id in found {
                let prev = self.idents.iter().position(|i| i.track == id.track);
                let changed = prev.is_none_or(|p| self.idents[p].norad != id.norad);
                if let Some(p) = prev {
                    self.idents.remove(p);
                }
                let track = id.track;
                self.idents.push(id);
                if let Some(tr) = self
                    .lines
                    .active()
                    .iter()
                    .find(|t| t.id == track)
                    .filter(|_| changed)
                {
                    let l = self.line_of(tr, true);
                    out.decodes.push(self.id_decode(&l));
                }
            }
            let live: Vec<u32> = self.lines.active().iter().map(|t| t.id).collect();
            self.idents
                .retain(|i| live.contains(&i.track) || t - i.at_sec < 30.0);
            self.idents.truncate(64);
        }
    }

    fn channel_frame(&mut self, out: &mut RxOutput) {
        let n = self.ch_n;
        for i in 0..n {
            self.ch_work[i] = self.ch_buf[i] * self.ch_win[i];
        }
        if let Some(f) = self.ch_fft.as_mut() {
            f.run(&mut self.ch_work);
        }
        for i in 0..n {
            self.ch_acc[i] += self.ch_work[(i + n / 2) % n].norm_sqr();
        }
        self.ch_count += 1;
        if self.ch_count < self.ch_m {
            return;
        }
        self.ch_count = 0;
        let m = self.ch_m as f32;
        let avg: Vec<f32> = self.ch_acc.iter().map(|v| v / m).collect();
        self.ch_acc.iter_mut().for_each(|v| *v = 0.0);
        let t = self.now_sec();
        let mut s = avg.clone();
        let k = s.len() * 2 / 5;
        let (_, fl, _) = s.select_nth_unstable_by(k, |a, b| a.total_cmp(b));
        let floor_p = fl.max(1e-20);
        let bin_hz = self.rate / n as f64;
        let log_n = (100.0 * n as f64).ln();
        let chm = self.ch_m as f64;
        let on = (10f64.powf(self.thr() / 10.0))
            .max(1.5 * (1.0 + (2.0 * log_n / chm).sqrt() + log_n / chm)) as f32;
        let dt = (n * self.ch_m) as f64 / self.rate;
        for c in 0..self.chans.len() {
            let b0 = c * self.ch_per_bin;
            let b1 = (b0 + self.ch_per_bin).min(n);
            let mut mx = 0f32;
            let mut n_on = 0;
            for &v in avg.get(b0..b1).unwrap_or(&[]) {
                mx = mx.max(v);
                if v > on * floor_p {
                    n_on += 1;
                }
            }
            let offset = (b0 as f64 + self.ch_per_bin as f64 / 2.0) * bin_hz - self.rate / 2.0;
            let st = &mut self.chans[c];
            let hit = mx > on * floor_p;
            st.run = if hit { (st.run + 1).min(100) } else { 0 };
            let active = st.run >= 2;
            st.duty =
                (st.duty + if active { 1.0 } else { -1.0 } * dt as f32 / 20.0).clamp(0.0, 1.0);
            let mut first = false;
            if active {
                if !st.on {
                    st.bursts += 1;
                    first = st.bursts == 1;
                    self.ok += 1;
                }
                st.last = t;
                st.snr = 10.0 * (mx / floor_p).log10();
                st.width = (n_on as f64 * bin_hz) as f32;
            }
            st.on = active;
            if first {
                let (snr, width) = (st.snr, st.width);
                let mhz = self.mhz_of(offset);
                let name = self.channel_name(offset);
                let place = if mhz > 0.0 {
                    format!("{mhz:.4} MHz")
                } else {
                    format!("{offset:+.0} Hz")
                };
                let nm = if name.is_empty() {
                    String::new()
                } else {
                    format!(" ({name})")
                };
                out.decodes.push(
                    Decode::new(
                        ModeId(self.sys.id),
                        format!(
                            "Active channel at {place}{nm}, {width:.0} Hz wide, SNR {snr:.0} dB"
                        ),
                    )
                    .field("offset_hz", format!("{offset:.0}"))
                    .field("mhz", format!("{mhz:.5}"))
                    .field("width_hz", format!("{width:.0}"))
                    .field("snr_db", format!("{snr:.1}"))
                    .field("channel", name),
                );
            }
        }
    }

    fn channels(&mut self, x: &[Complex32], out: &mut RxOutput) {
        for &v in x {
            self.ch_buf[self.ch_fill] = v;
            self.ch_fill += 1;
            if self.ch_fill == self.ch_n {
                self.channel_frame(out);
                self.ch_fill = 0;
            }
        }
    }

    fn frame_gap(&mut self, x: &[Complex32], out: &mut RxOutput) {
        for v in x {
            self.env_sum += v.norm_sqr();
            self.env_acc += 1;
            if self.env_acc < self.env_decim {
                continue;
            }
            self.env[self.env_fill] = self.env_sum / self.env_decim as f32;
            self.env_fill += 1;
            self.env_acc = 0;
            self.env_sum = 0.0;
            if self.env_fill == self.env.len() {
                self.env_fill = 0;
                self.env_block(out);
            }
        }
    }

    /// A power envelope block: its spectrum is added to the running average, and the frame rate's harmonics are
    /// compared with their neighbourhood over a small range of clock errors.
    fn env_block(&mut self, out: &mut RxOutput) {
        let n = self.env.len();
        let mean = self.env.iter().map(|&v| f64::from(v)).sum::<f64>() / n as f64;
        for i in 0..n {
            self.env_work[i] = Complex32::new(
                ((f64::from(self.env[i]) - mean) * f64::from(self.env_win[i])) as f32,
                0.0,
            );
        }
        if let Some(f) = self.env_fft.as_mut() {
            f.run(&mut self.env_work);
        }
        for i in 0..n {
            self.env_avg[i] += self.env_work[i].norm_sqr();
        }
        self.env_count += 1;
        let bin_h = self.env_rate / n as f64;
        let mut best_ratio = 0.0;
        let mut best_rate = 0.0;
        let mut nb: Vec<f32> = Vec::with_capacity(62);
        let mut ppm = -60.0;
        while ppm <= 60.0 {
            let fr = self.sys.frame_hz * (1.0 + ppm * 1e-6);
            let (mut sum, mut rf) = (0.0f64, 0.0f64);
            for h in 1..=8 {
                let bi = (fr * f64::from(h) / bin_h).round() as usize;
                if bi + 40 >= n / 2 || bi < 45 {
                    continue;
                }
                let pk = self.env_avg[bi - 1..=bi + 1]
                    .iter()
                    .fold(0f32, |a, &b| a.max(b));
                nb.clear();
                for j in 10..=40 {
                    nb.push(self.env_avg[bi + j]);
                    nb.push(self.env_avg[bi - j]);
                }
                let k = nb.len() / 2;
                let (_, med, _) = nb.select_nth_unstable_by(k, |a, b| a.total_cmp(b));
                sum += f64::from(pk);
                rf += f64::from(*med);
            }
            if rf > 0.0 && sum / rf > best_ratio {
                best_ratio = sum / rf;
                best_rate = fr;
            }
            ppm += 4.0;
        }
        let lv = db(best_ratio.max(1e-6)) as f32;
        self.frame.level_db = lv;
        self.frame.measured_hz = best_rate;
        let need = self.thr() - 3.0;
        if self.env_count >= 4 {
            let det = f64::from(lv) > need;
            self.frame_edge(det, out);
        }
    }

    fn frame_edge(&mut self, det: bool, out: &mut RxOutput) {
        if det && !self.frame.detected {
            self.ok += 1;
            out.decodes.push(
                Decode::new(
                    ModeId(self.sys.id),
                    format!(
                        "{}: frame structure detected, {:.2} Hz, {:.1} dB",
                        self.sys.name, self.frame.measured_hz, self.frame.level_db
                    ),
                )
                .field("frame_hz", format!("{:.3}", self.frame.measured_hz))
                .field("level_db", format!("{:.1}", self.frame.level_db)),
            );
        }
        self.frame.detected = det;
    }

    fn repeat_seq(&mut self, x: &[Complex32], out: &mut RxOutput) {
        let d = self.dly_len + 1;
        for &v in x {
            let p = self.dly_pos;
            let p0 = self.dly[p];
            let p1 = self.dly[if p + 1 < d { p + 1 } else { 0 }];
            let p2 = self.dly[if p + 2 < d { p + 2 } else { p + 2 - d }];
            self.dly[p] = v;
            self.dly_pos = if p + 1 == d { 0 } else { p + 1 };
            self.fold_acc[0] += v * p0.conj();
            self.fold_acc[1] += v * p1.conj();
            self.fold_acc[2] += v * p2.conj();
            self.fold_pow += v.norm_sqr();
            let pos = ((self.fold_n % self.dly_len as u64) * self.fold_bins as u64
                / self.dly_len as u64) as usize;
            self.fold_n += 1;
            if pos != self.fold_pos {
                let pw = self.fold_pow.max(1e-20);
                for k in 0..LAGS {
                    self.fold[k][self.fold_pos] += self.fold_acc[k].norm() / pw;
                    self.fold_acc[k] = Complex32::new(0.0, 0.0);
                }
                self.fold_pow = 0.0;
                if pos == 0 {
                    self.fold_count += 1;
                    if self.fold_count.is_multiple_of(400) {
                        self.fold_eval(out);
                    }
                }
                self.fold_pos = pos;
            }
        }
    }

    fn fold_eval(&mut self, out: &mut RxOutput) {
        let mut z = 0f32;
        for f in &self.fold {
            let mut s = f.clone();
            let k = s.len() / 2;
            let (_, med, _) = s.select_nth_unstable_by(k, |a, b| a.total_cmp(b));
            let med = med.max(1e-12);
            let pk = f.iter().fold(0f32, |a, &b| a.max(b));
            let dev = (f.iter().map(|v| (v - med).abs()).sum::<f32>() / f.len() as f32).max(1e-12);
            z = z.max((pk - med) / dev);
        }
        self.frame.level_db = 10.0 * z.max(1e-3).log10();
        self.frame.measured_hz = self.sys.frame_hz;
        let det = f64::from(self.frame.level_db) > self.thr() + 3.0;
        self.frame_edge(det, out);
        self.fold_count = 0;
        for f in self.fold.iter_mut() {
            f.iter_mut().for_each(|v| *v = 0.0);
        }
    }

    /// The carriers shown now: active ones (2.5 s or more), then the ended ones.
    pub fn current_lines(&self) -> Vec<SdLine> {
        let mut v: Vec<SdLine> = self
            .lines
            .active()
            .iter()
            .filter(|t| t.duration_sec() >= 2.5)
            .take(MAX_LINES / 2)
            .map(|t| self.line_of(t, true))
            .collect();
        v.sort_by(|a, b| b.snr_db.total_cmp(&a.snr_db));
        v.extend(self.ended.iter().cloned());
        v
    }

    /// The channels heard so far, active first.
    pub fn current_channels(&self) -> Vec<SdChan> {
        let bin = self.rate / self.ch_n.max(1) as f64;
        let mut v: Vec<SdChan> = self
            .chans
            .iter()
            .enumerate()
            .filter(|(_, s)| s.bursts > 0)
            .map(|(c, s)| {
                let off = (c * self.ch_per_bin) as f64 * bin + self.ch_per_bin as f64 / 2.0 * bin
                    - self.rate / 2.0;
                SdChan {
                    offset_hz: off,
                    mhz: self.mhz_of(off),
                    width_hz: f64::from(s.width),
                    snr_db: s.snr,
                    duty: s.duty,
                    bursts: s.bursts,
                    last_sec: s.last,
                    active: s.on,
                    channel: self.channel_name(off),
                }
            })
            .collect();
        v.sort_by(|a, b| b.active.cmp(&a.active).then(b.snr_db.total_cmp(&a.snr_db)));
        v.truncate(MAX_CHANS);
        v
    }

    fn publish(&mut self, out: &mut RxOutput) {
        let f1 = |v: f64| format!("{v:.1}");
        match self.sys.method {
            Method::Carrier => {
                let rows = self
                    .current_lines()
                    .iter()
                    .map(|l| {
                        vec![
                            if l.mhz > 0.0 {
                                format!("{:.5}", l.mhz)
                            } else {
                                String::new()
                            },
                            f1(l.offset_hz),
                            format!("{:+.2}", l.drift_hz_s),
                            f1(f64::from(l.snr_db)),
                            format!("{:.0}", l.dur_sec),
                            l.channel.clone(),
                            l.sat.clone(),
                            if l.norad > 0 {
                                l.norad.to_string()
                            } else {
                                String::new()
                            },
                            if l.sat.is_empty() {
                                String::new()
                            } else {
                                f1(l.rms_hz)
                            },
                            if l.active { "on" } else { "ended" }.to_owned(),
                        ]
                    })
                    .collect();
                out.tables.push(TableOut {
                    key: "carriers".into(),
                    title: format!("{}: carriers", self.sys.name),
                    columns: [
                        "MHz",
                        "Offset Hz",
                        "Drift Hz/s",
                        "SNR dB",
                        "Seconds",
                        "Channel",
                        "Satellite",
                        "NORAD",
                        "Fit rms Hz",
                        "State",
                    ]
                    .map(String::from)
                    .to_vec(),
                    rows,
                });
            }
            Method::Channel => {
                let rows = self
                    .current_channels()
                    .iter()
                    .map(|c| {
                        vec![
                            if c.mhz > 0.0 {
                                format!("{:.4}", c.mhz)
                            } else {
                                String::new()
                            },
                            format!("{:.0}", c.offset_hz),
                            format!("{:.0}", c.width_hz),
                            f1(f64::from(c.snr_db)),
                            format!("{:.0}", c.duty * 100.0),
                            c.bursts.to_string(),
                            f1(c.last_sec),
                            c.channel.clone(),
                            if c.active { "on" } else { "" }.to_owned(),
                        ]
                    })
                    .collect();
                out.tables.push(TableOut {
                    key: "channels".into(),
                    title: format!("{}: channels", self.sys.name),
                    columns: [
                        "MHz",
                        "Offset Hz",
                        "Width Hz",
                        "SNR dB",
                        "Duty %",
                        "Bursts",
                        "Last s",
                        "Channel",
                        "Active",
                    ]
                    .map(String::from)
                    .to_vec(),
                    rows,
                });
            }
            Method::FrameGap | Method::RepeatSeq => {
                out.tables.push(TableOut {
                    key: "frames".into(),
                    title: format!("{}: frame detector", self.sys.name),
                    columns: ["System", "Frame Hz", "Measured Hz", "Level dB", "Detected"]
                        .map(String::from)
                        .to_vec(),
                    rows: vec![vec![
                        self.sys.name.to_owned(),
                        format!("{:.1}", self.sys.frame_hz),
                        format!("{:.3}", self.frame.measured_hz),
                        f1(f64::from(self.frame.level_db)),
                        if self.frame.detected { "yes" } else { "no" }.to_owned(),
                    ]],
                });
            }
        }
    }
}

impl Receiver for SatDetectRx {
    fn mode(&self) -> ModeId {
        ModeId(self.sys.id)
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        if !self.note_sent {
            self.note_sent = true;
            out.text.push(TextOut {
                channel: "about".into(),
                text: format!("{}\n", self.sys.note),
            });
        }
        if self.base_utc.is_none() {
            let now = SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .map_or(0.0, |d| d.as_secs_f64());
            self.base_utc = Some(now - self.now_sec());
        }
        // bounded pieces, so the publish cadence does not depend on the block size
        let piece = ((PUB_SEC * self.rate) as usize).max(1);
        let mut buf: Vec<Complex32> = Vec::with_capacity(iq.len().min(piece));
        for chunk in iq.chunks(piece) {
            buf.clear();
            buf.extend(chunk.iter().map(|&v| clean(v)));
            let p: f64 =
                buf.iter().map(|v| f64::from(v.norm_sqr())).sum::<f64>() / buf.len() as f64;
            self.level = 0.9 * self.level + 0.1 * p;
            let before = self.n_in;
            let left = self.next_pub.saturating_sub(before).max(1) as usize;
            // split at the publish instant
            let (a, b) = buf.split_at(left.min(buf.len()));
            for part in [a, b] {
                if part.is_empty() {
                    continue;
                }
                self.n_in += part.len() as u64;
                match self.sys.method {
                    Method::Carrier => self.carrier(part, out),
                    Method::Channel => self.channels(part, out),
                    Method::FrameGap => self.frame_gap(part, out),
                    Method::RepeatSeq => self.repeat_seq(part, out),
                }
                if self.n_in >= self.next_pub {
                    self.next_pub = self.n_in + (PUB_SEC * self.rate) as u64;
                    self.publish(out);
                }
            }
        }
    }

    fn status(&self) -> RxStatus {
        let (locked, snr, text) = match self.sys.method {
            Method::Carrier => {
                let l = self.current_lines();
                let act: Vec<&SdLine> = l.iter().filter(|x| x.active).collect();
                match act.first() {
                    Some(b) => (
                        true,
                        Some(b.snr_db),
                        format!(
                            "{} carrier(s); strongest {:+.0} Hz{}{}",
                            act.len(),
                            b.offset_hz,
                            if b.channel.is_empty() {
                                String::new()
                            } else {
                                format!(" {}", b.channel)
                            },
                            if b.sat.is_empty() {
                                String::new()
                            } else {
                                format!(" = {}", b.sat)
                            }
                        ),
                    ),
                    None => (
                        false,
                        None,
                        format!("searching for carriers{}", self.tle_note_text()),
                    ),
                }
            }
            Method::Channel => {
                let c = self.current_channels();
                let n = c.iter().filter(|x| x.active).count();
                (
                    n > 0,
                    c.first().map(|x| x.snr_db),
                    format!("{} channel(s) heard, {n} active now", c.len()),
                )
            }
            _ => (
                self.frame.detected,
                Some(self.frame.level_db),
                format!(
                    "{} frame structure, {:.1} dB",
                    if self.frame.detected {
                        "detected"
                    } else {
                        "no"
                    },
                    self.frame.level_db
                ),
            ),
        };
        RxStatus {
            locked,
            level_db: db(self.level) as f32,
            snr_db: snr,
            text,
            decodes: self.ok,
        }
    }

    fn reset(&mut self) {
        self.setup();
    }

    fn params(&self) -> Vec<Param> {
        let mut v = vec![Param::float(
            "threshold_db",
            "Threshold dB (0: default)",
            self.thr_req,
            0.0,
            60.0,
        )];
        if self.sys.tle_match {
            v.push(Param::text(
                "tle_file",
                "Orbital elements file (TLE)",
                &self.tle_file,
            ));
            v.push(Param::float("lat", "Latitude", self.lat, -90.0, 90.0));
            v.push(Param::float("lon", "Longitude", self.lon, -180.0, 180.0));
            v.push(Param::float(
                "alt_m", "Height m", self.alt_m, -500.0, 10000.0,
            ));
            v.push(Param::float(
                "start_utc",
                "Start time, unix s (0: now)",
                self.start_utc,
                0.0,
                1e11,
            ));
        }
        v
    }

    fn set_param(&mut self, key: &str, value: &str) -> onair_core::Result<()> {
        match key {
            "threshold_db" => {
                self.thr_req = parse_f64(key, value, 0.0, 60.0)?;
                self.setup();
            }
            "tle_file" if self.sys.tle_match => {
                let path = value.trim();
                if path.is_empty() {
                    self.sats.clear();
                    self.tle_file.clear();
                    self.tle_note.clear();
                    return Ok(());
                }
                use std::io::Read;
                let f = std::fs::File::open(path)?;
                let mut s = String::new();
                f.take(MAX_TLE_BYTES).read_to_string(&mut s)?;
                let sats = parse_tles(&s);
                if sats.is_empty() {
                    return Err(onair_core::Error::Format(format!(
                        "no element sets in {path}"
                    )));
                }
                self.tle_note = format!("{} satellites loaded", sats.len());
                self.sats = sats;
                self.tle_file = path.to_owned();
            }
            "lat" | "lon" | "alt_m" if self.sys.tle_match => {
                let (lo, hi) = match key {
                    "lat" => (-90.0, 90.0),
                    "lon" => (-180.0, 180.0),
                    _ => (-500.0, 10000.0),
                };
                let v = parse_f64(key, value, lo, hi)?;
                match key {
                    "lat" => self.lat = v,
                    "lon" => self.lon = v,
                    _ => self.alt_m = v,
                }
                self.observer = Some(Observer {
                    lat_deg: self.lat,
                    lon_deg: self.lon,
                    alt_km: self.alt_m / 1000.0,
                });
            }
            "start_utc" if self.sys.tle_match => {
                let v = parse_f64(key, value, 0.0, 1e11)?;
                self.set_start_utc(v);
            }
            _ => {
                return Err(onair_core::Error::Unsupported(format!(
                    "no setting \"{key}\""
                )));
            }
        }
        Ok(())
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let c = center + offset;
        self.centre = if c.is_finite() && center > 0.0 {
            c
        } else {
            0.0
        };
    }
}

impl SatDetectRx {
    fn tle_note_text(&self) -> String {
        if !self.sys.tle_match {
            String::new()
        } else if self.sats.is_empty() {
            "; no orbital elements loaded".into()
        } else if self.observer.is_none() {
            format!("; {}, location not set", self.tle_note)
        } else {
            format!("; {}", self.tle_note)
        }
    }
}
