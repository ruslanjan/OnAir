// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CODAR / HF ocean radar monitor (C++ `codar_rx.cpp`): receive only, broadcast radar sweeps.
//!
//! Detector: a Hann FFT of about 1 ms (N = rate / 1000 rounded up to a power of two, 512 .. 8192) every N/2 samples.
//! Each bin is compared with a slow per-bin noise floor; the strongest narrow peaks of a frame are linked from frame
//! to frame into tracks. A track that ends is fitted with a line: its slope is the sweep rate (and direction), its
//! extent the sweep width and its centre the sweep centre. Tracks that are not linear, too narrow, too slow or wider
//! than 500 kHz are not counted (carriers, ionosondes). Sweeps with the same centre and width are one station; the
//! interval between their starts is the repetition.
//! ID: the power inside a station's sweep width is followed over time; on / off runs go through the CW timing decoder
//! and a word of 4 or more characters seen at least twice is reported, always labelled unverified.

use super::proto;
use rusty_air_sdr_core::{Complex32, Decode, ImageOut, RxOutput, TableOut};
use rusty_air_sdr_mode_cw::cw::morse::Timing;
use rustfft::{Fft, FftPlanner};
use std::collections::VecDeque;
use std::f64::consts::PI;
use std::sync::Arc;

mod ident;
mod tracks;

const THR_DB: f64 = 10.0; // a peak must stand this far above its bin's floor
const MAX_PEAKS: usize = 8;
const MAX_TRACKS: usize = 32;
const STALE_SEC: f64 = 0.08; // a confirmed track survives gaps (blanking, pulses) this long
const TENT_FRAMES: i64 = 6; // a track with fewer than 4 points survives this many frames
const MAX_BW_HZ: f64 = 500e3;
const MIN_RATE_HZ: f64 = 10e3; // Hz per second
const MAX_RATE_HZ: f64 = 3e6;
const ENV_STEP: f64 = 0.005; // the keying envelope: one point per 5 ms
const ENV_MAX: usize = 8000; // 40 s
const ID_EVERY: f64 = 5.0;
const ID_WINDOW: f64 = 30.0;
/// Stations, events, SNR history points, sweep marks kept.
pub const STATION_MAX: usize = 64;
pub const EVENT_MAX: usize = 300;
pub const SNR_HIST: usize = 120;
pub const SWEEP_MARKS: usize = 80;
/// The waterfall: columns across 90 % of the span, one row per 25 ms.
pub const WF_COLS: usize = 256;
pub const WF_ROWS: usize = 160;
const WF_ROW_SEC: f64 = 0.025;
/// Signal seconds between reports (tables, image).
const REPORT_SEC: f64 = 0.25;

/// One radar (a cluster of sweeps with the same centre, width and repetition).
#[derive(Debug, Clone, Default)]
pub struct Station {
    /// 1, 2, ... in the order heard.
    pub id: i32,
    /// Absolute (radio centre + offset); 0 when the radio's frequency is not known.
    pub centre_mhz: f64,
    /// From the channel centre.
    pub offset_khz: f64,
    pub bw_khz: f64,
    pub rate_khz_s: f64,
    /// Sweep repetition (0: not known yet).
    pub period_sec: f64,
    /// +1 the frequency rises during a sweep, -1 it falls.
    pub dir: i32,
    pub sweeps: u64,
    /// Bin SNR of the last sweep / best.
    pub snr_db: f32,
    pub snr_max: f32,
    /// dBFS of the sweep's peak bin.
    pub level_db: f32,
    /// One point per second heard, oldest first.
    pub snr_hist: Vec<f32>,
    pub first_sec: f64,
    pub last_sec: f64,
    /// The radar band it is in, or "outside the radar bands" ("" when the frequency is not known).
    pub band: String,
    /// "possible ...": only a guess from the sweep numbers.
    pub hint: String,
    /// Decoded from the keyed energy ("" none); always unverified.
    pub callsign: String,
    pub id_wpm: f64,
    pub id_seen: i32,
}

/// "Heard on band X at time Y": a station first heard, or heard again after a pause.
#[derive(Debug, Clone, Default)]
pub struct Event {
    pub sec: f64,
    pub station: i32,
    pub band: String,
    pub centre_mhz: f64,
    pub snr_db: f32,
}

/// One sweep, for the waterfall marks.
#[derive(Debug, Clone, Copy, Default)]
pub struct SweepMark {
    pub sec: f64,
    pub dur: f64,
    pub f0_khz: f32,
    pub f1_khz: f32,
    pub station: i32,
}

#[derive(Debug, Clone, Copy)]
struct Pt {
    k: i64,
    t: f64,
    f: f64,
    snr: f32,
    lvl: f32,
}

#[derive(Debug, Clone, Default)]
struct Trk {
    pts: Vec<Pt>,
    last_k: i64,
    slope: f64,
}

#[derive(Debug, Clone, Default)]
struct St {
    s: Station,
    abs_hz: f64,
    off_hz: f64,
    starts: VecDeque<f64>,
    last_event_sec: f64,
    hist_sum: f64,
    hist_n: i32,
    hist_next: f64,
    env: VecDeque<f32>,
    env_acc: f64,
    env_n: i32,
    env_next: f64,
    next_id: f64,
    id_word: String,
}

#[derive(Clone, Copy)]
struct Pk {
    j: usize,
    e: f32,
    f: f64,
}

fn pct(v: &[f32], q: f64) -> f32 {
    if v.is_empty() {
        return 0.0;
    }
    let mut v = v.to_vec();
    let i = ((q * v.len() as f64) as usize).min(v.len() - 1);
    v.select_nth_unstable_by(i, |a, b| a.total_cmp(b));
    v[i]
}

/// The receiver core.
pub struct CodarRx {
    rate: f64,
    bin_hz: f64,
    n: usize,
    hop: usize,
    jlo: usize,
    jhi: usize,
    fr: f64,
    fft: Arc<dyn Fft<f32>>,
    scratch: Vec<Complex32>,
    win: Vec<f32>,
    q: Vec<Complex32>,
    spec: Vec<Complex32>,
    floor_p: Vec<f64>,
    p: Vec<f64>,
    e: Vec<f32>,
    k: i64,
    n_in: u64,
    warm: i32,
    trks: Vec<Trk>,
    st: Vec<St>,
    pub events: Vec<Event>,
    marks: VecDeque<SweepMark>,
    next_station: i32,
    pub sweeps_ok: u64,
    pub tracks_bad: u64,
    pub wide: u64,
    best_snr: f32,
    best_snr_at: f64,
    power: f64,
    n_power: u64,
    level_db: f32,
    next_report: u64,
    wf: Vec<u8>,
    row_max: Vec<u8>,
    row_end: f64,
    last_sweep_sec: f64,
    t0s: f64,
    /// The channel centre, Hz (0: not known).
    centre_hz: f64,
    out_decodes: Vec<Decode>,
    out_log: String,
}

impl CodarRx {
    pub fn new(rate: f64) -> Self {
        let rate = if rate.is_finite() && rate >= 100e3 {
            rate
        } else {
            super::RATE
        };
        let n = super::signal::fft_size(rate);
        let hop = n / 2;
        let win = (0..n)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * (i as f64 + 0.5) / n as f64).cos()) as f32)
            .collect();
        let fft = FftPlanner::new().plan_fft_forward(n);
        let scratch = vec![Complex32::default(); fft.get_inplace_scratch_len()];
        let mut r = CodarRx {
            rate,
            bin_hz: rate / n as f64,
            n,
            hop,
            jlo: (n as f64 / 2.0 - 0.45 * n as f64) as usize,
            jhi: (n as f64 / 2.0 + 0.45 * n as f64) as usize,
            fr: rate / hop as f64,
            fft,
            scratch,
            win,
            q: Vec::new(),
            spec: vec![Complex32::default(); n],
            floor_p: vec![0.0; n],
            p: vec![0.0; n],
            e: vec![0.0; n],
            k: 0,
            n_in: 0,
            warm: 0,
            trks: Vec::new(),
            st: Vec::new(),
            events: Vec::new(),
            marks: VecDeque::new(),
            next_station: 1,
            sweeps_ok: 0,
            tracks_bad: 0,
            wide: 0,
            best_snr: -100.0,
            best_snr_at: -1e9,
            power: 0.0,
            n_power: 0,
            level_db: -200.0,
            next_report: 0,
            wf: vec![0; WF_COLS * WF_ROWS],
            row_max: vec![0; WF_COLS],
            row_end: 0.0,
            last_sweep_sec: -1e9,
            t0s: 0.0,
            centre_hz: 0.0,
            out_decodes: Vec::new(),
            out_log: String::new(),
        };
        r.reset_detector();
        r
    }

    pub fn sig_sec(&self) -> f64 {
        self.n_in as f64 / self.rate
    }

    /// The channel centre (radio centre + offset), Hz; a move of more than 1 kHz restarts the detector.
    pub fn set_centre(&mut self, hz: f64) {
        let hz = if hz.is_finite() && hz > 0.0 { hz } else { 0.0 };
        if (self.centre_hz - hz).abs() > 1e3 {
            self.reset_detector();
        }
        self.centre_hz = hz;
    }

    /// The detector only: the stations stay.
    pub fn reset_detector(&mut self) {
        self.q.clear();
        self.k = 0;
        self.warm = 0;
        self.trks.clear();
        self.floor_p.iter_mut().for_each(|v| *v = 0.0);
        self.row_max.iter_mut().for_each(|v| *v = 0);
        self.wf.iter_mut().for_each(|v| *v = 0);
        self.row_end = self.sig_sec() + WF_ROW_SEC;
        self.t0s = self.sig_sec();
        for s in &mut self.st {
            s.starts.clear();
            s.env.clear();
            s.env_acc = 0.0;
            s.env_n = 0;
            s.env_next = 0.0;
            s.next_id = 0.0;
        }
    }

    /// Empty the stations and events.
    pub fn clear(&mut self) {
        self.st.clear();
        self.events.clear();
        self.marks.clear();
        self.next_station = 1;
        self.sweeps_ok = 0;
        self.tracks_bad = 0;
        self.wide = 0;
        self.best_snr = -100.0;
        self.reset_detector();
    }

    /// The stations heard (two sweeps or more), most recently heard first.
    pub fn stations(&self) -> Vec<Station> {
        let mut v: Vec<Station> = self
            .st
            .iter()
            .filter(|s| s.s.sweeps >= 2)
            .map(|s| s.s.clone())
            .collect();
        v.sort_by(|a, b| b.last_sec.total_cmp(&a.last_sec));
        v
    }

    /// Sweeps heard in the last 5 s.
    pub fn locked(&self) -> bool {
        self.sig_sec() - self.last_sweep_sec < 5.0
    }

    pub fn snr_db(&self) -> Option<f32> {
        (self.sig_sec() - self.best_snr_at < 3.0).then_some(self.best_snr)
    }

    pub fn level_db(&self) -> f32 {
        self.level_db
    }

    pub fn feed(&mut self, x: &[Complex32], out: &mut RxOutput) {
        let step = ((REPORT_SEC * self.rate) as u64).max(1);
        let mut pos = 0;
        while pos < x.len() {
            if self.next_report <= self.n_in {
                self.next_report = self.n_in + step;
            }
            let c = ((self.next_report - self.n_in) as usize).min(x.len() - pos);
            for v in &x[pos..pos + c] {
                let v = if v.re.is_finite() && v.im.is_finite() {
                    *v
                } else {
                    Complex32::default()
                };
                self.power += v.norm_sqr() as f64;
                self.q.push(v);
            }
            self.n_power += c as u64;
            let mut off = 0;
            while self.q.len() - off >= self.n {
                self.frame(off);
                off += self.hop;
            }
            self.q.drain(..off);
            self.n_in += c as u64;
            pos += c;
            if self.n_in >= self.next_report {
                self.report(out);
            }
        }
        out.decodes.append(&mut self.out_decodes);
        if !self.out_log.is_empty() {
            out.text.push(rusty_air_sdr_core::TextOut {
                channel: "log".into(),
                text: std::mem::take(&mut self.out_log),
            });
        }
    }
}
