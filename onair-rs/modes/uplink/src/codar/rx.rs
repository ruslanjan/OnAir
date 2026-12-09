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
use onair_core::{Complex32, Decode, ImageOut, RxOutput, TableOut};
use onair_mode_cw::cw::morse::Timing;
use rustfft::{Fft, FftPlanner};
use std::collections::VecDeque;
use std::f64::consts::PI;
use std::sync::Arc;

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
            out.text.push(onair_core::TextOut {
                channel: "log".into(),
                text: std::mem::take(&mut self.out_log),
            });
        }
    }

    // ---- one FFT frame
    fn frame(&mut self, off: usize) {
        let n = self.n;
        for i in 0..n {
            self.spec[i] = self.q[off + i] * self.win[i];
        }
        self.fft
            .process_with_scratch(&mut self.spec, &mut self.scratch);
        for j in 0..n {
            // shifted: index j is (j - N/2) bins from the centre
            let v = self.spec[(j + n / 2) % n];
            let pw = v.re as f64 * v.re as f64 + v.im as f64 * v.im as f64;
            self.p[j] = if pw.is_finite() { pw } else { 0.0 };
        }
        let t = (self.k as f64 * self.hop as f64 + 0.5 * n as f64) / self.rate + self.t0s;
        let (jlo, jhi) = (self.jlo, self.jhi);
        if self.warm < 64 {
            for j in jlo..=jhi {
                self.floor_p[j] += self.p[j] / 64.0;
            }
            self.warm += 1;
            self.k += 1;
            return;
        }
        let mut hot = 0;
        for j in jlo..=jhi {
            self.e[j] = (self.p[j] / self.floor_p[j].max(1e-30)) as f32;
            if self.e[j] >= 6.3 {
                hot += 1;
            }
        }
        let burst = hot > (jhi - jlo) / 10;
        if burst {
            self.wide += 1;
        }
        self.waterfall(t);
        if !burst {
            let thr = 10f64.powf(THR_DB / 10.0) as f32;
            let mut pk: Vec<Pk> = Vec::with_capacity(MAX_PEAKS);
            let e = &self.e;
            for j in jlo + 2..=jhi - 2 {
                let v = e[j];
                if !(v >= thr) || v < e[j - 1] || v < e[j + 1] || v < e[j - 2] || v < e[j + 2] {
                    continue;
                }
                // the sidelobes of a stronger peak
                if pk.iter().any(|p| p.j.abs_diff(j) < 6) {
                    for p in pk.iter_mut() {
                        if p.j.abs_diff(j) < 6 && v > p.e {
                            *p = Pk { j, e: v, f: 0.0 };
                        }
                    }
                    continue;
                }
                if pk.len() < MAX_PEAKS {
                    pk.push(Pk { j, e: v, f: 0.0 });
                } else {
                    let w = (0..pk.len())
                        .min_by(|&a, &b| pk[a].e.total_cmp(&pk[b].e))
                        .unwrap_or(0);
                    if v > pk[w].e {
                        pk[w] = Pk { j, e: v, f: 0.0 };
                    }
                }
            }
            pk.sort_by(|a, b| b.e.total_cmp(&a.e));
            for x in pk.iter_mut() {
                let j = x.j;
                let a = (self.p[j - 1] + 1e-30).ln();
                let b = (self.p[j] + 1e-30).ln();
                let c = (self.p[j + 1] + 1e-30).ln();
                let den = a - 2.0 * b + c;
                let d = if den < -1e-9 {
                    (0.5 * (a - c) / den).clamp(-0.5, 0.5)
                } else {
                    0.0
                };
                x.f = (j as f64 + d - (n / 2) as f64) * self.bin_hz;
            }
            self.link(&pk, t);
            // the floor follows the noise (a bin the chirp passes through counts at most 3 times the floor)
            let al = 1.0 / self.fr.max(50.0);
            for j in jlo..=jhi {
                let v = self.p[j].min(3.0 * self.floor_p[j]);
                self.floor_p[j] += al * (v - self.floor_p[j]);
            }
        }
        self.envelope(t);
        self.k += 1;
    }

    fn pt(&self, pk: &Pk, t: f64) -> Pt {
        Pt {
            k: self.k,
            t,
            f: pk.f,
            snr: 10.0 * pk.e.max(1e-30).log10(),
            lvl: (10.0 * (self.p[pk.j] + 1e-30).log10() - 20.0 * (self.n as f64 / 2.0).log10())
                as f32,
        }
    }

    fn link(&mut self, pk: &[Pk], t: f64) {
        let mut used = vec![false; pk.len()];
        // existing tracks take the nearest peak inside their tolerance
        for ti in 0..self.trks.len() {
            let tr = &self.trks[ti];
            let dk = (self.k - tr.last_k) as f64;
            let pred = tr.pts.last().map(|p| p.f).unwrap_or(0.0) + tr.slope * dk;
            let tol = self.bin_hz * (3.0 + if tr.pts.len() < 4 { 0.7 * dk } else { 0.0 })
                + 0.25 * (tr.slope * dk).abs();
            let mut best = None;
            let mut bd = tol;
            for (i, p) in pk.iter().enumerate() {
                if !used[i] {
                    let d = (p.f - pred).abs();
                    if d < bd {
                        bd = d;
                        best = Some(i);
                    }
                }
            }
            let Some(b) = best else { continue };
            used[b] = true;
            let pt = self.pt(&pk[b], t);
            let k = self.k;
            let tr = &mut self.trks[ti];
            tr.pts.push(pt);
            tr.last_k = k;
            let n = tr.pts.len();
            if n >= 4 {
                // slope over the last points, Hz per frame
                let m = n.min(10);
                let (mut sk, mut sf, mut skk, mut skf) = (0.0, 0.0, 0.0, 0.0);
                let k0 = tr.pts[n - m].k;
                for p in &tr.pts[n - m..] {
                    let x = (p.k - k0) as f64;
                    sk += x;
                    sf += p.f;
                    skk += x * x;
                    skf += x * p.f;
                }
                let den = m as f64 * skk - sk * sk;
                if den > 0.0 {
                    tr.slope = (m as f64 * skf - sk * sf) / den;
                }
            }
            // a very long track (a carrier that never ends) is cut: bounded memory
            if n > 20_000 {
                tr.pts.drain(..10_000);
            }
        }
        for (i, p) in pk.iter().enumerate() {
            if used[i] || self.trks.len() >= MAX_TRACKS {
                continue;
            }
            let pt = self.pt(p, t);
            self.trks.push(Trk {
                pts: vec![pt],
                last_k: self.k,
                slope: 0.0,
            });
        }
        // ended tracks
        let mut i = 0;
        while i < self.trks.len() {
            let tr = &self.trks[i];
            let idle = (self.k - tr.last_k) as f64 / self.fr;
            let conf = tr.pts.len() >= 4;
            if (conf && idle > STALE_SEC) || (!conf && self.k - tr.last_k > TENT_FRAMES) {
                let tr = self.trks.remove(i);
                if conf {
                    self.finish(&tr);
                }
            } else {
                i += 1;
            }
        }
    }

    // ---- a track ended: is it a sweep
    fn finish(&mut self, tr: &Trk) {
        let n = tr.pts.len();
        let (ta, tb) = (tr.pts[0].t, tr.pts[n - 1].t);
        let dur = tb - ta;
        if n < 12 || dur < 0.03 {
            return;
        }
        let (mut st_, mut sf, mut stt, mut stf) = (0.0, 0.0, 0.0, 0.0);
        for x in &tr.pts {
            let u = x.t - ta;
            st_ += u;
            sf += x.f;
            stt += u * u;
            stf += u * x.f;
        }
        let nf = n as f64;
        let den = nf * stt - st_ * st_;
        if den <= 0.0 {
            return;
        }
        let r = (nf * stf - st_ * sf) / den;
        let a = (sf - r * st_) / nf;
        let ss: f64 = tr
            .pts
            .iter()
            .map(|x| {
                let d = x.f - (a + r * (x.t - ta));
                d * d
            })
            .sum();
        let rms = (ss / nf).sqrt();
        let bw = r.abs() * dur;
        let ok_rate = (MIN_RATE_HZ..=MAX_RATE_HZ).contains(&r.abs());
        if !ok_rate
            || !(4e3..=MAX_BW_HZ).contains(&bw)
            || rms > 2.5 * self.bin_hz + 0.03 * bw
            || nf < 0.1 * dur * self.fr
        {
            self.tracks_bad += 1;
            return;
        }
        let (f0, f1) = (a, a + r * dur);
        let centre = 0.5 * (f0 + f1);
        let snr = tr.pts.iter().map(|x| x.snr).sum::<f32>() / n as f32;
        let lvl = tr.pts.iter().map(|x| x.lvl).fold(-200f32, f32::max);
        self.sweeps_ok += 1;
        self.accept(ta, dur, centre, bw, r, snr, lvl, f0, f1);
    }

    fn accept(
        &mut self,
        ta: f64,
        dur: f64,
        centre: f64,
        bw: f64,
        r: f64,
        snr: f32,
        lvl: f32,
        f0: f64,
        f1: f64,
    ) {
        let ch = self.centre_hz;
        let abs_hz = ch + centre;
        let rate_ = r.abs();
        let here = |s: &St| if ch > 0.0 { s.abs_hz - ch } else { s.off_hz };
        let mut hit = self.st.iter().position(|s| {
            let sbw = s.s.bw_khz * 1e3;
            (centre - here(s)).abs() <= (4e3f64).max(0.15 * sbw)
                && (bw - sbw).abs() <= (3e3f64).max(0.25 * sbw)
                && (s.s.dir > 0) == (r > 0.0)
        });
        let mut fragment = false;
        if hit.is_none() {
            // a piece of a sweep of a known radar (the ends faded): same rate, inside its width
            hit = self.st.iter().position(|s| {
                let sbw = s.s.bw_khz * 1e3;
                let m = (3e3f64).max(0.15 * sbw);
                let lo = here(s) - 0.5 * sbw - m;
                let hi = here(s) + 0.5 * sbw + m;
                centre - 0.5 * bw >= lo
                    && centre + 0.5 * bw <= hi
                    && (rate_ - s.s.rate_khz_s * 1e3).abs() <= 0.2 * s.s.rate_khz_s * 1e3
                    && (s.s.dir > 0) == (r > 0.0)
            });
            fragment = hit.is_some();
        }
        let hi = match hit {
            Some(i) => i,
            None => {
                if self.st.len() >= STATION_MAX {
                    return;
                }
                let id = self.next_station;
                self.next_station += 1;
                self.st.push(St {
                    s: Station {
                        id,
                        first_sec: ta,
                        dir: if r > 0.0 { 1 } else { -1 },
                        bw_khz: bw / 1e3,
                        rate_khz_s: rate_ / 1e3,
                        snr_max: -100.0,
                        level_db: -200.0,
                        ..Station::default()
                    },
                    abs_hz,
                    off_hz: centre,
                    last_event_sec: -1e9,
                    ..St::default()
                });
                self.st.len() - 1
            }
        };
        let sec = ta + dur;
        let s = &mut self.st[hi];
        s.s.last_sec = sec;
        s.s.snr_db = snr;
        s.s.snr_max = s.s.snr_max.max(snr);
        s.s.level_db = lvl;
        if snr > self.best_snr || sec - self.best_snr_at > 3.0 {
            self.best_snr = snr;
            self.best_snr_at = sec;
        }
        self.last_sweep_sec = sec;
        self.marks.push_back(SweepMark {
            sec: ta,
            dur,
            f0_khz: (f0 / 1e3) as f32,
            f1_khz: (f1 / 1e3) as f32,
            station: s.s.id,
        });
        if self.marks.len() > SWEEP_MARKS {
            self.marks.pop_front();
        }
        if fragment {
            return;
        }
        let w = if s.s.sweeps < 3 { 0.5 } else { 0.15 }; // the numbers settle
        s.s.sweeps += 1;
        s.off_hz += w * (centre - s.off_hz);
        s.abs_hz += w * (abs_hz - s.abs_hz);
        s.s.bw_khz += w * (bw / 1e3 - s.s.bw_khz);
        s.s.rate_khz_s += w * (rate_ / 1e3 - s.s.rate_khz_s);
        s.s.offset_khz = s.off_hz / 1e3;
        s.s.centre_mhz = if ch > 0.0 { s.abs_hz / 1e6 } else { 0.0 };
        s.s.band = if ch > 0.0 {
            let b = proto::band_of(s.s.centre_mhz);
            if b.is_empty() {
                "outside the radar bands".into()
            } else {
                b.into()
            }
        } else {
            String::new()
        };
        s.starts.push_back(ta);
        if s.starts.len() > 10 {
            s.starts.pop_front();
        }
        if s.starts.len() >= 4 {
            let d: Vec<f64> = s
                .starts
                .iter()
                .zip(s.starts.iter().skip(1))
                .map(|(a, b)| b - a)
                .filter(|x| *x > 0.05 && *x < 10.0)
                .collect();
            if d.len() >= 3 {
                let mut c = d.clone();
                c.sort_by(f64::total_cmp);
                let med = c[c.len() / 2];
                let close: Vec<f64> = d
                    .iter()
                    .copied()
                    .filter(|x| (x - med).abs() < 0.1 * med)
                    .collect();
                if close.len() >= 3 {
                    s.s.period_sec = close.iter().sum::<f64>() / close.len() as f64;
                }
            }
        }
        s.s.hint = proto::hint_for(s.s.centre_mhz, s.s.bw_khz, s.s.period_sec);
        s.hist_sum += snr as f64;
        s.hist_n += 1;
        if sec >= s.hist_next {
            s.s.snr_hist.push((s.hist_sum / s.hist_n as f64) as f32);
            if s.s.snr_hist.len() > SNR_HIST {
                s.s.snr_hist.remove(0);
            }
            s.hist_sum = 0.0;
            s.hist_n = 0;
            s.hist_next = sec + 1.0;
        }
        // (the C++ also reported the pieces of a sweep seen before the whole one: a known repetition is asked for here)
        if s.s.sweeps >= 2 && s.s.period_sec > 0.0 && sec - s.last_event_sec > 60.0 {
            s.last_event_sec = sec;
            let ev = Event {
                sec,
                station: s.s.id,
                band: s.s.band.clone(),
                centre_mhz: s.s.centre_mhz,
                snr_db: snr,
            };
            let st = s.s.clone();
            self.events.insert(0, ev);
            self.events.truncate(EVENT_MAX);
            self.heard(&st);
        }
        // a piece of this radar's sweep that was taken for a radar before the whole sweep was seen
        let s = &self.st[hi];
        let keep = s.s.id;
        // the margin: the C++ 3 kHz left the fitted end of a short piece just outside a 50 kHz sweep
        let m = (3e3f64).max(0.15 * s.s.bw_khz * 1e3);
        let lo = s.off_hz - 0.5 * s.s.bw_khz * 1e3 - m;
        let hi_ = s.off_hz + 0.5 * s.s.bw_khz * 1e3 + m;
        let (rate0, dir0) = (s.s.rate_khz_s, s.s.dir);
        let shift = if ch > 0.0 { s.abs_hz - s.off_hz } else { 0.0 };
        self.st.retain(|o| {
            if o.s.id == keep
                || o.s.sweeps > 3
                || o.s.dir != dir0
                || (o.s.rate_khz_s - rate0).abs() > 0.3 * rate0
            {
                return true;
            }
            let oc = if ch > 0.0 { o.abs_hz - shift } else { o.off_hz };
            !(oc - 0.5 * o.s.bw_khz * 1e3 >= lo && oc + 0.5 * o.s.bw_khz * 1e3 <= hi_)
        });
    }

    fn heard(&mut self, s: &Station) {
        let what = format!(
            "radar {} heard: {} kHz sweeps, {}, {}",
            s.id,
            s.bw_khz.round(),
            if s.dir > 0 { "rising" } else { "falling" },
            if s.centre_mhz > 0.0 {
                format!("{:.3} MHz", s.centre_mhz)
            } else {
                format!("{:+.1} kHz", s.offset_khz)
            }
        );
        self.out_log
            .push_str(&format!("{:.2} {what}\n", self.sig_sec()));
        let mut d = Decode::new(super::ID, what)
            .field("station", s.id)
            .field("offset_khz", format!("{:.1}", s.offset_khz))
            .field("sweep_khz", format!("{:.1}", s.bw_khz))
            .field("rate_khz_s", format!("{:.1}", s.rate_khz_s))
            .field("direction", if s.dir > 0 { "up" } else { "down" })
            .field("snr_db", format!("{:.1}", s.snr_db))
            .field("hint", &s.hint);
        if s.centre_mhz > 0.0 {
            d = d
                .field("centre_mhz", format!("{:.4}", s.centre_mhz))
                .field("band", &s.band);
        }
        self.out_decodes.push(d);
    }

    // ---- the keyed energy of each radar's sweep width
    fn envelope(&mut self, t: f64) {
        let mut done = 0;
        let sig = self.sig_sec();
        let ch = self.centre_hz;
        let n2 = (self.n / 2) as f64;
        for si in 0..self.st.len() {
            let s = &self.st[si];
            if s.s.sweeps < 2 || (sig - s.s.last_sec > 600.0 && s.env.is_empty()) {
                continue;
            }
            done += 1;
            if done > 16 {
                break;
            }
            let c = if ch > 0.0 { s.abs_hz - ch } else { s.off_hz };
            let half = 0.5 * s.s.bw_khz * 1e3 + 2e3;
            let a = ((c - half) / self.bin_hz + n2).floor().max(self.jlo as f64);
            let b = ((c + half) / self.bin_hz + n2).ceil().min(self.jhi as f64);
            if !(b > a) {
                continue;
            }
            let (a, b) = (a as usize, b as usize);
            let sp: f64 = self.p[a..=b].iter().sum();
            let fl: f64 = self.floor_p[a..=b].iter().sum();
            let s = &mut self.st[si];
            s.env_acc += sp / fl.max(1e-30);
            s.env_n += 1;
            if t >= s.env_next {
                if s.env_n > 0 {
                    s.env
                        .push_back((10.0 * (s.env_acc / s.env_n as f64).max(1e-6).log10()) as f32);
                    if s.env.len() > ENV_MAX {
                        s.env.pop_front();
                    }
                }
                s.env_acc = 0.0;
                s.env_n = 0;
                s.env_next = t + ENV_STEP;
                if s.env.len() > 2400 && t >= s.next_id {
                    s.next_id = t + ID_EVERY;
                    self.try_id(si);
                }
            }
        }
    }

    fn try_id(&mut self, si: usize) {
        let s = &self.st[si];
        let n = s.env.len().min((ID_WINDOW / ENV_STEP) as usize);
        let v: Vec<f32> = s.env.iter().skip(s.env.len() - n).copied().collect();
        if v.is_empty() {
            return;
        }
        let (lo, hi) = (pct(&v, 0.10), pct(&v, 0.90));
        if hi - lo < 2.5 {
            return;
        }
        let on = lo + 0.6 * (hi - lo);
        let off = lo + 0.4 * (hi - lo);
        let step_ms = ENV_STEP * 1000.0;
        let mut runs: Vec<(bool, f64)> = Vec::new();
        let mut key = v[0] > on;
        for &x in &v {
            if !key && x > on {
                key = true;
            } else if key && x < off {
                key = false;
            }
            match runs.last_mut() {
                Some(r) if r.0 == key => r.1 += step_ms,
                _ => runs.push((key, step_ms)),
            }
        }
        // specks shorter than 3 points join their neighbours
        let mut i = 1;
        while i + 1 < runs.len() {
            if runs[i].1 < 3.0 * step_ms {
                runs[i - 1].1 += runs[i].1 + runs[i + 1].1;
                runs.drain(i..i + 2);
            } else {
                i += 1;
            }
        }
        if runs.len() < 2 {
            return;
        }
        // the runs between long silences (0.9 s and more) are decoded one by one: a sweep train is not keying
        let mut cuts = vec![1usize];
        for i in 1..runs.len() - 1 {
            if !runs[i].0 && runs[i].1 >= 900.0 {
                cuts.push(i + 1);
            }
        }
        cuts.push(runs.len() - 1);
        let mut text = String::new();
        let mut wpm = 0.0;
        for c in cuts.windows(2) {
            if c[1] < c[0] || c[1] - c[0] < 12 {
                continue;
            }
            let mut tm = Timing::default();
            for r in &runs[c[0]..c[1]] {
                if r.0 {
                    tm.mark(r.1);
                } else if r.1 < 900.0 {
                    tm.space(r.1);
                }
            }
            tm.idle(2000.0);
            let tx = tm.take();
            if !tm.locked() || tm.dot_ms() < 30.0 || tm.dot_ms() > 300.0 {
                continue;
            }
            text.push_str(&tx);
            text.push(' ');
            wpm = tm.wpm();
        }
        let s = &mut self.st[si];
        for w in text.split(' ') {
            if w.len() < 4 || w.len() > 10 || !w.chars().all(|c| c.is_ascii_alphanumeric()) {
                continue;
            }
            let mut dist: Vec<char> = w.chars().collect();
            dist.sort_unstable();
            dist.dedup();
            if dist.len() < 3 {
                continue;
            }
            if s.id_word == w {
                s.s.id_seen += 1;
            } else {
                s.id_word = w.to_owned();
                s.s.id_seen = 1;
            }
            if s.s.id_seen >= 2 {
                let new = s.s.callsign != w;
                s.s.callsign = w.to_owned();
                s.s.id_wpm = wpm;
                if new {
                    let st = s.s.clone();
                    let line = format!("radar {} ID {} (unverified)", st.id, st.callsign);
                    self.out_log
                        .push_str(&format!("{:.2} {line}\n", self.sig_sec()));
                    self.out_decodes.push(
                        Decode::new(super::ID, line)
                            .field("station", st.id)
                            .field("callsign", &st.callsign)
                            .field("verified", "no")
                            .field("wpm", format!("{wpm:.0}"))
                            .field("sweep_khz", format!("{:.1}", st.bw_khz)),
                    );
                }
            }
            break;
        }
    }

    // ---- the waterfall: one row per 25 ms, the maximum of each column
    fn waterfall(&mut self, t: f64) {
        let span = self.jhi - self.jlo + 1;
        for j in self.jlo..=self.jhi {
            let c = (j - self.jlo) * WF_COLS / span;
            let db = 10.0 * self.e[j].max(1e-3).log10();
            let v = (db * (255.0 / 30.0)).clamp(0.0, 255.0) as u8;
            if v > self.row_max[c] {
                self.row_max[c] = v;
            }
        }
        if t >= self.row_end {
            self.wf.copy_within(WF_COLS.., 0);
            let last = WF_COLS * (WF_ROWS - 1);
            self.wf[last..].copy_from_slice(&self.row_max);
            self.row_max.iter_mut().for_each(|v| *v = 0);
            self.row_end += WF_ROW_SEC;
            if self.row_end < t {
                self.row_end = t + WF_ROW_SEC;
            }
        }
    }

    /// The waterfall as RGBA, oldest row on top, the sweeps marked.
    pub fn waterfall_image(&self) -> ImageOut {
        let mut rgba = Vec::with_capacity(WF_COLS * WF_ROWS * 4);
        for &v in &self.wf {
            let x = v as f32 / 255.0;
            rgba.extend_from_slice(&[
                (255.0 * (x * 1.6 - 0.6).clamp(0.0, 1.0)) as u8,
                (255.0 * (x * 1.3 - 0.2).clamp(0.0, 1.0)) as u8,
                (255.0 * (0.15 + x).min(1.0)) as u8,
                255,
            ]);
        }
        // marks: the fitted line of each sweep, in orange
        let span_hz = (self.jhi - self.jlo + 1) as f64 * self.bin_hz;
        let lo_hz = (self.jlo as f64 - (self.n / 2) as f64) * self.bin_hz;
        let end = self.row_end - WF_ROW_SEC;
        for m in &self.marks {
            for s in 0..=20 {
                let u = s as f64 / 20.0;
                let t = m.sec + u * m.dur;
                let f = (m.f0_khz as f64 + u * (m.f1_khz - m.f0_khz) as f64) * 1e3;
                let row = WF_ROWS as f64 - 1.0 - (end - t) / WF_ROW_SEC;
                let col = (f - lo_hz) / span_hz * WF_COLS as f64;
                if row >= 0.0 && row < WF_ROWS as f64 && col >= 0.0 && col < WF_COLS as f64 {
                    let i = (row as usize * WF_COLS + col as usize) * 4;
                    rgba[i..i + 4].copy_from_slice(&[255, 140, 0, 255]);
                }
            }
        }
        ImageOut {
            key: "codar_waterfall".into(),
            title: format!(
                "Chirp waterfall, {:.0} kHz wide, {:.0} s",
                span_hz / 1e3,
                WF_ROWS as f64 * WF_ROW_SEC
            ),
            width: WF_COLS as u32,
            height: WF_ROWS as u32,
            rgba,
            partial: true,
        }
    }

    fn report(&mut self, out: &mut RxOutput) {
        self.level_db = if self.n_power > 0 {
            (10.0 * (self.power / self.n_power as f64 + 1e-20).log10()) as f32
        } else {
            -200.0
        };
        self.power = 0.0;
        self.n_power = 0;
        let now = self.sig_sec();
        let rows = self
            .stations()
            .iter()
            .map(|s| {
                vec![
                    s.id.to_string(),
                    if s.centre_mhz > 0.0 {
                        format!("{:.4}", s.centre_mhz)
                    } else {
                        "-".into()
                    },
                    format!("{:+.1}", s.offset_khz),
                    format!("{:.1}", s.bw_khz),
                    format!("{:.0}", s.rate_khz_s),
                    if s.dir > 0 { "up" } else { "down" }.into(),
                    if s.period_sec > 0.0 {
                        format!("{:.3}", s.period_sec)
                    } else {
                        "-".into()
                    },
                    s.sweeps.to_string(),
                    format!("{:.1}", s.snr_db),
                    format!("{:.1}", s.snr_max),
                    format!("{:.1}", s.level_db),
                    format!("{:.1}", s.first_sec),
                    format!("{:.1}", now - s.last_sec),
                    s.band.clone(),
                    if s.callsign.is_empty() {
                        String::new()
                    } else {
                        format!("{} (unverified)", s.callsign)
                    },
                    s.hint.clone(),
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "stations".into(),
            title: "Ocean radars heard".into(),
            columns: [
                "Radar",
                "Centre MHz",
                "Offset kHz",
                "Sweep kHz",
                "Rate kHz/s",
                "Direction",
                "Period s",
                "Sweeps",
                "SNR dB",
                "Best SNR dB",
                "Level dBFS",
                "First s",
                "Age s",
                "Band",
                "ID",
                "Hint",
            ]
            .map(String::from)
            .to_vec(),
            rows,
        });
        let rows = self
            .events
            .iter()
            .take(100)
            .map(|e| {
                vec![
                    format!("{:.1}", e.sec),
                    e.station.to_string(),
                    e.band.clone(),
                    if e.centre_mhz > 0.0 {
                        format!("{:.4}", e.centre_mhz)
                    } else {
                        "-".into()
                    },
                    format!("{:.1}", e.snr_db),
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "events".into(),
            title: "Heard (propagation history)".into(),
            columns: ["Time s", "Radar", "Band", "Centre MHz", "SNR dB"]
                .map(String::from)
                .to_vec(),
            rows,
        });
        out.images.push(self.waterfall_image());
    }
}
