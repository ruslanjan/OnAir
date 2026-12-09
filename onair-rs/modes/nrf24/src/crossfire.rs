// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! TBS Crossfire identification (868 / 915 MHz long-range RC link). Port of core/src/rclink/rc_crossfire.cpp, the
//! Crossfire part of rc_rx.cpp and the test signal of tests/rclink/xf_test_gen.h. Identification and measurement only:
//! the over-the-air frame format is not published, so no bit of a Crossfire packet is decoded (see docs/crossfire.md).
//!
//! Public facts used: the 150 Hz mode is 2-FSK (shift 42.48 kHz, 85.1 kBd) with one hop every 6.666 ms on a 260 kHz
//! grid (50 uplink + 50 downlink channels, or 100 shared in the race modes), the downlink answering within 2.6 ms of
//! the uplink; bands 860.165 - 885.905 and 902.165 - 927.905 MHz; a CE plan of 112 kHz from 863.093 MHz (g3gg0, "FPV
//! analysis of TBS Crossfire"; TBS Crossfire manual). The 50 Hz and 4 Hz modes use LoRa and are not identified.
//!
//! The bursts come from the burst finder of onair-mode-halow (`rclink::fsk`); each plausible FSK burst (width, length,
//! shift) goes to the tracker, which names Crossfire only when three facts agree over about 0.8 s: the bursts sit on
//! a 6.67 ms timing lattice, on a 260 kHz (or 112 kHz) frequency lattice over at least four channels, and each has the
//! right width, length and shift.

use onair_core::{
    Complex32, Decode, Generator, Hz, ModeId, Receiver, RxOutput, RxStatus, TableOut,
};
use onair_mode_halow::rclink::fsk::{Burst, BurstFinder, add_gfsk, bits_of_bytes, discriminate};
use onair_mode_halow::util::Rng;
use std::collections::VecDeque;
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("tbs_crossfire");
/// Input rate: 8 Msps hears about 30 of the hop channels (below 6 Msps too few to see the pattern).
pub const RATE: f64 = 8.0e6;
pub const GRID_HZ: f64 = 260e3;
pub const GRID_CE_HZ: f64 = 112e3;
pub const PERIOD_SEC: f64 = 1.0 / 150.0;
pub const DEV_HZ: f64 = 42.48e3;
pub const BAUD: f64 = 85.1e3;
/// A link identified again within this time is the same link: no new decode.
const SAME_LINK_SEC: f64 = 10.0;

/// One FSK burst, as the tracker sees it.
#[derive(Clone, Copy, Debug, Default)]
pub struct XfBurst {
    /// Seconds since the start of the stream: switch-on of the burst.
    pub t: f64,
    /// Carrier of the burst: absolute when the tuning is known, else relative to the middle of the capture.
    pub freq_hz: f64,
    pub dur_sec: f64,
    /// Occupied width the burst finder measured.
    pub bw_hz: f64,
    /// Measured FSK shift (outer level, from the discriminator).
    pub dev_hz: f64,
    pub snr_db: f32,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct XfLink {
    pub ok: bool,
    pub period_sec: f64,
    pub rate_hz: f64,
    pub dev_hz: f64,
    pub mean_dur_sec: f64,
    pub snr_db: f64,
    /// Bursts that fit the timing lattice.
    pub bursts: usize,
    /// Distinct grid channels they used.
    pub channels: usize,
    pub span_hz: f64,
    /// 260 kHz (868 / 915 plans) or 112 kHz (868 CE plan).
    pub grid_hz: f64,
    /// Frequency lattice strength 0..1.
    pub lattice_r: f64,
    /// A second burst train follows the first by 0.5 .. 4.5 ms (uplink / downlink).
    pub paired: bool,
    /// 868, 915 or 0 (centre not known).
    pub band: u32,
}

#[derive(Clone, Copy, Default)]
struct Cluster {
    count: usize,
    centre: f64,
}

/// Phases (seconds, modulo `t`) -> the window of width `w` holding the most of them (the first such start in input
/// order, as the C++). The C++ counted every pair (n^2 per trial period); here the phases are sorted and counted by
/// binary search, with the same result.
fn best_window(ph: &[f64], t: f64, w: f64, skip: &[bool], sorted: &mut Vec<f64>) -> Cluster {
    sorted.clear();
    sorted.extend(ph.iter().zip(skip).filter(|(_, s)| !**s).map(|(p, _)| *p));
    sorted.sort_by(|a, b| a.total_cmp(b));
    let below = |x: f64| sorted.partition_point(|&p| p < x);
    let mut best = Cluster::default();
    for (i, &p) in ph.iter().enumerate() {
        if skip[i] {
            continue;
        }
        let mut c = below(p + w) - below(p);
        if p + w > t {
            c += below(p + w - t);
        }
        if c > best.count {
            best = Cluster {
                count: c,
                centre: p + 0.5 * w,
            };
        }
    }
    best
}

fn members(ph: &[f64], t: f64, w: f64, skip: &[bool], c: Cluster, out: &mut Vec<usize>) {
    out.clear();
    if c.count == 0 {
        return;
    }
    for (j, &p) in ph.iter().enumerate() {
        if skip[j] {
            continue;
        }
        let d = (p - (c.centre - 0.5 * w)).rem_euclid(t);
        if d < w {
            out.push(j);
        }
    }
}

#[derive(Default)]
pub struct Tracker {
    q: VecDeque<XfBurst>,
    centre: f64,
}

impl Tracker {
    pub fn set_centre_hz(&mut self, hz: f64) {
        self.centre = hz;
    }
    pub fn reset(&mut self) {
        self.q.clear();
    }

    /// False: the burst does not look like a Crossfire FSK burst at all (width, length, shift).
    pub fn plausible(b: &XfBurst) -> bool {
        (60e3..=400e3).contains(&b.bw_hz)
            && (0.6e-3..=6e-3).contains(&b.dur_sec)
            && (32e3..=54e3).contains(&b.dev_hz)
    }

    pub fn add(&mut self, b: XfBurst) -> bool {
        if !Self::plausible(&b) || !b.t.is_finite() || !b.freq_hz.is_finite() {
            return false;
        }
        self.q.push_back(b);
        if self.q.len() > 150 {
            self.q.pop_front();
        }
        while self.q.front().is_some_and(|f| b.t - f.t > 0.8) {
            self.q.pop_front();
        }
        true
    }

    /// The best explanation of the last 0.8 s.
    pub fn evaluate(&self) -> XfLink {
        let mut out = XfLink::default();
        let n = self.q.len();
        if n < 12 {
            return out;
        }
        let w = 160e-6;
        let none = vec![false; n];
        let mut sorted = Vec::with_capacity(n);
        let mut ph = vec![0f64; n];
        let phases = |t: f64, ph: &mut [f64]| {
            for (i, b) in self.q.iter().enumerate() {
                ph[i] = b.t - t * (b.t / t).floor();
            }
        };
        let mut best_score = 0;
        let mut best_t = 0.0;
        // one train is enough to score; the second is added below
        let mut k = 0;
        loop {
            let t = 6.45e-3 + k as f64 * 0.5e-6;
            if t > 6.90e-3 {
                break;
            }
            k += 1;
            phases(t, &mut ph);
            let c = best_window(&ph, t, w, &none, &mut sorted);
            if c.count > best_score {
                best_score = c.count;
                best_t = t;
            }
        }
        if best_t == 0.0 {
            return out;
        }
        // refine around the best period
        let t0 = best_t;
        for k in 0..=20 {
            let t = t0 - 1e-6 + k as f64 * 0.1e-6;
            phases(t, &mut ph);
            let c = best_window(&ph, t, w, &none, &mut sorted);
            if c.count > best_score {
                best_score = c.count;
                best_t = t;
            }
        }
        let t = best_t;
        phases(t, &mut ph);
        let (mut in1, mut in2) = (Vec::new(), Vec::new());
        let c1 = best_window(&ph, t, w, &none, &mut sorted);
        members(&ph, t, w, &none, c1, &mut in1);
        // the second train (uplink / downlink): not within 2 windows of the first
        let mut skip = vec![false; n];
        for &i in &in1 {
            skip[i] = true;
        }
        for j in 0..n {
            let mut d = ph[j] - c1.centre;
            d -= t * ((d + 0.5 * t) / t).floor();
            if d.abs() < 2.0 * w {
                skip[j] = true;
            }
        }
        let c2 = best_window(&ph, t, w, &skip, &mut sorted);
        members(&ph, t, w, &skip, c2, &mut in2);
        let mut all = in1.clone();
        if c2.count >= 4 {
            all.extend_from_slice(&in2);
        }
        let m = all.len();
        // most of what was heard
        if m < 12 || m * 10 < n * 6 {
            return out;
        }
        // a clock error beyond 2.5 %: not a 150 Hz link
        if !(PERIOD_SEC * 0.975..=PERIOD_SEC * 1.025).contains(&t) {
            return out;
        }
        // the period must be the fundamental: some members exactly one period apart (a 50 Hz hopper on the same grid
        // would also fit every third slot)
        let mut one_apart = 0;
        for &a in &all {
            for &b in &all {
                let dt = self.q[b].t - self.q[a].t;
                if dt > 0.0 && (dt - t).abs() < w {
                    one_apart += 1;
                }
            }
        }
        if one_apart < 2 {
            return out;
        }
        let (mut dev_sum, mut dur_sum, mut snr_max) = (0.0, 0.0, -1e9f64);
        let (mut fmin, mut fmax) = (f64::MAX, f64::MIN);
        for &i in &all {
            let b = &self.q[i];
            dev_sum += b.dev_hz;
            dur_sum += b.dur_sec;
            snr_max = snr_max.max(b.snr_db as f64);
            fmin = fmin.min(b.freq_hz);
            fmax = fmax.max(b.freq_hz);
        }
        // the frequency lattice: the 260 kHz grid (or the 112 kHz grid of the CE plan)
        let (mut r, mut grid, mut phi0) = (0.0, 0.0, 0.0);
        for g in [GRID_HZ, GRID_CE_HZ] {
            let (mut sc, mut ss) = (0.0, 0.0);
            for &i in &all {
                let a = 2.0 * PI * (self.q[i].freq_hz / g).rem_euclid(1.0);
                sc += a.cos();
                ss += a.sin();
            }
            let rr = (sc * sc + ss * ss).sqrt() / m as f64;
            if rr > r {
                r = rr;
                grid = g;
                phi0 = ss.atan2(sc) / (2.0 * PI) * g;
            }
        }
        if r < 0.8 {
            return out;
        }
        let mut cells: Vec<i64> = all
            .iter()
            .map(|&i| ((self.q[i].freq_hz - phi0) / grid).round() as i64)
            .collect();
        cells.sort_unstable();
        cells.dedup();
        if cells.len() < 4 {
            return out;
        }
        out = XfLink {
            ok: true,
            period_sec: t,
            rate_hz: 1.0 / t,
            dev_hz: dev_sum / m as f64,
            mean_dur_sec: dur_sum / m as f64,
            snr_db: snr_max,
            bursts: m,
            channels: cells.len(),
            span_hz: fmax - fmin,
            grid_hz: grid,
            lattice_r: r,
            paired: false,
            band: 0,
        };
        if c2.count >= 4 {
            let d = (c2.centre - c1.centre).rem_euclid(t);
            out.paired = (d > 0.5e-3 && d < 4.5e-3) || (t - d > 0.5e-3 && t - d < 4.5e-3);
        }
        if self.centre > 0.0 {
            let f = 0.5 * (fmin + fmax);
            if f > 855e6 && f < 890e6 {
                out.band = 868;
            } else if f > 898e6 && f < 932e6 {
                out.band = 915;
            }
        }
        out
    }
}

fn band_name(band: u32) -> &'static str {
    match band {
        868 => "868 MHz",
        915 => "915 MHz",
        _ => "sub-GHz",
    }
}

pub struct CrossfireReceiver {
    fs: f64,
    centre: f64,
    finder: BurstFinder,
    tracker: Tracker,
    n_in: i64,
    burst_buf: Vec<Burst>,
    last_eval: f64,
    last_report: f64,
    last_ident: f64,
    n_bursts: u64,
    n_plausible: u64,
    n_ident: u64,
    decodes: u64,
    link: Option<(XfLink, f64)>,
    pow_acc: f64,
    pow_n: u64,
    level_db: f32,
    table_due: bool,
}

impl CrossfireReceiver {
    pub fn new(fs: f64) -> Self {
        let fs = if fs.is_finite() && fs >= 1e6 {
            fs
        } else {
            RATE
        };
        CrossfireReceiver {
            fs,
            centre: 0.0,
            finder: BurstFinder::new(fs, 9.0, 0.08),
            tracker: Tracker::default(),
            n_in: 0,
            burst_buf: Vec::new(),
            last_eval: -1.0,
            last_report: -1e9,
            last_ident: -1e9,
            n_bursts: 0,
            n_plausible: 0,
            n_ident: 0,
            decodes: 0,
            link: None,
            pow_acc: 0.0,
            pow_n: 0,
            level_db: -200.0,
            table_due: false,
        }
    }

    /// The last identification and its stream time.
    pub fn link(&self) -> Option<(XfLink, f64)> {
        self.link
    }
    /// Identifications so far (one every 2 s at most while the link is heard).
    pub fn identifications(&self) -> u64 {
        self.n_ident
    }

    fn on_burst(&mut self, b: &Burst, out: &mut RxOutput) {
        self.n_bursts += 1;
        if !(b.bw_hz >= 60e3 && b.bw_hz <= 400e3) {
            return;
        }
        let fs = self.fs;
        let nl = self.finder.frame_len() as i64;
        let h = self.finder.frame_hop() as i64;
        let dur_sec = (b.end - b.start - 2 * nl - h).max(0) as f64 / fs;
        if !(0.6e-3..=6e-3).contains(&dur_sec) {
            return;
        }
        let (disc, actual) = discriminate(&self.finder, b, 150e3, 8.0 * BAUD);
        if actual < 400e3 || disc.len() < 40 {
            return;
        }
        let per_sample = actual / (2.0 * PI);
        let step = fs / actual;
        let i0 = ((nl as f64 + 0.15 * dur_sec * fs) / step) as usize;
        let i1 = disc
            .len()
            .min(((nl as f64 + 0.85 * dur_sec * fs) / step) as usize);
        if i1 <= i0 + 20 {
            return;
        }
        let m = disc[i0..i1].iter().map(|&v| v as f64).sum::<f64>() / (i1 - i0) as f64;
        let mut dev: Vec<f32> = disc[i0..i1].iter().map(|&v| (v - m as f32).abs()).collect();
        let k = dev.len() * 3 / 4;
        dev.select_nth_unstable_by(k, |a, b| a.total_cmp(b));
        let x = XfBurst {
            t: (b.start + nl) as f64 / fs,
            freq_hz: self.centre + b.freq_hz + m * per_sample,
            dur_sec,
            bw_hz: b.bw_hz,
            dev_hz: dev[k] as f64 * per_sample,
            snr_db: b.snr_db,
        };
        if !self.tracker.add(x) {
            return;
        }
        self.n_plausible += 1;
        if self.last_eval >= 0.0 && x.t - self.last_eval < 0.025 {
            return;
        }
        self.last_eval = x.t;
        let l = self.tracker.evaluate();
        if !l.ok || x.t - self.last_report < 2.0 {
            return;
        }
        self.last_report = x.t;
        self.n_ident += 1;
        self.link = Some((l, x.t));
        self.table_due = true;
        let new_link = x.t - self.last_ident > SAME_LINK_SEC;
        self.last_ident = x.t;
        if !new_link {
            return;
        }
        let detail = format!(
            "TBS Crossfire, {:.0} Hz packet rate (FSK mode), hopping on {} channels over {:.1} MHz, shift {:.1} kHz, burst {:.1} ms{}, identified from {} bursts (frames are not decoded)",
            l.rate_hz,
            l.channels,
            l.span_hz / 1e6,
            l.dev_hz / 1e3,
            l.mean_dur_sec * 1e3,
            if l.paired {
                ", uplink and downlink seen"
            } else {
                ""
            },
            l.bursts
        );
        out.decodes.push(
            Decode::new(ID, detail)
                .field("type", "LINK")
                .field("band", band_name(l.band))
                .field("rate_hz", format!("{:.2}", l.rate_hz))
                .field("channels", l.channels)
                .field("span_mhz", format!("{:.2}", l.span_hz / 1e6))
                .field("grid_khz", format!("{:.0}", l.grid_hz / 1e3))
                .field("shift_khz", format!("{:.1}", l.dev_hz / 1e3))
                .field("burst_ms", format!("{:.2}", l.mean_dur_sec * 1e3))
                .field("paired", l.paired)
                .field("bursts", l.bursts)
                .field("snr_db", format!("{:.0}", l.snr_db))
                .field("freq_mhz", format!("{:.3}", x.freq_hz / 1e6)),
        );
        self.decodes += 1;
    }

    fn table(&self) -> TableOut {
        let rows = self
            .link
            .iter()
            .map(|(l, t)| {
                vec![
                    band_name(l.band).to_string(),
                    format!("{:.2}", l.rate_hz),
                    l.channels.to_string(),
                    format!("{:.2}", l.span_hz / 1e6),
                    format!("{:.0}", l.grid_hz / 1e3),
                    format!("{:.1}", l.dev_hz / 1e3),
                    format!("{:.2}", l.mean_dur_sec * 1e3),
                    if l.paired { "yes" } else { "" }.into(),
                    l.bursts.to_string(),
                    format!("{:.0}", l.snr_db),
                    format!("{t:.1}"),
                ]
            })
            .collect();
        TableOut {
            key: "crossfire".into(),
            title: "TBS Crossfire link (identification only)".into(),
            columns: [
                "band",
                "rate Hz",
                "channels",
                "span MHz",
                "grid kHz",
                "shift kHz",
                "burst ms",
                "up+down",
                "bursts",
                "SNR dB",
                "seen s",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        }
    }

    /// Closes the bursts still open (end of a recording, tests).
    pub fn flush(&mut self, out: &mut RxOutput) {
        let mut b = std::mem::take(&mut self.burst_buf);
        b.clear();
        self.finder.flush(&mut b);
        for x in &b {
            self.on_burst(x, out);
        }
        self.burst_buf = b;
    }
}

impl Receiver for CrossfireReceiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let x: Vec<Complex32> = iq
            .iter()
            .map(|v| {
                if v.re.is_finite() && v.im.is_finite() && v.re.abs() < 1e15 && v.im.abs() < 1e15 {
                    *v
                } else {
                    Complex32::default()
                }
            })
            .collect();
        self.pow_acc += x.iter().map(|v| v.norm_sqr() as f64).sum::<f64>();
        self.pow_n += x.len() as u64;
        if self.pow_n as f64 >= 0.05 * self.fs {
            self.level_db = (10.0 * (self.pow_acc / self.pow_n as f64 + 1e-20).log10()) as f32;
            self.pow_acc = 0.0;
            self.pow_n = 0;
        }
        let mut b = std::mem::take(&mut self.burst_buf);
        b.clear();
        self.finder.feed(&x, &mut b);
        for burst in &b {
            self.on_burst(burst, out);
        }
        self.burst_buf = b;
        self.finder.trim(i64::MAX);
        self.n_in += x.len() as i64;
        if self.table_due {
            self.table_due = false;
            out.tables.push(self.table());
        }
    }
    fn status(&self) -> RxStatus {
        let now = self.n_in as f64 / self.fs;
        let recent = self.link.filter(|(_, t)| now - t < 5.0);
        RxStatus {
            locked: recent.is_some(),
            level_db: self.level_db,
            snr_db: recent.map(|(l, _)| l.snr_db as f32),
            text: match recent {
                Some((l, _)) => format!(
                    "TBS Crossfire {}: {:.1} Hz, {} channels over {:.1} MHz{}",
                    band_name(l.band),
                    l.rate_hz,
                    l.channels,
                    l.span_hz / 1e6,
                    if l.paired {
                        ", uplink and downlink"
                    } else {
                        ""
                    }
                ),
                None => format!(
                    "searching for the Crossfire 150 Hz hop pattern: {} bursts, {} FSK bursts of the right shape",
                    self.n_bursts, self.n_plausible
                ),
            },
            decodes: self.decodes,
        }
    }
    fn reset(&mut self) {
        let c = self.centre;
        *self = CrossfireReceiver::new(self.fs);
        self.centre = c;
        self.tracker.set_centre_hz(c);
    }
    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let f = center + offset;
        let c = if center > 0.0 && f.is_finite() {
            f
        } else {
            0.0
        };
        if c != self.centre {
            self.centre = c;
            self.tracker.reset();
            self.tracker.set_centre_hz(c);
        }
    }
}

/// A channel plan of the test signal.
#[derive(Clone, Copy, Debug)]
pub struct Plan {
    /// First channel, Hz.
    pub f0: f64,
    pub grid: f64,
    /// Uplink channels (the downlink is `chans` higher, unless shared).
    pub chans: u32,
    pub shared: bool,
}

/// The Crossfire test signal (150 Hz FSK mode), built only from the public facts above: random filler bytes after an
/// assumed 0xAA preamble, an assumed Gaussian filter. NOT a recording and NOT the real frame: a pass proves the
/// identifier works on that description, not on real Crossfire hardware.
#[derive(Clone, Debug)]
pub struct XfConfig {
    pub plan: Plan,
    /// The frequency the samples are centred on.
    pub centre: f64,
    pub fs: f64,
    pub period_sec: f64,
    pub cfo: f64,
    pub up_ms: f64,
    pub down_ms: f64,
    /// False: one fixed channel.
    pub hop: bool,
    /// Burst times drawn at random instead of the 6.67 ms lattice (a random hopper).
    pub random_times: bool,
    /// != 0: frequencies drawn at random over the plan instead of the grid (a hopper off the grid).
    pub off_grid: bool,
    pub amp: f32,
    pub rate_bd: f64,
    pub dev_hz: f64,
    /// Burst power over the noise in 170 kHz (the width of a burst); >= 99: no noise.
    pub snr_db: f64,
    pub clock_ppm: f64,
    pub seed: u64,
}

impl XfConfig {
    /// The 915 MHz paired plan (50 up + 50 down from 902.165 MHz) heard at `centre`.
    pub fn new(centre: f64, fs: f64) -> Self {
        XfConfig {
            plan: Plan {
                f0: 902.165e6,
                grid: GRID_HZ,
                chans: 50,
                shared: false,
            },
            centre,
            fs,
            period_sec: PERIOD_SEC,
            cfo: 0.0,
            up_ms: 2.7,
            down_ms: 1.8,
            hop: true,
            random_times: false,
            off_grid: false,
            amp: 0.4,
            rate_bd: BAUD,
            dev_hz: DEV_HZ,
            snr_db: 30.0,
            clock_ppm: 0.0,
            seed: 5,
        }
    }
}

pub struct XfGen {
    c: XfConfig,
    rng: Rng,
    noise: Rng,
    sigma2: f64,
    /// Samples from absolute sample `base` on, still being added to.
    acc: VecDeque<Complex32>,
    base: u64,
    k: u64,
}

impl XfGen {
    pub fn new(c: XfConfig) -> Self {
        let sigma2 = if c.snr_db < 99.0 {
            // noise power in 170 kHz = 2 sigma^2 * 170e3 / fs
            (c.amp as f64).powi(2) / 10f64.powf(c.snr_db / 10.0) * c.fs / (2.0 * 170e3)
        } else {
            0.0
        };
        XfGen {
            rng: Rng::new(c.seed),
            noise: Rng::new(c.seed ^ 0x55AA),
            sigma2,
            acc: VecDeque::new(),
            base: 0,
            k: 0,
            c,
        }
    }

    /// The sample at time `t` of the transmitter's clock.
    fn at(&self, t: f64) -> usize {
        (t * self.c.fs / (1.0 + self.c.clock_ppm * 1e-6)) as usize
    }

    /// Adds the bursts of hop period `k` (period start 0.01 + k * period).
    fn render_period(&mut self) {
        let c = self.c.clone();
        let k = self.k;
        self.k += 1;
        let up = if c.hop {
            self.rng.next_u32() % c.plan.chans
        } else {
            3
        };
        let down = if c.plan.shared { up } else { up + c.plan.chans };
        let t0 = if c.random_times {
            0.01 + (k as f64 + self.rng.uniform()) * c.period_sec * 1.37
        } else {
            0.01 + k as f64 * c.period_sec
        };
        let t1 = t0 + c.up_ms * 1e-3 + 1.0e-3;
        for dir in 0..2 {
            let ch = if dir == 1 { down } else { up };
            let f = if c.off_grid {
                c.plan.f0 + self.rng.uniform() * c.plan.grid * c.plan.chans as f64
            } else {
                c.plan.f0 + ch as f64 * c.plan.grid
            } + c.cfo;
            let off = f - c.centre;
            let bytes =
                ((if dir == 1 { c.down_ms } else { c.up_ms }) * 1e-3 * c.rate_bd / 8.0) as usize;
            let mut air: Vec<u8> = (0..bytes.max(3))
                .map(|_| self.rng.next_u32() as u8)
                .collect();
            air[..3].fill(0xAA);
            if off.abs() > 0.4 * c.fs {
                continue;
            }
            let start = self.at(if dir == 1 { t1 } else { t0 }) as u64;
            if start < self.base {
                continue;
            }
            let bits = bits_of_bytes(&air, true);
            let len = (bits.len() as f64 * c.fs / c.rate_bd) as usize + 64;
            let rel = (start - self.base) as usize;
            if self.acc.len() < rel + len {
                self.acc.resize(rel + len, Complex32::default());
            }
            let buf = self.acc.make_contiguous();
            add_gfsk(
                &mut buf[rel..rel + len],
                0,
                &bits,
                c.rate_bd * (1.0 + c.clock_ppm * 1e-6),
                c.dev_hz,
                c.fs,
                off,
                c.amp,
            );
        }
    }

    /// Absolute sample before which nothing more is added.
    fn final_until(&self) -> u64 {
        let next_t =
            0.01 + self.k as f64 * self.c.period_sec * if self.c.random_times { 1.37 } else { 1.0 };
        self.at(next_t) as u64
    }
}

impl Generator for XfGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let mut i = 0;
        while i < out.len() {
            while self.final_until() <= self.base {
                self.render_period();
            }
            let ready = (self.final_until() - self.base) as usize;
            let n = ready.min(out.len() - i);
            for o in &mut out[i..i + n] {
                *o = self.acc.pop_front().unwrap_or_default();
            }
            self.base += n as u64;
            i += n;
        }
        if self.sigma2 > 0.0 {
            self.noise.add_noise(out, 2.0 * self.sigma2);
        }
    }
}
