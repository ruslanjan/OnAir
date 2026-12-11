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
//! The bursts come from the burst finder of rusty-air-sdr-mode-halow (`rclink::fsk`); each plausible FSK burst (width, length,
//! shift) goes to the tracker, which names Crossfire only when three facts agree over about 0.8 s: the bursts sit on
//! a 6.67 ms timing lattice, on a 260 kHz (or 112 kHz) frequency lattice over at least four channels, and each has the
//! right width, length and shift.

use rusty_air_sdr_core::{
    Complex32, Decode, Generator, Hz, ModeId, Receiver, RxOutput, RxStatus, TableOut,
};
use rusty_air_sdr_mode_halow::rclink::fsk::{Burst, BurstFinder, add_gfsk, bits_of_bytes, discriminate};
use rusty_air_sdr_mode_halow::util::Rng;
use std::collections::VecDeque;
use std::f64::consts::PI;

mod generator;
mod tracker;

pub use generator::*;
pub use tracker::*;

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
