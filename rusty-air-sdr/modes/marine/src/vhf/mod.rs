// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Marine VHF voice, channels 1 to 88 at 156 to 162 MHz: every channel of the captured span at once. A carrier
//! finder looks for carriers on the 25 kHz raster of the marine channels (every channel frequency is a multiple of
//! 25 kHz); each carrier gets a channelizer (mixed to 0 Hz, 48 kHz) and its own narrow-FM receiver with the quieting
//! squelch (voice.rs). Each transmission is reported with its channel (number, name, use), length and level; one
//! channel plays: the one picked, or with scan the first open one of the list (held until quiet for the hang time),
//! or the strongest open one; the priority watch on channel 16 takes over. Port of core/src/marinevhf
//! (marinevhf_rx.cpp, marinevhf_scan.cpp, marinevhf_channels.cpp).
//!
//! Input: 1.2 MHz complex centred on the tuned frequency (156.8 MHz by default: channels 1 to 28 and 60 to 88 of the
//! ship side between 156.2 and 157.4 MHz).

pub mod channels;

#[cfg(test)]
mod tests;

use crate::util::{Rng, db};
use crate::voice::{NfmChannel, VoiceLike};
use channels::{REGION_CODES, Region, find_frequency, find_label};
use rusty_air_sdr_core::{
    AudioBlock, Complex32, Decode, Error, Generator, Hz, ModeId, Param, Receiver, Result, RxOutput,
    RxStatus, TableOut,
};
use rusty_air_sdr_dsp::fir::lowpass_taps;
use rusty_air_sdr_dsp::{FirDecimator, Mixer};
use rusty_air_sdr_mode_cw::common::FftPlan;
use std::collections::VecDeque;
use std::f64::consts::PI;

mod generator;
mod receiver;
mod scan;

pub use generator::*;

pub const ID: ModeId = ModeId("marine_vhf");
pub const RATE: f64 = 1_200_000.0;
pub const DEFAULT_DIAL: f64 = 156.8e6;
const STEP_HZ: f64 = 25_000.0;
const NFFT: usize = 4096;
const BIN_HZ: f64 = RATE / NFFT as f64;
const ON_DB: f64 = 9.0;
const OFF_DB: f64 = 5.0;
const HOLD_SEC: f64 = 5.0;
const DEBOUNCE_SEC: f64 = 0.12;
const PRE_ROLL: usize = 300_000; // 0.25 s
const PLAY: &[&str] = &["auto", "scan"];

/// One followed carrier.
struct Chan {
    /// Offset from the centre of the span, Hz.
    off: f64,
    abs_mhz: f64,
    label: String,
    name: String,
    voice: bool,
    is16: bool,
    mix: Mixer,
    d1: FirDecimator<Complex32>,
    d2: FirDecimator<Complex32>,
    nfm: NfmChannel,
    t1: Vec<Complex32>,
    t2: Vec<Complex32>,
    t3: Vec<Complex32>,
    audio: Vec<f32>,
    last_on: f64,
    /// Signal time of the channel receiver's first sample.
    t0: f64,
}

impl Chan {
    fn new(off: f64, abs_mhz: f64, region: Region) -> Chan {
        let (label, name, voice, is16) = match (abs_mhz > 0.0)
            .then(|| find_frequency(region, abs_mhz, 0.0075))
            .flatten()
        {
            Some((c, coast)) => (
                format!("{}{}", c.label(), if coast { " (coast)" } else { "" }),
                c.name.clone(),
                c.voice(),
                c.number == 16 && c.suffix.is_none(),
            ),
            None => (String::new(), String::new(), true, false),
        };
        Chan {
            off,
            abs_mhz,
            label,
            name,
            voice,
            is16,
            mix: Mixer::new(RATE, -off),
            // 1.2 MHz -> 240 kHz -> 48 kHz; the voice path filters to +-6 kHz itself
            d1: FirDecimator::with_taps(
                5,
                lowpass_taps(56_000.0 / RATE as f32, 88_000.0 / RATE as f32),
            ),
            d2: FirDecimator::with_taps(
                5,
                lowpass_taps(24_000.0 / 240_000.0, 28_000.0 / 240_000.0),
            ),
            nfm: NfmChannel::new(),
            t1: Vec::new(),
            t2: Vec::new(),
            t3: Vec::new(),
            audio: Vec::new(),
            last_on: 0.0,
            t0: 0.0,
        }
    }

    fn title(&self) -> String {
        if self.label.is_empty() {
            format!("{:.4} MHz (off the channel plan)", self.abs_mhz)
        } else {
            format!("ch {} ({:.3} MHz)", self.label, self.abs_mhz)
        }
    }

    fn feed(&mut self, x: &[Complex32]) {
        self.mix.process(x, &mut self.t1);
        self.d1.process(&self.t1, &mut self.t2);
        self.d2.process(&self.t2, &mut self.t3);
        self.audio.clear();
        self.nfm.process(&self.t3, &mut self.audio);
    }
}

/// Activity of one channel over the session.
#[derive(Debug, Clone, Default)]
struct Stat {
    title: String,
    name: String,
    calls: u32,
    total: f64,
    last: f64,
    peak: f64,
}

pub struct MarineVhfReceiver {
    centre: Hz,
    region: Region,
    play: String,
    prio16: bool,
    squelch: i32,
    deemph: bool,
    max_carriers: usize,
    fft: FftPlan,
    win: Vec<f32>,
    frame: Vec<Complex32>,
    /// Smoothed power per raster position (key: raster index relative to the span centre's raster).
    raster: Vec<(i64, f64, f64, bool)>,
    chans: Vec<Chan>,
    pre: VecDeque<Complex32>,
    n_in: u64,
    audio_n: u64,
    level: f32,
    playing: Option<usize>,
    scan_last: Option<String>,
    hold_until: f64,
    stats: Vec<Stat>,
    calls: u64,
}

impl Default for MarineVhfReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl MarineVhfReceiver {
    pub fn new() -> MarineVhfReceiver {
        MarineVhfReceiver {
            centre: DEFAULT_DIAL,
            region: Region::International,
            play: "auto".into(),
            prio16: true,
            squelch: 50,
            deemph: true,
            max_carriers: 10,
            fft: FftPlan::new(NFFT),
            win: (0..NFFT)
                .map(|i| (0.5 - 0.5 * (2.0 * PI * (i as f64 + 0.5) / NFFT as f64).cos()) as f32)
                .collect(),
            frame: Vec::with_capacity(NFFT),
            raster: Vec::new(),
            chans: Vec::new(),
            pre: VecDeque::new(),
            n_in: 0,
            audio_n: 0,
            level: -200.0,
            playing: None,
            scan_last: None,
            hold_until: 0.0,
            stats: Vec::new(),
            calls: 0,
        }
    }

    fn now(&self) -> f64 {
        self.n_in as f64 / RATE
    }

    /// Offsets of the raster positions inside the span (multiples of 25 kHz in absolute frequency).
    fn raster_offsets(&self) -> Vec<(i64, f64)> {
        let c = if self.centre > 0.0 { self.centre } else { 0.0 };
        let first = ((c - 0.45 * RATE) / STEP_HZ).ceil() as i64;
        let last = ((c + 0.45 * RATE) / STEP_HZ).floor() as i64;
        (first..=last)
            .map(|k| (k, k as f64 * STEP_HZ - c))
            .collect()
    }

    fn take_calls(&mut self, out: &mut RxOutput) {
        let mut changed = false;
        for c in self.chans.iter_mut() {
            for call in std::mem::take(&mut c.nfm.calls) {
                self.calls += 1;
                changed = true;
                let title = c.title();
                let mut d = Decode::new(
                    ID,
                    format!(
                        "Marine VHF {}: {:.1} s, peak {:.0} dB",
                        title,
                        call.duration(),
                        call.peak_db
                    ),
                )
                .field(
                    "channel",
                    if c.label.is_empty() {
                        "off the plan".to_owned()
                    } else {
                        c.label.clone()
                    },
                )
                .field("mhz", format!("{:.4}", c.abs_mhz))
                .field("duration_s", format!("{:.1}", call.duration()))
                .field("start_s", format!("{:.2}", c.t0 + call.start))
                .field("peak_db", format!("{:.1}", call.peak_db))
                .field("mean_db", format!("{:.1}", call.mean_db));
                if !c.name.is_empty() {
                    d = d.field("use", &c.name);
                }
                out.decodes.push(d);
                if let Some(s) = self.stats.iter_mut().find(|s| s.title == title) {
                    s.calls += 1;
                    s.total += call.duration();
                    s.last = c.t0 + call.end;
                    s.peak = s.peak.max(call.peak_db);
                } else {
                    self.stats.push(Stat {
                        title,
                        name: c.name.clone(),
                        calls: 1,
                        total: call.duration(),
                        last: c.t0 + call.end,
                        peak: call.peak_db,
                    });
                    self.stats.truncate(200);
                }
            }
        }
        if changed {
            out.tables.push(self.table());
        }
    }

    fn table(&self) -> TableOut {
        let mut rows: Vec<Vec<String>> = self
            .chans
            .iter()
            .map(|c| {
                vec![
                    c.title(),
                    c.name.clone(),
                    if c.nfm.is_open() {
                        "open".into()
                    } else {
                        "carrier".into()
                    },
                    format!("{:.1}", c.nfm.level_db()),
                    String::new(),
                    String::new(),
                ]
            })
            .collect();
        for s in &self.stats {
            if let Some(r) = rows.iter_mut().find(|r| r[0] == s.title) {
                r[4] = s.calls.to_string();
                r[5] = format!("{:.1}", s.total);
            } else {
                rows.push(vec![
                    s.title.clone(),
                    s.name.clone(),
                    format!("last heard {:.0} s ago", (self.now() - s.last).max(0.0)),
                    format!("peak {:.1}", s.peak),
                    s.calls.to_string(),
                    format!("{:.1}", s.total),
                ]);
            }
        }
        TableOut {
            key: "marine_vhf".into(),
            title: "Marine VHF channels".into(),
            columns: ["Channel", "Use", "Now", "Level dB", "Calls", "Total s"]
                .iter()
                .map(|s| (*s).to_owned())
                .collect(),
            rows,
        }
    }

    fn feed_chunk(&mut self, x: &[Complex32], audio: &mut Vec<f32>) {
        for c in self.chans.iter_mut() {
            c.feed(x);
        }
        // the playing channel's audio, or silence: 1 audio sample per 25 input samples
        let want = ((self.n_in + x.len() as u64) / 25 - self.audio_n) as usize;
        match self.playing.and_then(|i| self.chans.get(i)) {
            Some(c) => {
                let mut a = c.audio.clone();
                a.resize(want, 0.0);
                audio.extend(a);
            }
            None => audio.extend(std::iter::repeat_n(0.0, want)),
        }
        self.audio_n += want as u64;
        self.n_in += x.len() as u64;
        for &v in x {
            self.pre.push_back(v);
        }
        while self.pre.len() > PRE_ROLL {
            self.pre.pop_front();
        }
        self.frame.extend_from_slice(x);
    }
}
