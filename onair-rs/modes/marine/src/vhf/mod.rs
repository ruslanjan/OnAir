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
use onair_core::{
    AudioBlock, Complex32, Decode, Error, Generator, Hz, ModeId, Param, Receiver, Result, RxOutput,
    RxStatus, TableOut,
};
use onair_dsp::fir::lowpass_taps;
use onair_dsp::{FirDecimator, Mixer};
use onair_mode_cw::common::FftPlan;
use std::collections::VecDeque;
use std::f64::consts::PI;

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

    fn on_frame(&mut self) {
        let mut w: Vec<Complex32> = self
            .frame
            .iter()
            .zip(&self.win)
            .map(|(v, &h)| *v * h)
            .collect();
        self.fft.run(&mut w);
        let p: Vec<f64> = w.iter().map(|v| f64::from(v.norm_sqr())).collect();
        let mut sorted = p.clone();
        let mid = sorted.len() / 2;
        sorted.select_nth_unstable_by(mid, f64::total_cmp);
        let floor = sorted[mid].max(1e-30);
        let now = self.now();
        let frame_sec = NFFT as f64 / RATE;
        let alpha = (frame_sec / 0.05).min(1.0);
        let offs = self.raster_offsets();
        if self.raster.len() != offs.len()
            || self.raster.first().map(|r| r.0) != offs.first().map(|o| o.0)
        {
            self.raster = offs.iter().map(|&(k, _)| (k, 0.0, -1.0, false)).collect();
        }
        for (i, &(_, off)) in offs.iter().enumerate() {
            let b0 = (off / BIN_HZ).round() as i64;
            let half = (4000.0 / BIN_HZ) as i64;
            let mut s = 0.0;
            for b in b0 - half..=b0 + half {
                s += p[b.rem_euclid(NFFT as i64) as usize];
            }
            let ratio = 10.0 * (s / ((2 * half + 1) as f64 * floor)).log10();
            let r = &mut self.raster[i];
            r.1 += alpha * (ratio - r.1);
            // r.2: time the level went above the on threshold (debounce), r.3: on
            if r.1 > ON_DB {
                if r.2 < 0.0 {
                    r.2 = now;
                }
                if !r.3 && now - r.2 >= DEBOUNCE_SEC {
                    r.3 = true;
                }
            } else {
                r.2 = -1.0;
                if r.1 < OFF_DB {
                    r.3 = false;
                }
            }
        }
        // channels: new carriers get a receiver (with the last 0.25 s replayed); receivers of carriers gone for the
        // hold time go once their call has ended
        for i in 0..offs.len() {
            let on = self.raster[i].3;
            let off = offs[i].1;
            if let Some(c) = self.chans.iter_mut().find(|c| (c.off - off).abs() < 1.0) {
                if on {
                    c.last_on = now;
                }
                continue;
            }
            if !on || self.chans.len() >= self.max_carriers {
                continue;
            }
            let abs = if self.centre > 0.0 {
                (self.centre + off) / 1e6
            } else {
                0.0
            };
            let mut c = Chan::new(off, abs, self.region);
            c.nfm.squelch = self.squelch;
            c.nfm.deemphasis = self.deemph;
            c.last_on = now;
            c.t0 = now - self.pre.len() as f64 / RATE;
            let pre: Vec<Complex32> = self.pre.iter().copied().collect();
            c.feed(&pre);
            self.chans.push(c);
        }
        let before = self.chans.len();
        let playing = self.playing.map(|i| self.chans[i].off);
        self.chans
            .retain(|c| now - c.last_on < HOLD_SEC || c.nfm.in_call());
        if self.chans.len() != before {
            self.playing = playing.and_then(|o| self.chans.iter().position(|c| c.off == o));
        }
        self.decide(now);
    }

    fn decide(&mut self, now: f64) {
        let open = |c: &Chan| c.nfm.is_open();
        let prio = if self.prio16 {
            self.chans.iter().position(|c| c.is16 && open(c))
        } else {
            None
        };
        let pick = match self.play.as_str() {
            "auto" => {
                // the strongest open voice channel, sticky
                let cur = self
                    .playing
                    .filter(|&i| self.chans.get(i).is_some_and(|c| c.nfm.in_call()));
                let best = self
                    .chans
                    .iter()
                    .enumerate()
                    .filter(|(_, c)| open(c) && c.voice)
                    .max_by(|a, b| a.1.nfm.level_db().total_cmp(&b.1.nfm.level_db()))
                    .map(|(i, _)| i);
                match (cur, best) {
                    (Some(c), Some(b))
                        if self.chans[b].nfm.level_db() > self.chans[c].nfm.level_db() + 6.0 =>
                    {
                        Some(b)
                    }
                    (Some(c), _) => Some(c),
                    (None, b) => b,
                }
            }
            "scan" => {
                // hold the channel until it has been quiet for the hang time, then the next open one after it
                let cur = self.playing.filter(|&i| self.chans.get(i).is_some());
                if let Some(c) = cur.filter(|&i| open(&self.chans[i])) {
                    self.hold_until = now + 2.0;
                    Some(c)
                } else if cur.is_some() && now < self.hold_until {
                    cur
                } else {
                    let mut v: Vec<(f64, usize)> = self
                        .chans
                        .iter()
                        .enumerate()
                        .filter(|(_, c)| open(c) && c.voice)
                        .map(|(i, c)| (c.abs_mhz, i))
                        .collect();
                    v.sort_by(|a, b| a.0.total_cmp(&b.0));
                    let last = self
                        .scan_last
                        .as_ref()
                        .and_then(|l| self.chans.iter().find(|c| &c.label == l))
                        .map(|c| c.abs_mhz);
                    let next = v
                        .iter()
                        .find(|(f, _)| last.is_none_or(|l| *f > l))
                        .or(v.first())
                        .map(|x| x.1);
                    if let Some(i) = next {
                        self.scan_last = Some(self.chans[i].label.clone());
                        self.hold_until = now + 2.0;
                    }
                    next
                }
            }
            label => {
                let ch = find_label(self.region, label);
                ch.and_then(|ch| {
                    self.chans.iter().position(|c| {
                        (c.abs_mhz - ch.ship_mhz).abs() < 0.0075
                            || (c.abs_mhz - ch.coast_mhz).abs() < 0.0075
                    })
                })
            }
        };
        self.playing = prio.or(pick);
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

impl Receiver for MarineVhfReceiver {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let x: Vec<Complex32> = iq.iter().map(|v| crate::util::clean(*v)).collect();
        let p = x.iter().map(|v| f64::from(v.norm_sqr())).sum::<f64>() / x.len() as f64;
        self.level = db(p) as f32;
        let mut audio = Vec::with_capacity(x.len() / 25 + 1);
        let mut i = 0;
        while i < x.len() {
            // pieces end on the finder's frames, so the result does not depend on the block size
            let take = (NFFT - self.frame.len()).min(x.len() - i);
            self.feed_chunk(&x[i..i + take], &mut audio);
            i += take;
            if self.frame.len() == NFFT {
                self.on_frame();
                self.frame.clear();
            }
            self.take_calls(out);
        }
        out.audio = Some(AudioBlock {
            rate: 48_000,
            channels: 1,
            samples: audio,
        });
    }

    fn status(&self) -> RxStatus {
        let open: Vec<String> = self
            .chans
            .iter()
            .filter(|c| c.nfm.is_open())
            .map(|c| c.title())
            .collect();
        let playing = self
            .playing
            .and_then(|i| self.chans.get(i))
            .map(|c| c.title());
        RxStatus {
            locked: !open.is_empty(),
            level_db: self.level,
            snr_db: None,
            text: format!(
                "{} carriers, open: {}; playing: {}; {} calls; plan {}",
                self.chans.len(),
                if open.is_empty() {
                    "none".into()
                } else {
                    open.join(", ")
                },
                playing.unwrap_or_else(|| "nothing".into()),
                self.calls,
                self.region.name()
            ),
            decodes: self.calls,
        }
    }

    fn reset(&mut self) {
        let keep = (
            self.centre,
            self.region,
            self.play.clone(),
            self.prio16,
            self.squelch,
            self.deemph,
            self.max_carriers,
            std::mem::take(&mut self.stats),
            self.calls,
        );
        *self = MarineVhfReceiver::new();
        (
            self.centre,
            self.region,
            self.play,
            self.prio16,
            self.squelch,
            self.deemph,
            self.max_carriers,
            self.stats,
            self.calls,
        ) = keep;
    }

    fn params(&self) -> Vec<Param> {
        let mut play: Vec<String> = PLAY.iter().map(|s| (*s).to_owned()).collect();
        play.extend(
            channels::channels(self.region)
                .iter()
                .filter(|c| c.voice())
                .map(|c| c.label()),
        );
        let play_ref: Vec<&str> = play.iter().map(String::as_str).collect();
        vec![
            Param::choice("region", "Channel plan", self.region.code(), &REGION_CODES),
            Param::choice("play", "Play", &self.play, &play_ref),
            Param::bool("priority16", "Priority watch on 16", self.prio16),
            Param::int("squelch", "Squelch", i64::from(self.squelch), 0, 100),
            Param::bool("deemphasis", "De-emphasis (750 us)", self.deemph),
            Param::int(
                "carriers",
                "Carriers followed at once",
                self.max_carriers as i64,
                1,
                24,
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let flag = |v: &str| -> Result<bool> {
            match v {
                "true" | "1" | "on" => Ok(true),
                "false" | "0" | "off" => Ok(false),
                _ => Err(Error::Format(format!("\"{v}\": not true or false"))),
            }
        };
        let int = |v: &str, lo: i64, hi: i64| -> Result<i64> {
            let n: i64 = v
                .trim()
                .parse()
                .map_err(|_| Error::Format(format!("\"{v}\": not a number")))?;
            if (lo..=hi).contains(&n) {
                Ok(n)
            } else {
                Err(Error::Format(format!("{lo} .. {hi}")))
            }
        };
        match key {
            "region" => {
                self.region = Region::parse(value)
                    .ok_or_else(|| Error::Format(format!("\"{value}\": not a plan")))?;
                self.chans.clear();
                self.playing = None;
            }
            "play" => {
                if PLAY.contains(&value) {
                    self.play = value.to_owned();
                } else {
                    let c = find_label(self.region, value)
                        .ok_or_else(|| Error::Format(format!("\"{value}\": no such channel")))?;
                    self.play = c.label();
                }
            }
            "priority16" => self.prio16 = flag(value)?,
            "squelch" => {
                self.squelch = int(value, 0, 100)? as i32;
                for c in self.chans.iter_mut() {
                    c.nfm.squelch = self.squelch;
                }
            }
            "deemphasis" => {
                self.deemph = flag(value)?;
                for c in self.chans.iter_mut() {
                    c.nfm.deemphasis = self.deemph;
                }
            }
            "carriers" => self.max_carriers = int(value, 1, 24)? as usize,
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        Ok(())
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        // the channels sit where they are in the samples: the span's centre is what counts
        let _ = offset;
        if center.is_finite() && center >= 0.0 && (center - self.centre).abs() > 1.0 {
            self.centre = center;
            self.chans.clear();
            self.raster.clear();
            self.playing = None;
        }
    }
}

// ---- test signal

/// A transmission of the test signal: channel frequency (MHz), start and length (s), relative level.
#[derive(Debug, Clone, Copy)]
pub struct Tx {
    pub mhz: f64,
    pub start: f64,
    pub len: f64,
    pub level: f64,
}

/// The demo traffic: channel 13 (bridge to bridge), 16 (distress and calling), 6 (intership) and 72, overlapping.
pub fn demo_traffic() -> Vec<Tx> {
    vec![
        Tx {
            mhz: 156.650,
            start: 0.5,
            len: 2.0,
            level: 1.0,
        },
        Tx {
            mhz: 156.300,
            start: 1.0,
            len: 1.5,
            level: 0.5,
        },
        Tx {
            mhz: 156.800,
            start: 3.0,
            len: 1.5,
            level: 1.0,
        },
        Tx {
            mhz: 156.625,
            start: 3.5,
            len: 1.0,
            level: 0.7,
        },
    ]
}

/// FM voice transmissions (3 kHz deviation) in noise at 1.2 MHz around `centre`; `snr_db` is the carrier to noise
/// in 12.5 kHz of a level 1 transmission. Made sample by sample, `period` seconds repeating.
pub struct MarineVhfGen {
    txs: Vec<Tx>,
    centre: f64,
    period: f64,
    sigma: f32,
    cfo: f64,
    rng: Rng,
    n: u64,
    ph: Vec<f64>,
    voice: Vec<VoiceLike>,
}

impl Default for MarineVhfGen {
    fn default() -> Self {
        Self::new()
    }
}

impl MarineVhfGen {
    /// The test signal: the demo traffic every 6 s, 15 dB carrier to noise in 12.5 kHz.
    pub fn new() -> MarineVhfGen {
        MarineVhfGen::with(demo_traffic(), DEFAULT_DIAL, 6.0, 15.0, 0.0, 1)
    }

    pub fn with(
        txs: Vec<Tx>,
        centre: f64,
        period: f64,
        snr_db: f64,
        cfo: f64,
        seed: u64,
    ) -> MarineVhfGen {
        let n = txs.len();
        MarineVhfGen {
            txs,
            centre,
            period: period.max(0.1),
            sigma: crate::util::sigma_for(0.04, snr_db, 12_500.0, RATE),
            cfo,
            rng: Rng::new(seed),
            n: 0,
            ph: vec![0.0; n],
            voice: vec![VoiceLike::default(); n],
        }
    }
}

impl Generator for MarineVhfGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            let t = (self.n as f64 / RATE) % self.period;
            let mut v = Complex32::default();
            for (k, tx) in self.txs.iter().enumerate() {
                let f = (tx.mhz * 1e6 - self.centre) + self.cfo;
                let on = t >= tx.start && t < tx.start + tx.len;
                let a = if on { self.voice[k].next(RATE) } else { 0.0 };
                self.ph[k] = (self.ph[k] + 2.0 * PI * (f + 3000.0 * a) / RATE) % (2.0 * PI);
                if on {
                    let amp = 0.2 * tx.level;
                    v += Complex32::new(
                        (amp * self.ph[k].cos()) as f32,
                        (amp * self.ph[k].sin()) as f32,
                    );
                }
            }
            *o = v + Complex32::new(
                self.rng.gauss() as f32 * self.sigma,
                self.rng.gauss() as f32 * self.sigma,
            );
            self.n += 1;
        }
    }
}
