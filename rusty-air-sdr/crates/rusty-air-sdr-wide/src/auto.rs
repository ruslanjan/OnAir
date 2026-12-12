// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Whole-span decoding found automatically: the narrowband part of the C++
//! `WideSession` (`engine/wide_session.cpp`, `engine/wide_modes.cpp`).
//!
//! ```text
//! span -> CarrierFinder (carriers on a channel raster)
//!      -> per new carrier: a known channel (the user's list)? its mode
//!         else about 1.2 s of the carrier at baseband -> sigid::identify
//!         -> the mode of the best candidate, or AM / NFM from the
//!            modulation, else the air band (118 to 137 MHz) is AM
//!      -> a channel of the bank with a receiver of that mode
//! carrier removed (hold time over, out of the span) -> channel removed
//! ```
//!
//! Every carrier is in the list ([`AutoEntry`]) with its state. The user
//! can switch an entry off, or give it a mode by hand. The C++ CPU guard is
//! replaced by the cap on the carriers ([`AutoConfig::max_carriers`]).
//! [`Auto`] runs on the worker thread.

use crate::bank::{Bank, ChannelId, ChannelSpec};
use crate::carrierfind::{CarrierCfg, CarrierFinder};
use crate::channel::{ChannelPath, Source};
use crate::sigid;
use rusty_air_sdr_core::{Complex32, Hz, ModeId};
use std::sync::mpsc;

mod pick;

use pick::{BlockRegions, choose, wide_identity};
use serde::{Deserialize, Serialize};

/// The channel ids of the automatic channels start here (the handle's ids
/// count up from 1).
pub const AUTO_ID_BASE: u32 = 1 << 30;

/// Settings of the automatic search.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct AutoConfig {
    /// Channel raster, Hz.
    pub step_hz: f64,
    /// Threshold above the noise floor, dB.
    pub on_db: f64,
    /// Carriers followed at most.
    pub max_carriers: usize,
    /// Seconds a carrier is kept after it stops.
    pub hold_sec: f64,
    /// Seconds of a carrier that the identifier gets.
    pub ident_sec: f64,
    /// Tries before a carrier is "unidentified".
    pub ident_attempts: u32,
    /// Known channels: (absolute Hz, mode id). A carrier within 7 kHz gets
    /// this mode without identification.
    pub known: Vec<(Hz, String)>,
    /// An analogue AM / FM carrier gets an AM / NFM receiver.
    pub analogue: bool,
    /// A narrow carrier from 118 to 137 MHz that is not identified is AM.
    pub airband: bool,
    /// The mode for a carrier that stays unidentified (empty: none).
    pub fallback: String,
    /// Every carrier gets a receiver of this mode at once, without
    /// identification (empty: identify). The C++ "Whole span" switch: the
    /// mode of the main receiver on every signal of the span.
    pub force: String,
}

impl Default for AutoConfig {
    fn default() -> Self {
        AutoConfig {
            step_hz: 12_500.0,
            on_db: 9.0,
            max_carriers: 16,
            hold_sec: 8.0,
            ident_sec: 1.2,
            ident_attempts: 3,
            known: Vec::new(),
            analogue: true,
            airband: true,
            fallback: String::new(),
            force: String::new(),
        }
    }
}

/// The state of one entry.
#[derive(Debug, Clone, PartialEq)]
pub enum AutoState {
    /// The signal is watched to find out what it is.
    Identifying,
    /// A receiver decodes it.
    Running(ChannelId),
    /// Switched off by the user.
    Off,
    /// Identified, but no mode of the port decodes it.
    NoDecoder,
    /// Could not be identified.
    Unidentified,
}

impl AutoState {
    pub fn text(&self) -> &'static str {
        match self {
            AutoState::Identifying => "identifying",
            AutoState::Running(_) => "running",
            AutoState::Off => "off",
            AutoState::NoDecoder => "no decoder",
            AutoState::Unidentified => "unidentified",
        }
    }
}

/// One carrier as the panel sees it.
#[derive(Debug, Clone)]
pub struct AutoEntry {
    /// The carrier's id (stays while it is tracked).
    pub id: u32,
    pub abs_hz: Hz,
    pub width_hz: f64,
    pub level_db: f64,
    pub snr_db: f64,
    pub active: bool,
    pub mode: Option<ModeId>,
    /// What the identifier said ("POCSAG (72 %)", "known channel").
    pub identity: String,
    pub state: AutoState,
}

struct Entry {
    id: u32,
    mode: Option<ModeId>,
    identity: String,
    state: AutoState,
    /// The mode was given by hand.
    manual: bool,
    tries: u32,
    path: Option<ChannelPath>,
    buf: Vec<Complex32>,
    /// The identification of `buf`, running on a thread of its own: its
    /// decoders take ~0.1 s, too long for the wide worker's block.
    job: Option<mpsc::Receiver<sigid::IdResult>>,
}

/// The automatic search (see the module text).
pub struct Auto {
    cfg: AutoConfig,
    finder: CarrierFinder,
    center: Hz,
    rate: f64,
    entries: Vec<Entry>,
    next_chan: u32,
    mix: Vec<Complex32>,
    /// What the identifier found before: (absolute Hz, mode). A carrier
    /// that comes back there gets its receiver at once (a trunked system
    /// keys a carrier only for the call, and the call must not wait).
    learned: Vec<(Hz, ModeId)>,
    /// Wait for each identification in `process` (tests that feed samples
    /// faster than real time).
    wait_ident: bool,
}

/// Entries of the learned list at most.
const MAX_LEARNED: usize = 64;

/// Identifications that run at the same time at most (each keeps a buffer).
const MAX_IDENT: usize = 4;

fn chan_of(id: u32) -> ChannelId {
    ChannelId(AUTO_ID_BASE.wrapping_add(id))
}

impl Auto {
    pub fn new(cfg: AutoConfig) -> Auto {
        Auto {
            cfg,
            finder: CarrierFinder::default(),
            center: 0.0,
            rate: 0.0,
            entries: Vec::new(),
            next_chan: 0,
            mix: Vec::new(),
            learned: Vec::new(),
            wait_ident: false,
        }
    }

    /// Wait in [`Auto::process`] for each identification to finish, for a
    /// caller that feeds samples faster than real time (tests, files).
    pub fn wait_for_identification(&mut self, on: bool) {
        self.wait_ident = on;
    }

    pub fn config(&self) -> &AutoConfig {
        &self.cfg
    }

    fn finder_cfg(&self) -> CarrierCfg {
        CarrierCfg {
            step_hz: self.cfg.step_hz,
            on_db: self.cfg.on_db,
            off_db: (self.cfg.on_db - 4.0).max(1.0),
            hold_sec: self.cfg.hold_sec,
            max_carriers: self.cfg.max_carriers.max(1),
            prior_hz: self.priors(),
            ..CarrierCfg::default()
        }
    }

    fn priors(&self) -> Vec<f64> {
        self.cfg
            .known
            .iter()
            .map(|k| k.0 - self.center)
            .filter(|f| f.abs() < self.rate / 2.0)
            .collect()
    }

    fn known_mode(&self, abs: Hz) -> Option<ModeId> {
        self.cfg
            .known
            .iter()
            .filter(|k| (k.0 - abs).abs() <= 7_000.0)
            .min_by(|a, b| (a.0 - abs).abs().total_cmp(&(b.0 - abs).abs()))
            .and_then(|k| rusty_air_sdr_modes::registry::lookup(&k.1).map(|d| d.info.id))
    }

    fn learned_mode(&self, abs: Hz) -> Option<ModeId> {
        self.learned
            .iter()
            .find(|k| (k.0 - abs).abs() <= 3_000.0)
            .map(|k| k.1)
    }

    /// New settings: the search starts again (the automatic channels go).
    pub fn set_config(&mut self, cfg: AutoConfig, bank: &mut Bank) {
        self.cfg = cfg;
        self.learned.clear();
        self.clear(bank);
        if self.rate > 0.0 {
            self.finder.configure(self.rate, self.finder_cfg());
        }
    }

    /// Remove every automatic channel and forget the carriers.
    pub fn clear(&mut self, bank: &mut Bank) {
        for e in self.entries.drain(..) {
            if let AutoState::Running(c) = e.state {
                bank.remove(c);
            }
        }
        self.finder.reset();
    }

    /// Switch an entry off or on.
    pub fn set_enabled(&mut self, id: u32, on: bool, bank: &mut Bank) {
        let Some(e) = self.entries.iter_mut().find(|e| e.id == id) else {
            return;
        };
        if !on {
            if let AutoState::Running(c) = e.state {
                bank.remove(c);
            }
            e.state = AutoState::Off;
            e.path = None;
            e.buf = Vec::new();
        } else if e.state == AutoState::Off {
            e.state = AutoState::Identifying;
            e.tries = 0;
        }
    }

    /// Give an entry a mode by hand (None: identify it again).
    pub fn set_mode(&mut self, id: u32, mode: Option<ModeId>, bank: &mut Bank) {
        let Some(e) = self.entries.iter_mut().find(|e| e.id == id) else {
            return;
        };
        if let AutoState::Running(c) = e.state {
            bank.remove(c);
        }
        e.manual = mode.is_some();
        e.mode = mode;
        e.tries = 0;
        e.path = None;
        e.buf = Vec::new();
        e.state = AutoState::Identifying;
        if mode.is_some() {
            e.identity = "set by hand".into();
        }
    }

    /// The list, lowest frequency first.
    pub fn entries(&self) -> Vec<AutoEntry> {
        let mut v: Vec<AutoEntry> = self
            .finder
            .carriers()
            .iter()
            .filter_map(|c| {
                let e = self.entries.iter().find(|e| e.id == c.id)?;
                Some(AutoEntry {
                    id: c.id,
                    abs_hz: self.center + c.hz,
                    width_hz: c.width_hz,
                    level_db: c.level_db,
                    snr_db: c.snr_db,
                    active: c.active,
                    mode: e.mode,
                    identity: e.identity.clone(),
                    state: e.state.clone(),
                })
            })
            .collect();
        // by frequency: the level changes each block, and a list sorted by
        // it moved the rows under the mouse (finding B12)
        v.sort_by(|a, b| a.abs_hz.total_cmp(&b.abs_hz));
        v
    }

    /// Noise floor of the span, dB full scale.
    pub fn noise_db(&self) -> f64 {
        self.finder.noise_db()
    }

    /// One span block (on the worker thread, before the bank's).
    pub fn process(&mut self, x: &[Complex32], center: Hz, rate: f64, bank: &mut Bank) {
        if !(rate.is_finite() && rate > 0.0 && center.is_finite()) || x.is_empty() {
            return;
        }
        if rate != self.rate {
            self.clear(bank);
            self.rate = rate;
            self.center = center;
            self.finder.configure(rate, self.finder_cfg());
        } else if center != self.center {
            self.finder.shift(center - self.center);
            self.center = center;
            self.finder.set_priors(self.priors(), false);
        }
        self.finder.feed(x);
        // not the wrapped edge of tune beside (no real signal there)
        let span = crate::bank::usable_span(rate, bank.dc_shift());
        for id in self.finder.take_removed() {
            if let Some(i) = self.entries.iter().position(|e| e.id == id) {
                if let AutoState::Running(c) = self.entries[i].state {
                    bank.remove(c);
                }
                self.entries.remove(i);
            }
        }
        // new carriers
        let cars: Vec<(u32, f64, f64)> = self
            .finder
            .carriers()
            .iter()
            .map(|c| (c.id, c.hz, c.width_hz))
            .filter(|&(_, hz, w)| in_span(span, hz, w))
            .collect();
        for &(id, _, _) in &cars {
            if !self.entries.iter().any(|e| e.id == id) {
                self.entries.push(Entry {
                    id,
                    mode: None,
                    identity: String::new(),
                    state: AutoState::Identifying,
                    manual: false,
                    tries: 0,
                    path: None,
                    buf: Vec::new(),
                    job: None,
                });
            }
        }
        // identification and the channels
        let mut busy = self
            .entries
            .iter()
            .filter(|e| e.path.is_some() || e.job.is_some())
            .count();
        let mut regs = BlockRegions::default();
        for &(id, hz, width) in &cars {
            let abs = self.center + hz;
            let known = self.known_mode(abs);
            let learned = self.learned_mode(abs);
            let force = rusty_air_sdr_modes::registry::lookup(&self.cfg.force).map(|d| d.info.id);
            let Some(e) = self.entries.iter_mut().find(|e| e.id == id) else {
                continue;
            };
            if e.state != AutoState::Identifying {
                continue;
            }
            if e.mode.is_none()
                && let Some(m) = force
            {
                e.mode = Some(m);
                e.identity = "whole span".into();
            }
            if e.mode.is_none()
                && let Some(m) = known
            {
                e.mode = Some(m);
                e.identity = "known channel".into();
            }
            if e.mode.is_none()
                && let Some(m) = learned
            {
                e.mode = Some(m);
                e.identity = format!("{} (seen before)", rusty_air_sdr_modes::registry::name(m));
            }
            if e.mode.is_none() {
                // collect the carrier at baseband
                if e.path.is_none() && e.job.is_none() {
                    if let Some(t) = wide_identity(regs.get(x, rate), self.center, hz) {
                        e.identity = t;
                        e.state = AutoState::NoDecoder;
                        continue;
                    }
                    if busy >= MAX_IDENT {
                        continue;
                    }
                    busy += 1;
                    let out = (3.0 * width.max(self.cfg.step_hz)).clamp(8e3, rate);
                    e.path = Some(ChannelPath::new(Source::Direct, rate, hz, out));
                    e.buf.clear();
                }
                let r = match e.job.as_ref().map(|j| j.try_recv()) {
                    Some(Ok(r)) => {
                        e.job = None;
                        r
                    }
                    Some(Err(mpsc::TryRecvError::Empty)) => continue,
                    Some(Err(mpsc::TryRecvError::Disconnected)) => {
                        // the thread died: try again
                        e.job = None;
                        continue;
                    }
                    None => {
                        let Some(p) = e.path.as_mut() else {
                            continue;
                        };
                        p.retune(hz);
                        self.mix.clear();
                        p.process(x, &mut self.mix);
                        e.buf.extend_from_slice(&self.mix);
                        let out = p.out_rate();
                        if (e.buf.len() as f64) < self.cfg.ident_sec * out {
                            continue;
                        }
                        // named as "Tuned channel" names it: the decoders of the
                        // best candidates prove it (DMR and P25 have the same
                        // 4FSK; without them DMR came out "P25 Phase 1")
                        let buf = std::mem::take(&mut e.buf);
                        e.path = None;
                        let (tx, rx) = mpsc::channel();
                        let spawned = std::thread::Builder::new()
                            .name("rusty-air-sdr-wide-id".into())
                            .spawn(move || {
                                let o = sigid::Options {
                                    rf_hz: abs,
                                    lo_hz: 0.0,
                                    hi_hz: 0.0,
                                };
                                let _ = tx.send(sigid::identify_verified(
                                    &buf,
                                    out,
                                    &o,
                                    sigid::MAX_TRIES,
                                ));
                            });
                        if spawned.is_err() {
                            continue;
                        }
                        if !self.wait_ident {
                            e.job = Some(rx);
                            continue;
                        }
                        match rx.recv() {
                            Ok(r) => r,
                            Err(_) => continue,
                        }
                    }
                };
                e.tries += 1;
                let (mode, identity) = choose(&r, abs, width, &self.cfg);
                e.identity = identity;
                match mode {
                    Some(m) => {
                        e.mode = Some(m);
                        // analogue speech changes; only a digital mode is kept
                        if m.0 != "am" && m.0 != "nfm" && self.learned.len() < MAX_LEARNED {
                            self.learned.push((abs, m));
                        }
                    }
                    None if r.verdict == sigid::Verdict::Likely
                        && r.cands.first().is_some_and(|c| c.mode.is_none()) =>
                    {
                        e.state = AutoState::NoDecoder;
                        continue;
                    }
                    None => {
                        if e.tries >= self.cfg.ident_attempts.max(1) {
                            let fb = rusty_air_sdr_modes::registry::lookup(&self.cfg.fallback)
                                .map(|d| d.info.id);
                            if fb.is_some() {
                                e.mode = fb;
                                e.identity = format!("{} (fallback)", e.identity);
                            } else {
                                e.state = AutoState::Unidentified;
                            }
                        }
                        if e.mode.is_none() {
                            continue;
                        }
                    }
                }
            }
            let Some(mode) = e.mode else {
                continue;
            };
            self.next_chan = self.next_chan.wrapping_add(1);
            let cid = chan_of(self.next_chan);
            let name = format!(
                "auto {} {:.4} MHz",
                rusty_air_sdr_modes::registry::name(mode),
                abs / 1e6
            );
            let mut spec = ChannelSpec::new(mode, (abs / 100.0).round() * 100.0).named(&name);
            if e.manual {
                spec.name = format!("{name} (by hand)");
            }
            match bank.add(cid, spec) {
                Ok(()) => e.state = AutoState::Running(cid),
                Err(err) => {
                    e.identity = format!("{}; {err}", e.identity);
                    e.state = AutoState::NoDecoder;
                }
            }
        }
    }
}

/// True when a carrier at `hz` (from the centre), `w` wide, is inside `span`.
fn in_span(span: (Hz, Hz), hz: Hz, w: Hz) -> bool {
    hz - w / 2.0 >= span.0 && hz + w / 2.0 <= span.1
}
