// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The channel plan of a DMR Tier III network, learnt while listening.
//!
//! A Tier III grant names the voice channel by its logical number only (LPCN); which frequency that is, is in the
//! network's own configuration. Without a hand-made plan the follower cannot go to the call. The learner finds the
//! numbers by itself, three ways:
//!
//! * the network says it: a grant with absolute parameters or a channel announcement (the DMR receiver decodes them
//!   into a `type=channel_freq` decode, or puts `freq_hz` on the grant);
//! * a grant for channel N (talkgroup T, slot S) is followed within [`MATCH_S`] by the voice of that call (T, the same
//!   talker, slot S) on a carrier the program hears: the whole-span receivers (`wide_freq_hz`) or the main receiver
//!   itself (a control channel that carries voice on its other slot). Channel N is that carrier;
//! * two channels known: a network numbers its channels on a raster, so the other numbers follow from the line
//!   through them (an estimate, also for channels outside the capture). The spacing must be a multiple of 6.25 kHz.

use super::grant::proto_of_mode;
use crate::trunkpool::{GrantEvent, Proto};
use rusty_air_sdr_core::Decode;
use std::collections::{BTreeMap, VecDeque};

/// The voice of a granted call comes within this time after the grant, s.
pub const MATCH_S: f64 = 3.0;
/// The raster that channel spacings are a multiple of, Hz.
const RASTER_HZ: f64 = 6250.0;
/// The widest channel spacing taken for a line, Hz.
const MAX_SPACING_HZ: f64 = 50_000.0;
/// A known channel this far from the line breaks it (the plan is not a line), Hz.
const LINE_TOLERANCE_HZ: f64 = 2500.0;
/// A channel estimated from the line is at most this far from the known ones, Hz.
const MAX_REACH_HZ: f64 = 30e6;
/// Most grants waiting for their voice.
const MAX_PENDING: usize = 64;

/// How the frequency of a channel is known.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Learnt {
    /// The network announced it.
    Announced,
    /// A call granted on it was heard on that carrier.
    Heard,
    /// From the line through the known channels.
    Estimated,
}

impl Learnt {
    pub fn name(self) -> &'static str {
        match self {
            Learnt::Announced => "announced by the network",
            Learnt::Heard => "heard",
            Learnt::Estimated => "estimated from the other channels",
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct Pending {
    t: f64,
    channel: i64,
    slot: i32,
    tg: i64,
    src: i64,
}

/// See the module text.
#[derive(Debug, Clone, Default)]
pub struct ChannelLearner {
    pending: VecDeque<Pending>,
    announced: BTreeMap<i64, f64>,
    /// Per channel: the carriers its calls were heard on, with how many times.
    heard: BTreeMap<i64, Vec<(f64, u32)>>,
}

fn field<'a>(d: &'a Decode, key: &str) -> Option<&'a str> {
    d.fields
        .iter()
        .find(|(k, _)| k == key)
        .map(|(_, v)| v.trim())
}

fn num(d: &Decode, key: &str) -> Option<f64> {
    field(d, key)
        .and_then(|v| v.trim_start_matches("TG ").parse::<f64>().ok())
        .filter(|v| v.is_finite())
}

impl ChannelLearner {
    /// Forget everything (another network).
    pub fn clear(&mut self) {
        *self = ChannelLearner::default();
    }

    /// A grant whose channel has no frequency yet: its voice may come.
    pub fn note_grant(&mut self, now: f64, g: &GrantEvent) {
        if g.proto != Proto::DmrTier3 || g.channel < 0 || g.tg < 0 {
            return;
        }
        // a newer grant of the talkgroup is where its voice goes now
        self.pending
            .retain(|p| now - p.t <= MATCH_S && p.tg != g.tg);
        self.pending.push_back(Pending {
            t: now,
            channel: g.channel,
            slot: g.slot,
            tg: g.tg,
            src: g.src,
        });
        while self.pending.len() > MAX_PENDING {
            self.pending.pop_front();
        }
    }

    /// Read a decode of a DMR receiver. `here_hz`: the carrier of the main receiver, when its decodes may be read
    /// (not while a second receiver of the same mode decodes another carrier: its decodes look the same). Returns
    /// the channel learnt, if one is.
    pub fn note_decode(
        &mut self,
        now: f64,
        d: &Decode,
        here_hz: Option<f64>,
    ) -> Option<(i64, f64)> {
        if proto_of_mode(d.mode.0) != Some(Proto::DmrTier3) {
            return None;
        }
        if field(d, "type") == Some("channel_freq") {
            let (ch, hz) = (num(d, "channel")?, num(d, "freq_hz")?);
            return self.announce(ch as i64, hz).then_some((ch as i64, hz));
        }
        // the voice of a call: not a control block (`opcode`), not a grant, not data
        if field(d, "opcode").is_some()
            || !matches!(field(d, "kind"), Some("group" | "unit to unit"))
        {
            return None;
        }
        let tg = num(d, "destination")? as i64;
        let src = num(d, "source").map_or(-1, |s| s as i64);
        let slot = num(d, "slot").map_or(-1, |s| s as i32);
        let hz = num(d, "wide_freq_hz").or(here_hz).filter(|h| *h > 0.0)?;
        self.pending.retain(|p| now - p.t <= MATCH_S);
        let fits = |p: &&Pending| {
            p.tg == tg
                && (p.slot < 0 || slot < 0 || p.slot == slot)
                && (p.src < 0 || src < 0 || p.src == src)
        };
        let mut channels: Vec<i64> = self
            .pending
            .iter()
            .filter(fits)
            .map(|p| p.channel)
            .collect();
        channels.sort_unstable();
        channels.dedup();
        // two grants of the talkgroup on two channels: which one this is cannot be told
        let [ch] = channels[..] else { return None };
        if self.announced.contains_key(&ch) {
            return None;
        }
        self.pending.retain(|p| p.channel != ch || p.tg != tg);
        let votes = self.heard.entry(ch).or_default();
        let n = match votes
            .iter_mut()
            .find(|(f, _)| (f - hz).abs() <= LINE_TOLERANCE_HZ)
        {
            Some(v) => {
                v.1 += 1;
                v.1
            }
            None => {
                votes.push((hz, 1));
                1
            }
        };
        // one carrier is one channel: a channel heard there as often or more often before keeps it
        let near = |f: f64| (f - hz).abs() <= LINE_TOLERANCE_HZ;
        let rival = self
            .heard
            .iter()
            .any(|(&c, v)| c != ch && v.iter().any(|&(f, k)| near(f) && k > n));
        if rival || self.announced.iter().any(|(&c, &f)| c != ch && near(f)) {
            if let Some(v) = self.heard.get_mut(&ch) {
                v.retain(|&(f, _)| !near(f));
            }
            self.heard.retain(|_, v| !v.is_empty());
            return None;
        }
        for (&c, v) in self.heard.iter_mut() {
            if c != ch {
                v.retain(|&(f, _)| !near(f));
            }
        }
        self.heard.retain(|_, v| !v.is_empty());
        Some((ch, self.heard_hz(ch)?))
    }

    /// The network told the frequency of a channel; true when it is new.
    pub fn announce(&mut self, channel: i64, hz: f64) -> bool {
        if channel < 0 || !(1e6..=3e9).contains(&hz) {
            return false;
        }
        self.announced
            .insert(channel, hz)
            .is_none_or(|old| (old - hz).abs() >= 1.0)
    }

    fn heard_hz(&self, channel: i64) -> Option<f64> {
        self.heard
            .get(&channel)?
            .iter()
            .max_by_key(|(_, n)| *n)
            .map(|(f, _)| *f)
    }

    /// The channels whose frequency was announced or heard.
    pub fn known(&self) -> Vec<(i64, f64, Learnt)> {
        let mut v: Vec<(i64, f64, Learnt)> = self
            .announced
            .iter()
            .map(|(&c, &f)| (c, f, Learnt::Announced))
            .collect();
        v.extend(
            self.heard
                .keys()
                .filter(|c| !self.announced.contains_key(c))
                .filter_map(|&c| Some((c, self.heard_hz(c)?, Learnt::Heard))),
        );
        v.sort_by_key(|k| k.0);
        v
    }

    /// The line through the known channels: frequency of channel 0 and the spacing, Hz. None with fewer than two
    /// channels, a spacing that is not a multiple of 6.25 kHz, or a channel off the line.
    pub fn line(&self) -> Option<(f64, f64)> {
        let k = self.known();
        let (lo, hi) = (k.first()?, k.last()?);
        if hi.0 == lo.0 {
            return None;
        }
        let spacing = (hi.1 - lo.1) / (hi.0 - lo.0) as f64;
        let steps = spacing / RASTER_HZ;
        if spacing.abs() < RASTER_HZ * 0.99
            || spacing.abs() > MAX_SPACING_HZ
            || (steps - steps.round()).abs() > 0.05
        {
            return None;
        }
        let spacing = steps.round() * RASTER_HZ;
        let base = lo.1 - spacing * lo.0 as f64;
        k.iter()
            .all(|c| (base + spacing * c.0 as f64 - c.1).abs() <= LINE_TOLERANCE_HZ)
            .then_some((base, spacing))
    }

    /// The frequency of a channel and how it is known.
    pub fn freq(&self, channel: i64) -> Option<(f64, Learnt)> {
        if let Some(&f) = self.announced.get(&channel) {
            return Some((f, Learnt::Announced));
        }
        if let Some(f) = self.heard_hz(channel) {
            return Some((f, Learnt::Heard));
        }
        let (base, spacing) = self.line()?;
        let f = base + spacing * channel as f64;
        let near = self.known().iter().any(|c| (c.1 - f).abs() <= MAX_REACH_HZ);
        (channel >= 0 && f > 1e6 && near).then_some((f, Learnt::Estimated))
    }
}
