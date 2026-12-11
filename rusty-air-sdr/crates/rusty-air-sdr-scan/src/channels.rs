// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The listening set of the Channels tab (port of C++
//! `scan/channel_set.h`). Pure logic: times are seconds on any steady
//! clock that the caller picks.
//!
//! A channel is a frequency inside the captured band that is listened to.
//! The engine runs one receiver per channel on the same capture
//! (`rusty_air_sdr_engine::Command::SetListen`). A channel opens when there is
//! proof of a signal on it ([`ChannelSet::prove`]: the hunt parked on it,
//! its receiver hears a voice call, or its level is over its squelch), and
//! stays open for its hang after the last proof ([`ChannelSet::tick`]
//! closes it).
//!
//! Only open channels are audible. The mix: when a channel is soloed, only
//! the soloed channels play (solo wins over mute); otherwise each open
//! channel that is not muted plays.
//!
//! The set has no fixed size. [`ChannelSet::report_cost`] gives the
//! measured CPU cost of one channel; [`ChannelSet::soft_limit`] is the
//! number of channels that the budget allows (no limit until a cost was
//! measured).

use serde::{Deserialize, Serialize};

/// The width of a channel that the hunt or "+ Channel" adds.
pub const DEFAULT_WIDTH_HZ: f64 = 12_500.0;

/// One channel of the set.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ListenChannel {
    pub id: u32,
    pub freq_hz: f64,
    /// Mode id ("nfm").
    pub mode: String,
    pub bandwidth_hz: f64,
    /// The level (dBFS) over which the channel opens by itself.
    pub squelch_db: f64,
    pub hang_s: f64,
    /// The latest level (set by the caller).
    #[serde(skip)]
    pub level_db: f64,
    pub muted: bool,
    pub solo: bool,
    /// Record its sound (the caller writes the file).
    pub recording: bool,
    /// Proof seen and still inside the hang.
    #[serde(skip)]
    pub open: bool,
    /// The time of the last proof; < 0: never.
    #[serde(skip)]
    pub last_voice_s: f64,
}

impl Default for ListenChannel {
    fn default() -> Self {
        ListenChannel {
            id: 0,
            freq_hz: 0.0,
            mode: String::new(),
            bandwidth_hz: DEFAULT_WIDTH_HZ,
            squelch_db: -40.0,
            hang_s: 1.5,
            level_db: -200.0,
            muted: false,
            solo: false,
            recording: false,
            open: false,
            last_voice_s: -1.0,
        }
    }
}

/// See the module text.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct ChannelSet {
    ch: Vec<ListenChannel>,
    next_id: u32,
    #[serde(skip)]
    centre_hz: f64,
    #[serde(skip)]
    span_hz: f64,
    /// CPU time per second of signal that the channels may use together,
    /// ms (0: no budget).
    pub budget_ms: f64,
    #[serde(skip)]
    cost_ms: f64,
}

impl ChannelSet {
    pub fn new(budget_ms: f64) -> ChannelSet {
        ChannelSet { budget_ms, next_id: 1, ..ChannelSet::default() }
    }

    /// The captured band (centre and width, Hz).
    pub fn set_span(&mut self, centre_hz: f64, span_hz: f64) {
        self.centre_hz = centre_hz;
        self.span_hz = span_hz;
    }

    /// True when the whole width of the channel is inside the band (no
    /// edge cut).
    pub fn in_span(&self, freq_hz: f64, bandwidth_hz: f64) -> bool {
        self.span_hz > 0.0 && (freq_hz - self.centre_hz).abs() + bandwidth_hz / 2.0 <= self.span_hz / 2.0
    }

    /// The measured cost of one channel (exponential average).
    pub fn report_cost(&mut self, ms_per_channel: f64) {
        if !ms_per_channel.is_finite() || ms_per_channel < 0.0 {
            return;
        }
        self.cost_ms = if self.cost_ms <= 0.0 { ms_per_channel } else { self.cost_ms * 0.8 + ms_per_channel * 0.2 };
    }

    pub fn soft_limit(&self) -> usize {
        if self.budget_ms <= 0.0 || self.cost_ms <= 0.0 {
            return usize::MAX;
        }
        ((self.budget_ms / self.cost_ms) as usize).max(1)
    }

    /// Add a channel; an existing channel within its width of `freq_hz` is
    /// returned in its place. None: outside the band, or the set is at its
    /// soft limit (or at `max`).
    pub fn add(&mut self, freq_hz: f64, mode: &str, bandwidth_hz: f64, max: usize) -> Option<u32> {
        if let Some(c) = self.channel_at(freq_hz) {
            return Some(c.id);
        }
        if !freq_hz.is_finite() || !self.in_span(freq_hz, bandwidth_hz) || self.ch.len() >= self.soft_limit().min(max) {
            return None;
        }
        let id = self.next_id.max(1);
        self.next_id = id + 1;
        self.ch.push(ListenChannel { id, freq_hz, mode: mode.to_owned(), bandwidth_hz, ..ListenChannel::default() });
        Some(id)
    }

    pub fn remove(&mut self, id: u32) -> bool {
        let n = self.ch.len();
        self.ch.retain(|c| c.id != id);
        self.ch.len() != n
    }

    /// Proof of a signal on `freq_hz` at `now`: opens the channel there,
    /// or adds one with `mode` (when `add` is true and there is room).
    pub fn prove(&mut self, freq_hz: f64, mode: &str, now: f64, add: bool, max: usize) -> Option<u32> {
        let id = match self.channel_at(freq_hz) {
            Some(c) => c.id,
            None if add => self.add(freq_hz, mode, DEFAULT_WIDTH_HZ, max)?,
            None => return None,
        };
        let c = self.find_mut(id)?;
        c.open = true;
        c.last_voice_s = now;
        Some(id)
    }

    /// The engine's report of a channel: its level and if its receiver
    /// hears a voice call. A voice call, or a level over the squelch, is
    /// proof.
    pub fn report(&mut self, id: u32, level_db: f64, voice: bool, now: f64) {
        if let Some(c) = self.find_mut(id) {
            c.level_db = level_db;
            if voice || level_db >= c.squelch_db {
                c.open = true;
                c.last_voice_s = now;
            }
        }
    }

    /// Close the channels whose hang ran out.
    pub fn tick(&mut self, now: f64) {
        for c in &mut self.ch {
            if c.open && (c.last_voice_s < 0.0 || now - c.last_voice_s >= c.hang_s) {
                c.open = false;
            }
        }
    }

    /// Seconds of hang left on an open channel (0 when closed).
    pub fn hang_left(c: &ListenChannel, now: f64) -> f64 {
        if !c.open || c.last_voice_s < 0.0 {
            return 0.0;
        }
        (c.hang_s - (now - c.last_voice_s)).max(0.0)
    }

    pub fn any_solo(&self) -> bool {
        self.ch.iter().any(|c| c.solo)
    }

    /// Passes the mix (solo wins over mute), open or not.
    pub fn in_mix(&self, c: &ListenChannel) -> bool {
        if self.any_solo() { c.solo } else { !c.muted }
    }

    /// Open and passing the mix.
    pub fn audible(&self, id: u32) -> bool {
        self.find(id).is_some_and(|c| c.open && self.in_mix(c))
    }

    pub fn mute_all(&mut self, on: bool) {
        for c in &mut self.ch {
            c.muted = on;
        }
    }

    pub fn find(&self, id: u32) -> Option<&ListenChannel> {
        self.ch.iter().find(|c| c.id == id)
    }
    pub fn find_mut(&mut self, id: u32) -> Option<&mut ListenChannel> {
        self.ch.iter_mut().find(|c| c.id == id)
    }
    pub fn channels(&self) -> &[ListenChannel] {
        &self.ch
    }
    pub fn open_count(&self) -> usize {
        self.ch.iter().filter(|c| c.open).count()
    }

    fn channel_at(&self, freq_hz: f64) -> Option<&ListenChannel> {
        self.ch.iter().find(|c| (c.freq_hz - freq_hz).abs() <= c.bandwidth_hz / 2.0)
    }
}

/// The filter of the Channels tab.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum ChannelFilter {
    #[default]
    All,
    Talking,
    Recording,
    Muted,
}

impl ChannelFilter {
    pub const ALL: [ChannelFilter; 4] = [ChannelFilter::All, ChannelFilter::Talking, ChannelFilter::Recording, ChannelFilter::Muted];

    pub fn name(self) -> &'static str {
        match self {
            ChannelFilter::All => "All",
            ChannelFilter::Talking => "Talking",
            ChannelFilter::Recording => "Recording",
            ChannelFilter::Muted => "Muted",
        }
    }

    pub fn passes(self, c: &ListenChannel) -> bool {
        match self {
            ChannelFilter::All => true,
            ChannelFilter::Talking => c.open,
            ChannelFilter::Recording => c.recording,
            ChannelFilter::Muted => c.muted,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn set() -> ChannelSet {
        let mut s = ChannelSet::new(0.0);
        s.set_span(446.1e6, 2.4e6);
        s
    }

    #[test]
    fn add_in_span_without_duplicates() {
        let mut s = set();
        let a = s.add(446.00625e6, "nfm", 12_500.0, 16).unwrap();
        assert_eq!(s.add(446.0065e6, "nfm", 12_500.0, 16), Some(a));
        assert_eq!(s.add(440e6, "nfm", 12_500.0, 16), None);
        assert_eq!(s.add(447.2995e6, "nfm", 12_500.0, 16), None, "the edge cuts the channel");
        let b = s.add(446.01875e6, "nfm", 12_500.0, 2).unwrap();
        assert_ne!(a, b);
        assert_eq!(s.add(446.5e6, "nfm", 12_500.0, 2), None, "at max");
        assert!(s.remove(a));
        assert!(!s.remove(a));
        assert_eq!(s.channels().len(), 1);
    }

    #[test]
    fn soft_limit_follows_the_cost() {
        let mut s = ChannelSet::new(10.0);
        assert_eq!(s.soft_limit(), usize::MAX);
        s.report_cost(2.0);
        assert_eq!(s.soft_limit(), 5);
        s.report_cost(f64::NAN);
        assert_eq!(s.soft_limit(), 5);
        s.report_cost(100.0);
        assert_eq!(s.soft_limit(), 1);
    }

    #[test]
    fn proof_opens_and_the_hang_closes() {
        let mut s = set();
        let id = s.prove(446.1e6, "nfm", 10.0, true, 16).unwrap();
        assert!(s.find(id).unwrap().open);
        assert_eq!(s.prove(446.3e6, "nfm", 10.0, false, 16), None);
        s.tick(11.0);
        assert!((ChannelSet::hang_left(s.find(id).unwrap(), 11.0) - 0.5).abs() < 1e-9);
        s.tick(11.5);
        assert!(!s.find(id).unwrap().open);
        // level over the squelch, or a voice call, is proof
        s.report(id, -60.0, false, 12.0);
        assert!(!s.find(id).unwrap().open);
        assert_eq!(s.find(id).unwrap().level_db, -60.0);
        s.report(id, -30.0, false, 12.0);
        assert!(s.find(id).unwrap().open);
        s.tick(20.0);
        s.report(id, -90.0, true, 20.0);
        assert!(s.find(id).unwrap().open);
    }

    #[test]
    fn solo_wins_over_mute() {
        let mut s = set();
        let a = s.prove(446.0e6, "nfm", 1.0, true, 16).unwrap();
        let b = s.prove(446.2e6, "nfm", 1.0, true, 16).unwrap();
        assert!(s.audible(a) && s.audible(b));
        s.find_mut(a).unwrap().muted = true;
        assert!(!s.audible(a) && s.audible(b));
        s.find_mut(a).unwrap().solo = true;
        assert!(s.audible(a) && !s.audible(b));
        s.find_mut(a).unwrap().solo = false;
        s.mute_all(true);
        assert!(!s.audible(a) && !s.audible(b));
        s.mute_all(false);
        s.tick(10.0);
        assert!(!s.audible(a), "closed");
        assert!(ChannelFilter::Talking.passes(s.find(b).unwrap()) == s.find(b).unwrap().open);
    }

    #[test]
    fn saves_the_channels_not_their_state() {
        let mut s = set();
        let a = s.prove(446.0e6, "nfm", 1.0, true, 16).unwrap();
        s.find_mut(a).unwrap().recording = true;
        let back: ChannelSet = serde_json::from_str(&serde_json::to_string(&s).unwrap()).unwrap();
        let c = back.find(a).unwrap();
        assert!(c.recording && !c.open && c.last_voice_s < 0.0);
        let mut back = back;
        back.set_span(446.1e6, 2.4e6);
        assert_ne!(back.add(446.5e6, "nfm", 12_500.0, 16), Some(a), "new ids go on");
    }
}
