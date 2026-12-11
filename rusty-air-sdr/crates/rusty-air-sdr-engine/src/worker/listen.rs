// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Listening channels (the Channels tab of the Scan page, C++
//! `scan/channel_set.h`): more receivers on the same capture, each at its
//! own antenna frequency, all at the same time. Each channel measures its
//! level, says when its receiver hears a voice call, and gives its
//! decodes to the queue of the first mode. The sound of the channels that
//! play is mixed and plays in place of the sound of the first mode. The
//! sound of a channel can also go to a queue (a recording).
//!
//! The second mode (`second.rs`) is one receiver; this is a set of them.
//! A channel runs only while its frequency is in the captured band.

use super::*;
use rusty_air_sdr_core::AudioBlock;

/// Most listening channels (each one is a receiver: CPU).
pub const MAX_LISTEN: usize = 16;

/// One channel that the user asked for (`Command::SetListen`).
#[derive(Debug, Clone)]
pub struct ListenSpec {
    /// The caller's number of the channel (kept in [`ListenState`]).
    pub id: u32,
    pub mode: ModeId,
    /// The antenna frequency of the channel.
    pub freq: Hz,
    /// Mix its sound into the speakers.
    pub play: bool,
    /// Copy its sound into this queue (a recording; dropped when full).
    pub audio_out: Option<ChanTx<AudioBlock>>,
}

/// One channel now (`Snapshot::listen`).
#[derive(Debug, Clone, Default)]
pub struct ListenState {
    pub id: u32,
    pub freq: Hz,
    pub mode: Option<ModeId>,
    /// Its receiver runs on the capture now.
    pub active: bool,
    /// Why it does not run, or an error of its receiver.
    pub note: Option<String>,
    /// Power of the channel after the filter, dBFS (-200: nothing yet).
    pub level_db: f32,
    /// The receiver decodes a voice call now (`Receiver::voice_active`).
    pub voice: bool,
    /// The receiver gave sound in the last block.
    pub sound: bool,
    pub decodes: u64,
    pub status: RxStatus,
}

pub(super) struct ListenChan {
    spec: ListenSpec,
    p: Option<Pipeline>,
    rate: f64,
    center: Hz,
    shift: Hz,
    state: ListenState,
    rs: Option<AudioResampler>,
}

/// Part of the band that a channel must be in (as the second mode).
const FIT: f64 = 0.45;
/// Weight of a new block in the level.
const LEVEL_AVG: f32 = 0.3;

/// The mean power of `x` in dB (full scale 1 = 0 dB).
pub(super) fn power_db(x: &[Complex32]) -> Option<f32> {
    if x.is_empty() {
        return None;
    }
    let p = x.iter().map(|s| s.norm_sqr()).filter(|v| v.is_finite()).sum::<f32>() / x.len() as f32;
    Some(10.0 * p.max(1e-20).log10())
}

/// Add `b` into `mix` (frame by frame; `mix` grows to the longer one).
pub(super) fn mix_into(mix: &mut Vec<[f32; 2]>, b: &[[f32; 2]]) {
    if mix.len() < b.len() {
        mix.resize(b.len(), [0.0; 2]);
    }
    for (m, x) in mix.iter_mut().zip(b) {
        m[0] = (m[0] + x[0]).clamp(-1.0, 1.0);
        m[1] = (m[1] + x[1]).clamp(-1.0, 1.0);
    }
}

impl Worker {
    /// `Command::SetListen`: channels with the same id and mode keep their
    /// receiver (only the frequency and the sound change).
    pub(super) fn set_listen(&mut self, specs: Vec<ListenSpec>) {
        let mut old = std::mem::take(&mut self.listen);
        for s in specs.into_iter().take(MAX_LISTEN) {
            let mut c = match old.iter().position(|c| c.spec.id == s.id && c.spec.mode == s.mode) {
                Some(i) => old.swap_remove(i),
                None => ListenChan {
                    spec: s.clone(),
                    p: None,
                    rate: 0.0,
                    center: f64::NAN,
                    shift: f64::NAN,
                    state: ListenState { id: s.id, level_db: -200.0, ..ListenState::default() },
                    rs: None,
                },
            };
            if registry::info(s.mode).is_none() {
                c.state.note = Some(format!("unknown mode \"{}\"", s.mode));
            }
            c.state.freq = s.freq;
            c.state.mode = Some(s.mode);
            c.spec = s;
            self.listen.push(c);
        }
        self.dirty = true;
    }

    /// True when a listening channel plays its sound (the first is muted).
    pub(super) fn listen_plays(&self) -> bool {
        self.listen.iter().any(|c| c.spec.play && c.p.is_some())
    }

    /// The states for the snapshot.
    pub(super) fn listen_states(&self) -> Vec<ListenState> {
        self.listen.iter().map(|c| c.state.clone()).collect()
    }

    /// Give a block of the capture to each listening channel.
    pub(super) fn listen_step(&mut self, block: &[Complex32]) {
        if self.listen.is_empty() {
            return;
        }
        let center = self.tuned_center();
        let (rate, station) = (self.rate, self.station.clone());
        // the rate of the sound card and its clock correction (as `play_audio`)
        let dev_rate = self.audio.as_ref().map(|(d, _)| (d.rate(), d.feed.trim()));
        let live = self.source.as_ref().is_none_or(|s| s.is_realtime());
        let mut chans = std::mem::take(&mut self.listen);
        let mut mix: Vec<[f32; 2]> = Vec::new();
        let mut played = false;
        let mut decodes = Vec::new();
        for c in &mut chans {
            if !c.sync(rate, center, &station, &self.f.make_receiver) {
                continue;
            }
            let Some(p) = c.p.as_mut() else { continue };
            p.channel.process(block, &mut p.resampled);
            if let Some(db) = power_db(&p.resampled) {
                let l = &mut c.state.level_db;
                *l = if *l <= -199.0 { db } else { *l + LEVEL_AVG * (db - *l) };
            }
            p.out.clear();
            let (rx, iq, out) = (&mut p.rx, &p.resampled, &mut p.out);
            let ok = catch_unwind(AssertUnwindSafe(|| {
                rx.process(iq, out);
                (rx.status(), rx.voice_active())
            }));
            match ok {
                Ok((st, voice)) => {
                    c.state.status = st;
                    c.state.voice = voice;
                }
                Err(e) => {
                    c.state.note = Some(format!("receiver {} failed ({}); restarted it", registry::name(c.spec.mode), panic_text(e.as_ref())));
                    c.state.active = false;
                    c.p = None; // built again at the next block
                    continue;
                }
            }
            p.out.retune = None; // a channel never moves the radio
            c.state.decodes += p.out.decodes.len() as u64;
            decodes.append(&mut p.out.decodes);
            let audio = p.out.audio.take();
            c.state.sound = audio.is_some();
            if let Some(a) = audio {
                if let Some(tx) = &c.spec.audio_out {
                    let _ = tx.try_send(a.clone());
                }
                if c.spec.play
                    && let Some((r, trim)) = dev_rate
                {
                    let rs = c.rs.get_or_insert_with(|| AudioResampler::new(r));
                    rs.set_trim(trim);
                    let mut frames = Vec::new();
                    rs.process(&a, &mut frames);
                    mix_into(&mut mix, &frames);
                    played = true;
                }
            }
        }
        self.listen = chans;
        for d in decodes {
            self.deliver_decode(d);
        }
        if played
            && let Some((dev, _)) = self.audio.as_mut()
        {
            if let Some(cl) = self.cleanup.as_mut() {
                cl.process(mix.as_flattened_mut());
            }
            let ok = if live {
                dev.feed.push_live(&mix)
            } else if self.cfg.unpaced {
                dev.feed.push_plain(&mix)
            } else {
                dev.feed.push_file(&mix)
            };
            if !ok {
                self.shared.dropped.fetch_add(1, Ordering::Relaxed);
            }
        }
        self.dirty = true;
    }
}

impl ListenChan {
    /// Build, move or stop the receiver to agree with the capture. True
    /// when it runs.
    fn sync(&mut self, rate: f64, center: Hz, station: &Station, make: &RxFn) -> bool {
        let shift = self.spec.freq - center;
        if rate <= 0.0 || shift.abs() > rate * FIT || registry::info(self.spec.mode).is_none() {
            self.p = None;
            self.state.active = false;
            if registry::info(self.spec.mode).is_some() {
                self.state.note =
                    Some(if rate > 0.0 { "does not fit in the captured band".into() } else { "starts with the radio".into() });
            }
            return false;
        }
        if let Some(p) = self.p.as_mut()
            && self.rate == rate
        {
            if self.center != center || self.shift != shift {
                self.center = center;
                self.shift = shift;
                p.channel.set_shift(-shift);
                let rx = &mut p.rx;
                let _ = catch_unwind(AssertUnwindSafe(|| rx.set_tuning(center, shift)));
            }
            return true;
        }
        let Some(info) = registry::info(self.spec.mode) else { return false };
        let mode = self.spec.mode;
        let mut rx = match guarded(mode, || make(mode)) {
            Ok(Some(rx)) => rx,
            Ok(None) => {
                self.state.note = Some(format!("unknown mode \"{mode}\""));
                return false;
            }
            Err(e) => {
                self.state.note = Some(e);
                return false;
            }
        };
        let ok = catch_unwind(AssertUnwindSafe(|| {
            rx.set_station(station);
            rx.set_tuning(center, shift);
        }));
        if ok.is_err() {
            self.state.note = Some(format!("{}: settings failed", registry::name(mode)));
            return false;
        }
        self.p = Some(Pipeline::new(rx, info, rate, shift));
        self.rate = rate;
        self.center = center;
        self.shift = shift;
        self.state.note = None;
        self.state.active = true;
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn power_and_mix() {
        let x = vec![Complex32::new(0.1, 0.0); 100];
        assert!((power_db(&x).unwrap() + 20.0).abs() < 0.01);
        assert_eq!(power_db(&[]), None);
        let mut m = vec![[0.5, 0.5]];
        mix_into(&mut m, &[[0.7, -0.2], [0.1, 0.1]]);
        assert_eq!(m, vec![[1.0, 0.3], [0.1, 0.1]]);
    }
}
