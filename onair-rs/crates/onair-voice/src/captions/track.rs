// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The cue list of one receiver, on its audio clock.

use super::{CaptionText, cue_timestamp, split_sentences};
use crate::transcript::TranscriptEntry;
use std::sync::Mutex;

/// One caption.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct CaptionCue {
    /// Seconds on the audio clock of the track.
    pub start: f64,
    pub end: f64,
    /// The clock when the cue arrived (it is on the screen from then on).
    pub shown_at: f64,
    /// As spoken.
    pub text: String,
    /// English, "" when none.
    pub translation: String,
    pub lang: String,
}

#[derive(Default)]
struct Inner {
    clock: f64,
    origin: f64,
    anchor_clock: f64,
    anchor_wall: i64,
    cues: Vec<CaptionCue>,
}

const MAX_CUES: usize = 4000;

/// The cues of one receiver. All methods may be called from every thread.
#[derive(Default)]
pub struct CaptionTrack {
    m: Mutex<Inner>,
}

impl CaptionTrack {
    pub fn new() -> CaptionTrack {
        CaptionTrack::default()
    }

    fn lock(&self) -> std::sync::MutexGuard<'_, Inner> {
        self.m.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// The audio clock: `n` samples at `rate` were played, the last one at
    /// the wall time `end_wall_ms`.
    pub fn on_audio(&self, n: usize, rate: u32, end_wall_ms: i64) {
        if n == 0 || rate == 0 {
            return;
        }
        let mut g = self.lock();
        g.clock += n as f64 / f64::from(rate);
        g.anchor_clock = g.clock;
        g.anchor_wall = end_wall_ms;
    }

    /// Seconds of audio since the track began.
    pub fn clock(&self) -> f64 {
        self.lock().clock
    }

    /// The audio clock at a wall time.
    pub fn clock_at(&self, wall_ms: i64) -> f64 {
        let g = self.lock();
        g.anchor_clock - (g.anchor_wall - wall_ms) as f64 / 1000.0
    }

    /// A new station: the cues and the clock start again.
    pub fn reset(&self) {
        *self.lock() = Inner::default();
    }

    /// A recording starts now: its time 0 is this clock value.
    pub fn mark_origin(&self) {
        let mut g = self.lock();
        g.origin = g.clock;
    }

    pub fn origin(&self) -> f64 {
        self.lock().origin
    }

    pub fn len(&self) -> usize {
        self.lock().cues.len()
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// A transcript entry becomes one or more cues. Returns how many.
    pub fn add(&self, e: &TranscriptEntry) -> usize {
        let sent = split_sentences(&e.text, 84);
        if sent.is_empty() {
            return 0;
        }
        let tr = split_sentences(&e.translation, 84);
        let mut g = self.lock();
        let wall = if e.start_ms != 0 {
            e.start_ms
        } else {
            e.wall * 1000
        };
        let t0 = g.anchor_clock - (g.anchor_wall - wall) as f64 / 1000.0;
        let dur = e.dur_sec.max(0.5);
        let total: usize = sent.iter().map(|s| s.len().max(1)).sum();
        let mut at = t0;
        let first = g.cues.len();
        for (i, s) in sent.iter().enumerate() {
            let share = dur * s.len().max(1) as f64 / total as f64;
            let translation = if tr.len() == sent.len() {
                tr[i].clone()
            } else {
                // another number of sentences: an equal share of them
                tr[i * tr.len() / sent.len()..(i + 1) * tr.len() / sent.len()].join(" ")
            };
            let cue = CaptionCue {
                start: at,
                end: at + share.max(dur.min(1.0)),
                shown_at: g.clock,
                text: s.clone(),
                translation,
                lang: e.lang.clone(),
            };
            at += share;
            g.cues.push(cue);
        }
        // the cues do not overlap: a cue ends when the next one starts
        for i in first..g.cues.len().saturating_sub(1) {
            let next = g.cues[i + 1].start.max(g.cues[i].start + 0.2);
            g.cues[i].end = g.cues[i].end.min(next);
        }
        if g.cues.len() > MAX_CUES {
            g.cues.drain(..MAX_CUES / 4);
        }
        sent.len()
    }

    pub fn cues(&self) -> Vec<CaptionCue> {
        self.lock().cues.clone()
    }

    /// The cues on the screen now: arrived and not yet held for long
    /// enough, newest last, at most `max_lines`.
    pub fn visible(&self, max_lines: usize) -> Vec<CaptionCue> {
        let g = self.lock();
        let mut v: Vec<CaptionCue> = g
            .cues
            .iter()
            .rev()
            .take_while(|c| {
                let hold = (1.5 + 0.07 * c.text.len() as f64).clamp(2.5, 8.0);
                g.clock - c.shown_at <= hold
            })
            .take(max_lines)
            .cloned()
            .collect();
        v.reverse();
        v
    }

    fn export(&self, from: f64, to: f64, text: CaptionText, vtt: bool) -> String {
        let mut o = String::from(if vtt { "WEBVTT\n\n" } else { "" });
        let mut n = 0;
        for c in self.lock().cues.iter() {
            if c.end <= from || (to > 0.0 && c.start >= to) {
                continue;
            }
            let a = c.start.max(from) - from;
            let b = if to > 0.0 { c.end.min(to) } else { c.end } - from;
            if !vtt {
                n += 1;
                o += &format!("{n}\n");
            }
            o += &format!(
                "{} --> {}\n{}\n\n",
                cue_timestamp(a, vtt),
                cue_timestamp(b.max(a + 0.2), vtt),
                text.line(c)
            );
        }
        o
    }

    /// SubRip. `from` and `to` are clock seconds (`to` 0 or less: to the
    /// end); the times start again at `from`.
    pub fn srt(&self, from: f64, to: f64, text: CaptionText) -> String {
        self.export(from, to, text, false)
    }

    /// WebVTT; see [`CaptionTrack::srt`].
    pub fn vtt(&self, from: f64, to: f64, text: CaptionText) -> String {
        self.export(from, to, text, true)
    }
}
