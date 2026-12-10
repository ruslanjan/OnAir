// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Conversations (port of the book of `book.cpp`): the state machine that
//! turns detections into conversations (overs, speakers, nets, ended or
//! active) and the list with filters and sorting.

use super::{Detection, Side, band_info};
use std::collections::{BTreeMap, VecDeque};

/// The kind of a conversation.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Kind {
    #[default]
    Single,
    Qso,
    RagChew,
    Net,
}

impl Kind {
    pub fn name(self) -> &'static str {
        match self {
            Kind::Single => "single call",
            Kind::Qso => "QSO",
            Kind::RagChew => "rag chew",
            Kind::Net => "net",
        }
    }
}

/// One over (continuous voice of one speaker).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Over {
    pub t0: f64,
    pub t1: f64,
    pub speaker: usize,
}

/// One conversation or net.
#[derive(Debug, Clone, Default)]
pub struct Conversation {
    pub id: u32,
    pub dial_hz: f64,
    pub first_dial_hz: f64,
    pub side: Side,
    pub band: &'static str,
    pub service: &'static str,
    pub start_t: f64,
    pub last_voice_t: f64,
    pub last_seen_t: f64,
    pub active: bool,
    pub ended: bool,
    pub overs: u32,
    pub talk_sec: f64,
    pub over_list: Vec<Over>,
    pub speakers: usize,
    pub kind: Kind,
    pub snr_db: f64,
    pub snr_max_db: f64,
    pub snr_trend_db_per_min: f64,
    pub bw_hz: f64,
    pub speech: f32,
    pub favorite: bool,
    pub muted: bool,
    pub recording: bool,
    pub announced: bool,
    pub clues: Vec<String>,
    pub snr_hist: VecDeque<(f64, f32)>,
    pub segments: Vec<(f64, f64)>,
    pub track_ids: Vec<u32>,
}

impl Conversation {
    /// "7.1430 MHz LSB".
    pub fn label(&self) -> String {
        format!("{:.4} MHz {}", self.dial_hz / 1e6, self.side.name())
    }

    fn classify(&mut self) {
        let mean_over = if self.overs > 0 {
            self.talk_sec / f64::from(self.overs)
        } else {
            0.0
        };
        self.kind = if self.overs < 2 {
            Kind::Single
        } else if self.speakers >= 3 && self.overs >= 6 && mean_over < 10.0 {
            Kind::Net
        } else if mean_over >= 20.0 || self.last_voice_t - self.start_t >= 600.0 {
            Kind::RagChew
        } else {
            Kind::Qso
        };
    }
}

/// The settings of the book.
#[derive(Debug, Clone, Copy)]
pub struct BookOptions {
    /// Silence longer than this ends a conversation.
    pub conversation_gap_sec: f64,
    /// Silence shorter than this is a pause inside an over.
    pub over_gap_sec: f64,
    pub active_sec: f64,
    pub freq_tol_hz: f64,
    pub min_over_sec: f64,
    pub max_conversations: usize,
    pub keep_ended_sec: f64,
}

impl Default for BookOptions {
    fn default() -> Self {
        BookOptions {
            conversation_gap_sec: 30.0,
            over_gap_sec: 2.0,
            active_sec: 4.0,
            freq_tol_hz: 100.0,
            min_over_sec: 0.8,
            max_conversations: 500,
            keep_ended_sec: 24.0 * 3600.0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EventType {
    New,
    Ended,
}

/// A new or ended conversation.
#[derive(Debug, Clone)]
pub struct BookEvent {
    pub kind: EventType,
    pub time: f64,
    pub id: u32,
    pub snapshot: Conversation,
}

#[derive(Clone, Copy)]
struct Speaker {
    pitch: f32,
    off: f64,
}

#[derive(Default)]
pub(super) struct Acc {
    pub(super) t0: f64,
    pub(super) pitches: Vec<f32>,
    pub(super) offs: Vec<f64>,
    pub(super) counted: bool,
}

/// The conversations.
#[derive(Default)]
pub struct ConversationBook {
    pub o: BookOptions,
    pub(super) conv: Vec<Conversation>,
    next_id: u32,
    spk: BTreeMap<u32, Vec<Speaker>>,
    pub(super) acc: BTreeMap<u32, Acc>,
    pub(super) last_voice: BTreeMap<u32, f64>,
    pub(super) split_t: BTreeMap<u32, f64>,
    pub(super) ignore: Vec<f64>,
    pub(super) fav: Vec<f64>,
}

pub(super) fn median_f32(mut v: Vec<f32>) -> f32 {
    if v.is_empty() {
        return 0.0;
    }
    v.sort_by(f32::total_cmp);
    v[v.len() / 2]
}

impl ConversationBook {
    pub fn new(o: BookOptions) -> Self {
        ConversationBook {
            o,
            next_id: 1,
            ..Default::default()
        }
    }

    pub fn len(&self) -> usize {
        self.conv.len()
    }

    pub fn is_empty(&self) -> bool {
        self.conv.is_empty()
    }

    pub fn clear(&mut self) {
        self.conv.clear();
        self.spk.clear();
        self.acc.clear();
        self.last_voice.clear();
    }

    pub fn find(&self, id: u32) -> Option<&Conversation> {
        self.conv.iter().find(|c| c.id == id)
    }

    pub fn conv_for_track(&self, track: u32) -> Option<u32> {
        self.conv
            .iter()
            .find(|c| !c.ended && c.track_ids.contains(&track))
            .map(|c| c.id)
    }

    fn count_over(&mut self, ci: usize, t_end: f64) {
        let id = self.conv[ci].id;
        let Some(a) = self.acc.get_mut(&id) else {
            return;
        };
        a.counted = true;
        let pv: Vec<f32> = a.pitches.iter().copied().filter(|&v| v > 0.0).collect();
        let n_voiced = pv.len();
        let p = median_f32(pv);
        let mut ov = a.offs.clone();
        ov.sort_by(f64::total_cmp);
        let off = ov.get(ov.len() / 2).copied().unwrap_or(0.0);
        let t0 = a.t0;
        let sp = self.spk.entry(id).or_default();
        let ln = |a: f32, b: f32| {
            if a > 0.0 && b > 0.0 {
                f64::from((a / b).ln().abs())
            } else {
                0.0
            }
        };
        let mut who = sp.iter().position(|s| {
            let (dp, dof) = (ln(p, s.pitch), (off - s.off).abs());
            !(dp > 0.25 || (dp > 0.15 && dof > 60.0) || dof > 110.0)
        });
        if who.is_none() && !sp.is_empty() && n_voiced < 3 {
            // too short to tell: the speaker with the nearest pitch
            who = (0..sp.len()).min_by(|&a, &b| {
                let d = |i: usize| {
                    if p > 0.0 && sp[i].pitch > 0.0 {
                        ln(p, sp[i].pitch)
                    } else {
                        1.0
                    }
                };
                d(a).total_cmp(&d(b))
            });
        } else if let Some(w) = who {
            let s = &mut sp[w];
            if p > 0.0 {
                s.pitch = if s.pitch > 0.0 {
                    0.7 * s.pitch + 0.3 * p
                } else {
                    p
                };
            }
            s.off = 0.7 * s.off + 0.3 * off;
        } else if sp.len() < 32 {
            sp.push(Speaker { pitch: p, off });
            who = Some(sp.len() - 1);
        }
        let speakers = sp.len();
        let c = &mut self.conv[ci];
        c.speakers = speakers;
        c.overs += 1;
        c.over_list.push(Over {
            t0,
            t1: t_end,
            speaker: who.unwrap_or(0),
        });
        if c.over_list.len() > 400 {
            c.over_list.remove(0);
        }
        c.classify();
    }

    pub(super) fn close_over(&mut self, ci: usize, t1: f64) {
        let id = self.conv[ci].id;
        let Some(a) = self.acc.get(&id) else { return };
        if !a.counted && t1 - a.t0 >= self.o.min_over_sec {
            self.count_over(ci, t1);
        }
        if self.acc.get(&id).is_some_and(|a| a.counted)
            && let Some(o) = self.conv[ci].over_list.last_mut()
        {
            o.t1 = t1;
        }
        self.acc.remove(&id);
        self.conv[ci].classify();
    }

    /// The detections of one scanner call; `now` is the same clock.
    pub fn update(&mut self, now: f64, dets: &[Detection]) -> Vec<BookEvent> {
        let mut ev = Vec::new();
        let tol = self.o.freq_tol_hz;
        for d in dets
            .iter()
            .filter(|d| d.confirmed && d.dial_hz.is_finite() && d.time.is_finite())
        {
            if self.is_ignored_hz(d.dial_hz) {
                for c in self
                    .conv
                    .iter_mut()
                    .filter(|c| !c.ended && (c.dial_hz - d.dial_hz).abs() <= tol)
                {
                    c.last_seen_t = now;
                }
                continue;
            }
            let by_track = self
                .conv
                .iter()
                .enumerate()
                .filter(|(_, c)| !c.ended && c.track_ids.contains(&d.track_id))
                .min_by(|a, b| {
                    (a.1.dial_hz - d.dial_hz)
                        .abs()
                        .total_cmp(&(b.1.dial_hz - d.dial_hz).abs())
                })
                .map(|(i, _)| i);
            if let Some(i) = by_track
                && (self.conv[i].dial_hz - d.dial_hz).abs() > tol
            {
                self.conv[i].dial_hz = d.dial_hz;
            }
            let mut ci = by_track.or_else(|| {
                self.conv
                    .iter()
                    .enumerate()
                    .filter(|(_, c)| !c.ended && (c.dial_hz - d.dial_hz).abs() <= tol)
                    .min_by(|a, b| {
                        (a.1.dial_hz - d.dial_hz)
                            .abs()
                            .total_cmp(&(b.1.dial_hz - d.dial_hz).abs())
                    })
                    .map(|(i, _)| i)
            });
            let dur = if !d.audio.is_empty() && d.audio_rate > 0.0 {
                d.audio.len() as f64 / d.audio_rate
            } else {
                0.5
            };
            if ci.is_none() {
                if !d.voice_now {
                    continue;
                }
                let bi = band_info(d.dial_hz);
                let id = self.next_id;
                self.next_id = self.next_id.wrapping_add(1).max(1);
                self.conv.push(Conversation {
                    id,
                    dial_hz: d.dial_hz,
                    first_dial_hz: d.dial_hz,
                    side: d.side,
                    band: bi.band,
                    service: bi.service,
                    start_t: (if d.since_t > 0.0 { d.since_t } else { d.time }).min(d.time - dur),
                    last_voice_t: d.time,
                    last_seen_t: d.time,
                    snr_db: f64::from(d.snr_db),
                    snr_max_db: f64::from(d.snr_db),
                    favorite: self.is_favorite_hz(d.dial_hz),
                    ..Default::default()
                });
                if self.conv.len() > self.o.max_conversations
                    && let Some(old) = self.conv.iter().position(|x| x.ended)
                {
                    let oid = self.conv[old].id;
                    self.spk.remove(&oid);
                    self.conv.remove(old);
                }
                ci = Some(self.conv.len() - 1);
            }
            let ci = ci.expect("set above");
            self.update_one(ci, d, dur, now, &mut ev);
        }
        ev.extend(self.tick(now));
        ev
    }

    fn update_one(
        &mut self,
        ci: usize,
        d: &Detection,
        dur: f64,
        now: f64,
        ev: &mut Vec<BookEvent>,
    ) {
        let c = &mut self.conv[ci];
        let id = c.id;
        c.last_seen_t = d.time;
        if !c.track_ids.contains(&d.track_id) {
            c.track_ids.push(d.track_id);
            if c.track_ids.len() > 8 {
                c.track_ids.remove(0);
            }
        }
        let off_now = d.dial_hz - c.dial_hz;
        if d.side != Side::Unknown {
            c.side = d.side;
        }
        c.bw_hz = d.bw_hz;
        c.speech = d.speech;
        if d.voice_now {
            let s = f64::from(d.snr_db);
            c.snr_db = if c.snr_db == 0.0 {
                s
            } else {
                0.8 * c.snr_db + 0.2 * s
            };
            c.snr_max_db = c.snr_max_db.max(s);
            if c.snr_hist.back().is_none_or(|b| d.time - b.0 >= 5.0) {
                c.snr_hist.push_back((d.time, d.snr_db));
                while c.snr_hist.front().is_some_and(|f| d.time - f.0 > 600.0) {
                    c.snr_hist.pop_front();
                }
            }
            c.talk_sec += dur;
            let v0 = d.time - dur;
            match c.segments.last_mut() {
                Some(l) if v0 - l.1 < 3.0 => l.1 = d.time,
                _ => c.segments.push((v0, d.time)),
            }
            if c.segments.len() > 1000 {
                c.segments.drain(..100);
            }
            let last_voice = self
                .last_voice
                .get(&id)
                .copied()
                .unwrap_or(f64::NEG_INFINITY);
            let new_over =
                !self.acc.contains_key(&id) || d.time - last_voice >= self.o.over_gap_sec;
            if new_over {
                if self.acc.contains_key(&id) {
                    self.close_over(ci, last_voice);
                }
                self.acc.insert(
                    id,
                    Acc {
                        t0: v0,
                        ..Default::default()
                    },
                );
            } else {
                self.maybe_split(ci, d, dur, v0, now);
            }
            let a = self.acc.get_mut(&id).expect("over in progress");
            a.pitches.push(d.pitch_hz);
            a.offs.push(off_now);
            self.last_voice.insert(id, d.time);
            self.conv[ci].last_voice_t = d.time;
            let voiced_n = a.pitches.iter().filter(|&&v| v > 0.0).count();
            if !a.counted
                && d.time - a.t0 >= self.o.min_over_sec
                && (voiced_n >= 3 || d.time - a.t0 >= 2.5)
            {
                self.count_over(ci, d.time);
            } else if a.counted
                && let Some(o) = self.conv[ci].over_list.last_mut()
            {
                o.t1 = d.time;
            }
        }
        let c = &mut self.conv[ci];
        if !c.announced && c.overs >= 1 {
            c.announced = true;
            ev.push(BookEvent {
                kind: EventType::New,
                time: now,
                id,
                snapshot: c.clone(),
            });
        }
        // the frequency follows the signal while it drifts
        c.dial_hz = 0.9 * c.dial_hz + 0.1 * d.dial_hz;
    }
}
