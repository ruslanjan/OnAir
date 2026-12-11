// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The ageing of the conversations, the user choices of the conversation book (favourites, muted
//! frequencies, call sign clues) and the list with filters and sorting
//! (port of `book.cpp`).

use super::book::{Acc, median_f32};
use super::{
    BookEvent, Conversation, ConversationBook, Detection, EventType, Side, find_amateur_callsigns,
};

/// The filter of the list.
#[derive(Debug, Clone, Default, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct Filter {
    pub band: String,
    pub min_snr_db: Option<f64>,
    pub active_only: bool,
    pub hide_short_sec: f64,
    pub hide_ended: bool,
    pub favorites_only: bool,
    pub show_muted: bool,
    pub side: Side,
    pub service: String,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum SortBy {
    #[default]
    Activity,
    Strength,
    Start,
    Frequency,
}

impl ConversationBook {
    fn near(list: &[f64], hz: f64, tol: f64) -> bool {
        list.iter().any(|f| (f - hz).abs() <= tol)
    }

    pub fn is_ignored_hz(&self, hz: f64) -> bool {
        Self::near(&self.ignore, hz, self.o.freq_tol_hz)
    }

    pub fn is_favorite_hz(&self, hz: f64) -> bool {
        Self::near(&self.fav, hz, self.o.freq_tol_hz)
    }

    fn set_hz(list: &mut Vec<f64>, hz: f64, tol: f64, on: bool) {
        list.retain(|f| (f - hz).abs() > tol);
        if on && list.len() < 1000 {
            list.push(hz);
        }
    }

    pub fn ignore_hz(&mut self, hz: f64, on: bool) {
        Self::set_hz(&mut self.ignore, hz, self.o.freq_tol_hz, on);
    }

    pub fn favorite_hz(&mut self, hz: f64, on: bool) {
        Self::set_hz(&mut self.fav, hz, self.o.freq_tol_hz, on);
    }

    pub fn favorites(&self) -> &[f64] {
        &self.fav
    }

    pub fn ignored(&self) -> &[f64] {
        &self.ignore
    }

    pub fn set_favorite(&mut self, id: u32, on: bool) {
        if let Some(c) = self.conv.iter_mut().find(|c| c.id == id) {
            c.favorite = on;
            let hz = c.dial_hz;
            self.favorite_hz(hz, on);
        }
    }

    /// Mute this frequency: activity within the tolerance is ignored.
    pub fn set_muted(&mut self, id: u32, on: bool) {
        if let Some(c) = self.conv.iter_mut().find(|c| c.id == id) {
            c.muted = on;
            let hz = c.dial_hz;
            self.ignore_hz(hz, on);
        }
    }

    pub fn set_recording(&mut self, id: u32, on: bool) {
        if let Some(c) = self.conv.iter_mut().find(|c| c.id == id) {
            c.recording = on;
        }
    }

    /// Text from a transcription: the call signs in it are added.
    pub fn add_clue(&mut self, id: u32, text: &str) {
        if let Some(c) = self.conv.iter_mut().find(|c| c.id == id) {
            for k in find_amateur_callsigns(text) {
                if !c.clues.contains(&k) && c.clues.len() < 32 {
                    c.clues.push(k);
                }
            }
        }
    }

    /// The conversations that pass the filter, sorted.
    pub fn list(&self, f: &Filter, s: SortBy) -> Vec<Conversation> {
        let mut r: Vec<Conversation> = self
            .conv
            .iter()
            .filter(|c| {
                c.overs > 0
                    && (!c.muted || f.show_muted)
                    && (f.band.is_empty() || c.band == f.band)
                    && f.min_snr_db.is_none_or(|m| c.snr_db >= m)
                    && (!f.active_only || (c.active && !c.ended))
                    && (!f.hide_ended || !c.ended)
                    && (f.hide_short_sec <= 0.0 || c.talk_sec >= f.hide_short_sec)
                    && (!f.favorites_only || c.favorite)
                    && (f.side == Side::Unknown || c.side == f.side)
                    && (f.service.is_empty() || c.service == f.service)
            })
            .cloned()
            .collect();
        let act = |c: &Conversation| c.active && !c.ended;
        r.sort_by(|a, b| match s {
            SortBy::Strength => act(b).cmp(&act(a)).then(b.snr_db.total_cmp(&a.snr_db)),
            SortBy::Start => b.start_t.total_cmp(&a.start_t),
            SortBy::Frequency => a.dial_hz.total_cmp(&b.dial_hz),
            SortBy::Activity => act(b)
                .cmp(&act(a))
                .then_with(|| {
                    if act(a) && act(b) {
                        b.favorite.cmp(&a.favorite)
                    } else {
                        std::cmp::Ordering::Equal
                    }
                })
                .then(b.last_voice_t.total_cmp(&a.last_voice_t)),
        });
        r
    }

    /// The best conversation to listen to: active first, favourites,
    /// strength. `exclude` are skipped.
    pub fn best_active(&self, exclude: &[u32]) -> Option<u32> {
        self.conv
            .iter()
            .filter(|c| !c.ended && !c.muted && c.active && !exclude.contains(&c.id))
            .map(|c| {
                let sc = 100.0
                    + if c.favorite { 40.0 } else { 0.0 }
                    + c.snr_db.min(60.0)
                    + f64::from(c.overs.min(10))
                    + if c.last_voice_t > 0.0 {
                        0.001 * c.last_voice_t
                    } else {
                        0.0
                    };
                (c.id, sc)
            })
            .max_by(|a, b| a.1.total_cmp(&b.1))
            .map(|x| x.0)
    }

    /// Age the conversations (about once a second).
    pub fn tick(&mut self, now: f64) -> Vec<BookEvent> {
        let mut ev = Vec::new();
        for ci in 0..self.conv.len() {
            if self.conv[ci].ended {
                continue;
            }
            let id = self.conv[ci].id;
            self.conv[ci].active = now - self.conv[ci].last_voice_t <= self.o.active_sec;
            let lv = self.last_voice.get(&id).copied().unwrap_or(0.0);
            if self.acc.contains_key(&id) && now - lv >= self.o.over_gap_sec {
                self.close_over(ci, lv);
            }
            if now - self.conv[ci].last_voice_t > self.o.conversation_gap_sec {
                let t = self.conv[ci].last_voice_t;
                self.conv[ci].ended = true;
                self.conv[ci].active = false;
                self.close_over(ci, t);
                let c = &self.conv[ci];
                if c.announced {
                    ev.push(BookEvent {
                        kind: EventType::Ended,
                        time: now,
                        id,
                        snapshot: c.clone(),
                    });
                }
            }
            // the strength trend: least squares over the last 2 minutes
            let c = &mut self.conv[ci];
            let t1 = c.snr_hist.back().map_or(0.0, |b| b.0);
            let (mut sx, mut sy, mut sxx, mut sxy, mut n) = (0.0, 0.0, 0.0, 0.0, 0.0);
            for &(t, s) in c.snr_hist.iter().filter(|p| t1 - p.0 <= 120.0) {
                let (x, y) = (t - t1, f64::from(s));
                sx += x;
                sy += y;
                sxx += x * x;
                sxy += x * y;
                n += 1.0;
            }
            let den = n * sxx - sx * sx;
            c.snr_trend_db_per_min = if n >= 3.0 && den > 1e-6 {
                60.0 * (n * sxy - sx * sy) / den
            } else {
                0.0
            };
        }
        let keep = self.o.keep_ended_sec;
        self.conv
            .retain(|c| !(c.ended && now - c.last_voice_t > keep));
        ev
    }

    /// Another voice without a pause: the pitch changed for three windows.
    pub(super) fn maybe_split(&mut self, ci: usize, d: &Detection, dur: f64, v0: f64, now: f64) {
        let id = self.conv[ci].id;
        let Some(a) = self.acc.get(&id) else { return };
        let k = a.pitches.len();
        let split_t = self.split_t.get(&id).copied().unwrap_or(f64::NEG_INFINITY);
        if !(d.pitch_hz > 0.0
            && k >= 7
            && a.counted
            && a.pitches[k - 1] > 0.0
            && a.pitches[k - 2] > 0.0
            && now - split_t > 3.0)
        {
            return;
        }
        let prior: Vec<f32> = a.pitches[..k - 2]
            .iter()
            .copied()
            .filter(|&v| v != 0.0)
            .collect();
        if prior.len() < 4 {
            return;
        }
        let med = median_f32(prior);
        let p3 = [a.pitches[k - 2], a.pitches[k - 1], d.pitch_hz];
        let up = p3.iter().filter(|&&p| (p / med).ln() > 0.22).count();
        let down = p3.iter().filter(|&&p| (p / med).ln() < -0.22).count();
        if up == 3 || down == 3 {
            let ts = v0 - 2.0 * dur;
            self.close_over(ci, ts);
            self.acc.insert(
                id,
                Acc {
                    t0: ts,
                    pitches: p3[..2].to_vec(),
                    ..Default::default()
                },
            );
            self.split_t.insert(id, now);
        }
    }
}
