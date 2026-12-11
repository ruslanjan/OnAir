// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DTMF keypad (port of `core/src/tx/tx_dtmf.cpp`): the keys 0-9, *, #, A-D as the dual tones of ITU-T Q.23
//! (rows 697 / 770 / 852 / 941 Hz, columns 1209 / 1336 / 1477 / 1633 Hz). For repeater and node control.
//! The panel pushes keys into a [`DtmfQueue`]; the voice payload takes them one at a time and mutes its audio
//! while a key and its gap play.

use std::collections::VecDeque;
use std::f64::consts::PI;
use std::sync::Mutex;

pub const ROWS: [f64; 4] = [697.0, 770.0, 852.0, 941.0];
pub const COLS: [f64; 4] = [1209.0, 1336.0, 1477.0, 1633.0];
pub const KEYS: [char; 16] = [
    '1', '2', '3', 'A', '4', '5', '6', 'B', '7', '8', '9', 'C', '*', '0', '#', 'D',
];

/// The most keys that wait at a time.
pub const MAX_PENDING: usize = 256;

/// The timing and level of the keys.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DtmfTiming {
    /// Tone of each key, ms (10 ..= 2000).
    pub tone_ms: f64,
    /// Silence after each key, ms (10 ..= 2000).
    pub gap_ms: f64,
    /// Each of the two tones, percent of full audio (1 ..= 50).
    pub level_pct: f64,
    /// The column tone this many dB above the row tone (-6 ..= 6).
    pub twist_db: f64,
}

impl Default for DtmfTiming {
    fn default() -> Self {
        DtmfTiming {
            tone_ms: 100.0,
            gap_ms: 100.0,
            level_pct: 35.0,
            twist_db: 0.0,
        }
    }
}

impl DtmfTiming {
    /// The values kept in their ranges (NaN gives the default).
    pub fn clamped(self) -> DtmfTiming {
        let d = DtmfTiming::default();
        let c =
            |v: f64, lo: f64, hi: f64, def: f64| if v.is_finite() { v.clamp(lo, hi) } else { def };
        DtmfTiming {
            tone_ms: c(self.tone_ms, 10.0, 2000.0, d.tone_ms),
            gap_ms: c(self.gap_ms, 10.0, 2000.0, d.gap_ms),
            level_pct: c(self.level_pct, 1.0, 50.0, d.level_pct),
            twist_db: c(self.twist_db, -6.0, 6.0, d.twist_db),
        }
    }
}

/// The row and column frequency of a key (lower-case a-d are accepted).
pub fn freqs(c: char) -> Option<(f64, f64)> {
    let u = c.to_ascii_uppercase();
    KEYS.iter()
        .position(|&k| k == u)
        .map(|i| (ROWS[i / 4], COLS[i % 4]))
}

/// The DTMF keys of `keys`, upper case; everything else is dropped.
pub fn clean(keys: &str) -> String {
    keys.chars()
        .filter(|&c| freqs(c).is_some())
        .map(|c| c.to_ascii_uppercase())
        .collect()
}

/// The keys waiting to be sent. Thread safe: the panel pushes, the transmitter pops.
#[derive(Debug, Default)]
pub struct DtmfQueue {
    inner: Mutex<QueueInner>,
}

#[derive(Debug, Default)]
struct QueueInner {
    q: VecDeque<char>,
    timing: DtmfTiming,
    sent: String,
}

impl DtmfQueue {
    pub fn new() -> DtmfQueue {
        DtmfQueue::default()
    }

    fn lock(&self) -> std::sync::MutexGuard<'_, QueueInner> {
        self.inner.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// Adds the valid keys of `keys`; returns how many were added (at most [`MAX_PENDING`] wait).
    pub fn push(&self, keys: &str) -> usize {
        let k = clean(keys);
        let mut g = self.lock();
        let mut n = 0;
        for c in k.chars() {
            if g.q.len() >= MAX_PENDING {
                break;
            }
            g.q.push_back(c);
            n += 1;
        }
        n
    }

    pub fn clear(&self) {
        let mut g = self.lock();
        g.q.clear();
        g.sent.clear();
    }

    pub fn pending(&self) -> usize {
        self.lock().q.len()
    }

    pub fn set_timing(&self, t: DtmfTiming) {
        self.lock().timing = t.clamped();
    }

    pub fn timing(&self) -> DtmfTiming {
        self.lock().timing
    }

    /// The next key, with the timing in force when it was taken.
    pub fn pop(&self) -> Option<(char, DtmfTiming)> {
        let mut g = self.lock();
        let k = g.q.pop_front()?;
        if g.sent.len() < 512 {
            g.sent.push(k);
        }
        Some((k, g.timing))
    }

    /// The keys sent so far (cleared by [`DtmfQueue::clear`]).
    pub fn sent(&self) -> String {
        self.lock().sent.clone()
    }
}

/// Makes the tones, one audio sample at a time, from a queue.
#[derive(Debug, Clone)]
pub struct DtmfSequencer {
    fs: f64,
    left: i64,
    tone_left: i64,
    ramp: i64,
    pos: i64,
    w1: f64,
    w2: f64,
    a1: f64,
    a2: f64,
    p1: f64,
    p2: f64,
}

impl DtmfSequencer {
    pub fn new(fs: f64) -> DtmfSequencer {
        DtmfSequencer {
            fs: if fs.is_finite() && fs > 0.0 {
                fs
            } else {
                48_000.0
            },
            left: 0,
            tone_left: 0,
            ramp: 1,
            pos: 0,
            w1: 0.0,
            w2: 0.0,
            a1: 0.0,
            a2: 0.0,
            p1: 0.0,
            p2: 0.0,
        }
    }

    /// True while a key or its gap plays.
    pub fn active(&self) -> bool {
        self.left > 0
    }

    fn start(&mut self, key: char, t: DtmfTiming) {
        let Some((r, c)) = freqs(key) else { return };
        let t = t.clamped();
        self.tone_left = ((t.tone_ms * 1e-3 * self.fs).round() as i64).max(1);
        self.left = self.tone_left + ((t.gap_ms * 1e-3 * self.fs).round() as i64).max(1);
        // 2 ms raised-cosine edges: no clicks, no splatter
        self.ramp = (self.tone_left / 4)
            .min((2e-3 * self.fs).round() as i64)
            .max(1);
        self.pos = 0;
        self.w1 = 2.0 * PI * r / self.fs;
        self.w2 = 2.0 * PI * c / self.fs;
        let tw = 10f64.powf(t.twist_db / 20.0);
        let lv = t.level_pct / 100.0;
        // the pair keeps the set level in total power: a1^2 + a2^2 = 2 lv^2
        self.a1 = lv * (2.0 / (1.0 + tw * tw)).sqrt();
        self.a2 = self.a1 * tw;
        self.p1 = 0.0;
        self.p2 = 0.0;
    }

    /// The next sample; takes a new key from `q` when idle. 0 when nothing plays.
    pub fn next(&mut self, q: Option<&DtmfQueue>) -> f32 {
        if self.left <= 0 {
            match q.and_then(|q| q.pop()) {
                Some((k, t)) => self.start(k, t),
                None => return 0.0,
            }
            if self.left <= 0 {
                return 0.0;
            }
        }
        let mut y = 0.0;
        if self.tone_left > 0 {
            let env = if self.pos < self.ramp {
                0.5 - 0.5 * (PI * (self.pos as f64 + 0.5) / self.ramp as f64).cos()
            } else if self.tone_left <= self.ramp {
                0.5 - 0.5 * (PI * (self.tone_left as f64 - 0.5) / self.ramp as f64).cos()
            } else {
                1.0
            };
            y = env * (self.a1 * self.p1.sin() + self.a2 * self.p2.sin());
            self.p1 = (self.p1 + self.w1) % (2.0 * PI);
            self.p2 = (self.p2 + self.w2) % (2.0 * PI);
            self.tone_left -= 1;
            self.pos += 1;
        }
        self.left -= 1;
        y as f32
    }
}

/// The audio of a key string at rate `fs` (tones and gaps).
pub fn audio(keys: &str, fs: f64, t: DtmfTiming) -> Vec<f32> {
    let q = DtmfQueue::new();
    q.set_timing(t);
    q.push(keys);
    let mut s = DtmfSequencer::new(fs);
    let mut a = Vec::new();
    loop {
        a.push(s.next(Some(&q)));
        if !s.active() && q.pending() == 0 {
            break;
        }
    }
    a
}

#[cfg(test)]
mod tests {
    use super::*;
    use rusty_air_sdr_dsp::goertzel::tone_amplitude;

    #[test]
    fn keys_and_tones() {
        assert_eq!(freqs('5'), Some((770.0, 1336.0)));
        assert_eq!(freqs('d'), Some((941.0, 1633.0)));
        assert_eq!(freqs('x'), None);
        assert_eq!(clean("12a*#x 9"), "12A*#9");
        let a = audio("5", 48_000.0, DtmfTiming::default());
        assert_eq!(a.len(), 9600);
        let tone = &a[200..4600];
        let lo = tone_amplitude(tone, 48_000.0, 770.0);
        let hi = tone_amplitude(tone, 48_000.0, 1336.0);
        let other = tone_amplitude(tone, 48_000.0, 697.0);
        assert!(
            (lo - 0.35).abs() < 0.03 && (hi - 0.35).abs() < 0.03,
            "{lo} {hi}"
        );
        assert!(other < 0.05, "{other}");
        assert!(a[4900..].iter().all(|&v| v == 0.0));
    }

    #[test]
    fn queue_bounds() {
        let q = DtmfQueue::new();
        assert_eq!(q.push(&"1".repeat(400)), MAX_PENDING);
        assert_eq!(q.pending(), MAX_PENDING);
        assert_eq!(q.pop().map(|p| p.0), Some('1'));
        assert_eq!(q.sent(), "1");
        q.clear();
        assert_eq!(q.pending(), 0);
        q.set_timing(DtmfTiming {
            tone_ms: f64::NAN,
            gap_ms: 1e9,
            level_pct: -5.0,
            twist_db: 99.0,
        });
        let t = q.timing();
        assert_eq!(
            (t.tone_ms, t.gap_ms, t.level_pct, t.twist_db),
            (100.0, 2000.0, 1.0, 6.0)
        );
    }
}
