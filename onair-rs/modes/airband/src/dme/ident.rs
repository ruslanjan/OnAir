// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DME, distance measuring equipment on 962-1213 MHz (port of `core/src/dme/dme_iq.cpp`, `dme_rx.cpp`, `tacan.cpp` and the
// signal of `tests/dme/test_dme*.cpp`): Gaussian pulses of 3.5 us, in pairs 12 us apart (X), 30 us (Y reply) or 36 us
// (Y interrogation). The beacon replies at random about 2700 pairs per second; for the Morse ident (every 30 s or so) it
// sends a regular train of 1350 pairs per second, keyed as dots and dashes.
//
// The IQ is summed to about 1.2 MHz, matched-filtered (Gaussian, sigma 1.5 us) and squared. A pair candidate at sample i
// on channel c has the statistic (p[i] + p[i + spacing_c]) / noise; candidates are merged over 15 us and the best one is
// kept. A pair needs both pulses (the weaker at least 0.12 of the stronger) and the statistic over the pair threshold.
// The ident is found by folding every candidate at the 1350 pairs/s period over the last 20 ms: a phase bin that fills up
// is key-down. TACAN: the pulse amplitudes of the filtered envelope give the bearing from the 15 and 135 Hz modulation
// between the reference bursts (least squares, as the C++).

use super::*;

impl DmeRx {
    pub(super) fn emit(&mut self) {
        let Some((idx, z, a, b, ch)) = self.pend.take() else {
            return;
        };
        let s = |k: i64| {
            self.pw[(k as usize) & (RING - 1)] as f64
                + self.pw[((k + self.sp[ch]) as usize) & (RING - 1)] as f64
        };
        let (sm, s0, sp) = (s(idx - 1), s(idx), s(idx + 1));
        let den = sm - 2.0 * s0 + sp;
        let frac = if den < 0.0 {
            (0.5 * (sm - sp) / den).clamp(-0.5, 0.5)
        } else {
            0.0
        };
        let t = (idx as f64 + frac) / self.fo;
        let mut ph = t * IDENT_PPS;
        ph -= ph.floor();
        let bin = ((ph * BINS as f64) as usize).min(BINS - 1);
        self.bins[bin] += 1;
        self.folded.push_back((t, bin));
        if self.folded.len() > 20_000
            && let Some((_, b0)) = self.folded.pop_front()
        {
            self.bins[b0] -= 1;
        }
        let (lo, hi) = (a.min(b), a.max(b));
        if z < 18.0 || lo < 1.0 || lo < 0.12 * hi {
            return;
        }
        self.pairs[ch] += 1;
        self.recent.push_back((t, ch as u8));
        if self.recent.len() > 20_000 {
            self.recent.pop_front();
        }
    }

    pub(super) fn tick(&mut self) {
        let now = self.time();
        while let Some(&(t, b)) = self.folded.front() {
            if t >= now - FOLD_SEC {
                break;
            }
            self.bins[b] -= 1;
            self.folded.pop_front();
        }
        let mut c = 0;
        for k in 0..BINS {
            c = c.max(self.bins[(k + BINS - 1) % BINS] + self.bins[k] + self.bins[(k + 1) % BINS]);
        }
        let th = 10.0 + 3.0 * self.folded.len() as f64 / BINS as f64;
        if !self.keyed && c as f64 >= th {
            self.keyed = true;
            self.on_sec = now;
        } else if self.keyed && (c as f64) < 0.6 * th {
            self.keyed = false;
            self.element(now - self.on_sec);
        }
        if !self.keyed {
            let off = now - self.off_sec;
            if !self.code.is_empty() && off > 2.0 * self.dot {
                self.letter();
            }
            if !self.word.is_empty() && off > 5.0 * self.dot {
                self.end_word();
            }
        }
        while let Some(&(t, _)) = self.recent.front() {
            if t >= now - 1.0 {
                break;
            }
            self.recent.pop_front();
        }
        let nx = self.recent.iter().filter(|r| r.1 == 0).count();
        let ny = self.recent.len() - nx;
        self.pair_rate = self.recent.len() as f64 / now.clamp(0.05, 1.0);
        self.channel = if self.recent.len() < 5 {
            None
        } else {
            Some(ny > nx)
        };
    }

    pub(super) fn element(&mut self, dur: f64) {
        if dur < 0.04 {
            return;
        }
        if dur > 8.0 * self.dot {
            // a steady key-down is not Morse
            self.code.clear();
            self.off_sec = self.on_sec + dur;
            return;
        }
        if !self.code.is_empty() && self.on_sec - self.off_sec > 2.0 * self.dot {
            self.letter();
        }
        if dur < 2.0 * self.dot {
            self.code.push('.');
            self.dot = 0.75 * self.dot + 0.25 * dur;
        } else {
            self.code.push('-');
            self.dot = 0.75 * self.dot + 0.25 * dur / 3.0;
        }
        self.dot = self.dot.clamp(0.07, 0.22);
        self.off_sec = self.on_sec + dur;
        if self.code.len() > 8 {
            self.code.clear();
        }
    }

    pub(super) fn letter(&mut self) {
        let c = morse_letter(&self.code);
        self.code.clear();
        if self.word.len() < 12 {
            self.word.push(c);
        }
    }

    pub(super) fn end_word(&mut self) {
        let w = std::mem::take(&mut self.word);
        if w.contains('?') || w.len() > 5 {
            return;
        }
        if self.words.len() >= 16 {
            self.words.remove(0);
        }
        self.words.push(w.clone());
        self.ident = w.clone();
        let mut d = Decode::new(ID, format!("DME ident {w} ({})", self.chan_text()))
            .field("ident", &w)
            .field("pair_rate_pps", format!("{:.0}", self.pair_rate));
        if let Some((n, y)) = channel_from_reply_mhz(self.dial / 1e6) {
            d = d.field("channel", format!("{n}{}", if y { 'Y' } else { 'X' }));
        }
        if let Some(y) = self.channel {
            d = d.field("spacing", if y { "Y" } else { "X" });
        }
        if self.tacan.valid {
            d = d.field("tacan_radial_deg", format!("{:.1}", self.tacan.radial));
        }
        self.pending.push(d);
    }

    pub(super) fn chan_text(&self) -> String {
        let sp = match self.channel {
            None => "no pairs",
            Some(false) => "X, 12 us",
            Some(true) => {
                if self.pairs[2] > self.pairs[1] {
                    "Y, 36 us interrogations"
                } else {
                    "Y, 30 us"
                }
            }
        };
        match channel_from_reply_mhz(self.dial / 1e6) {
            Some((n, y)) => format!("channel {n}{}, {sp}", if y { 'Y' } else { 'X' }),
            None => sp.to_string(),
        }
    }
}
