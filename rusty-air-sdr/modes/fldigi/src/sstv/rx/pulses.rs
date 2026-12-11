// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The log of sync pulses: starts a picture that has no VIS header, and finds the lines again when their timing jumps.

use super::*;

/// Guesses of the tuning error (Hz), nearest first. A pulse is a stretch below the middle between the sync tone (1200 Hz)
/// and black (1500 Hz); a signal that is 200 Hz off has neither on the right side of the untuned threshold.
pub(super) const GUESSES: [f64; 7] = [0.0, 100.0, -100.0, 200.0, -200.0, 300.0, -300.0];
const THRESHOLD_HZ: f64 = 1330.0;

/// The last pulses seen below one threshold.
#[derive(Clone, Default)]
pub(super) struct PulseLog {
    in_pulse: bool,
    run_start: u64,
    /// Centres of the pulses (samples).
    events: Vec<f64>,
    /// Their lengths (samples).
    lens: Vec<f64>,
}

impl PulseLog {
    pub(super) fn clear(&mut self) {
        self.in_pulse = false;
        self.events.clear();
        self.lens.clear();
    }

    /// One sample of the 4 ms mean frequency. True when a pulse of `len` samples has just ended and was logged.
    fn step(
        &mut self,
        i: u64,
        fb: f64,
        thr: f64,
        len: std::ops::RangeInclusive<f64>,
        hold: bool,
    ) -> bool {
        if fb < thr {
            if !self.in_pulse {
                self.in_pulse = true;
                self.run_start = i;
            }
            return false;
        }
        if !self.in_pulse {
            return false;
        }
        self.in_pulse = false;
        let l = (i - self.run_start) as f64;
        if !len.contains(&l) || hold {
            return false;
        }
        self.events
            .push((self.run_start as f64 + i as f64) * 0.5 - BOX as f64 / 2.0);
        self.lens.push(l);
        if self.events.len() > 8 {
            self.events.remove(0);
            self.lens.remove(0);
        }
        true
    }
}

impl SstvDecoder {
    /// No picture: five pulses at the line period of a mode start one.
    pub(super) fn pulse_idle(&mut self, i: u64, fb: f64) {
        let hold = i < self.pulse_hold_until;
        for (g, &guess) in GUESSES.iter().enumerate() {
            if self.pulses[g].step(i, fb, THRESHOLD_HZ + guess, 6.0..=320.0, hold)
                && self.start_on_pulses(g)
            {
                return;
            }
        }
    }

    fn start_on_pulses(&mut self, g: usize) -> bool {
        let p = &self.pulses[g];
        let m = p.events.len();
        if m < 5 {
            return false;
        }
        let d = (p.events[m - 1] - p.events[m - 5]) / 4.0;
        for k in m - 4..m {
            if ((p.events[k] - p.events[k - 1]) - d).abs() > 0.006 * d {
                return false;
            }
        }
        // Modes with the same line time (Robot 12 and 24 B&W) are told apart by the length of the sync pulse; the C++
        // takes the first in the table.
        let len = p.lens[m - 5..].iter().sum::<f64>() / 5.0;
        let best = table()
            .iter()
            .enumerate()
            .filter(|(_, s)| (d - s.line_ms * 8.0).abs() < 0.01 * d)
            .min_by(|a, b| {
                let ea = (a.1.sync_ms * 8.0 - len).abs();
                let eb = (b.1.sync_ms * 8.0 - len).abs();
                ea.total_cmp(&eb)
            })
            .map(|(i, _)| i);
        let Some(s) = best else {
            return false;
        };
        let sp = &table()[s];
        let start_of_pulse = p.events[m - 5] - sp.sync_ms * 4.0;
        // the guess only found the pulses (a guess 100 Hz too low sees their ends first): their tone is the tuning error
        let tone = (m - 5..m)
            .map(|k| self.mean_f(p.events[k] - p.lens[k] / 4.0, p.events[k] + p.lens[k] / 4.0))
            .sum::<f64>()
            / 5.0;
        self.start_rx(
            s,
            false,
            start_of_pulse - sp.sync_off_ms * 8.0,
            tone - 1200.0,
        );
        true
    }

    /// A picture is received: when lines were missed and three pulses a line apart are seen where none was expected, time
    /// has jumped (a receiver or a recording that lost samples). The line starts move to the pulses; the picture goes on
    /// at the line whose pulse was expected nearest.
    pub(super) fn pulse_active(&mut self, i: u64, fb: f64) {
        let sp = self.spec();
        let w = sp.sync_ms * 8.0;
        if !self.pulses[0].step(i, fb, THRESHOLD_HZ + self.rx.off, 0.5 * w..=1.6 * w, false) {
            return;
        }
        self.last_pulse = i as f64;
        if self.rx.missed < 2 {
            return;
        }
        let p = &self.pulses[0];
        let m = p.events.len();
        let r = self.ratio();
        let d = self.rx.period * r;
        if m < 3 || (m - 2..m).any(|k| ((p.events[k] - p.events[k - 1]) - d).abs() > 8.0) {
            return;
        }
        let cm = p.events[m - 1] - w / 2.0 - sp.sync_off_ms * 8.0 * r;
        let k = ((cm - self.line_start(0)) / d).round();
        if k < self.rx.extract as f64 || k >= sp.total_lines as f64 {
            return;
        }
        // a new fit from here: the lines before the jump say nothing about the time after it
        self.rx.c0 = cm - k * self.rx.period;
        (self.rx.n_fit, self.rx.a, self.rx.b) = (0, 0.0, 0.0);
        (self.rx.sk, self.rx.sc, self.rx.skk, self.rx.skc) = (0.0, 0.0, 0.0, 0.0);
        self.rx.missed = 0;
        self.rx.detect = self.rx.detect.min(k as usize);
    }
}
