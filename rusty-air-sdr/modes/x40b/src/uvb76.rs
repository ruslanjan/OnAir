// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! UVB-76 ("The Buzzer", 4625 kHz AM) monitor (port of `core/src/x40/x40_uvb76.cpp` and `uvb76_notify.h`). The AM audio
//! (the envelope with its mean removed, low-passed to 1.5 kHz) is gated into buzz events in 10 ms blocks; the buzz rate,
//! length and regularity are measured, and breaks in the train, long transmissions, "buzz stopped" and "voice started" are
//! logged. Nothing is gated while no carrier is on the channel. Timing only: the voice is not decoded.

use crate::common::*;
use rusty_air_sdr_core::{Generator, ModeId, Receiver};
use std::collections::VecDeque;

pub const ID: ModeId = ModeId("uvb76");
pub const RATE: f64 = 24_000.0;

const WORK: f64 = 12_000.0;
const CUT: f64 = 4_500.0;
const BLOCK: f64 = 0.01;

#[derive(Clone, Copy, PartialEq, Eq, Default)]
enum NState {
    #[default]
    Quiet,
    Buzz,
    Voice,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Ev {
    None,
    BuzzStopped,
    VoiceStarted,
}

/// "Buzz stopped" once the train has been silent for over `stop` s; "Voice started" once one transmission lasts over `voice` s.
#[derive(Clone, Default)]
struct Notifier {
    state: NState,
    run_open: bool,
    run_start: f64,
    last_on: f64,
}

const STOP_SEC: f64 = 5.0;
const VOICE_SEC: f64 = 4.0;

impl Notifier {
    fn update(&mut self, t: f64, on: bool) -> Ev {
        if on {
            if !self.run_open {
                self.run_open = true;
                self.run_start = t;
            }
            self.last_on = t;
            if self.state == NState::Quiet {
                self.state = NState::Buzz;
            }
            if self.state == NState::Buzz && t - self.run_start > VOICE_SEC {
                self.state = NState::Voice;
                return Ev::VoiceStarted;
            }
            return Ev::None;
        }
        self.run_open = false;
        if self.state != NState::Quiet && t - self.last_on > STOP_SEC {
            let was = self.state == NState::Buzz;
            self.state = NState::Quiet;
            return if was { Ev::BuzzStopped } else { Ev::None };
        }
        Ev::None
    }
}

fn median(v: &VecDeque<f64>) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    let mut s: Vec<f64> = v.iter().copied().collect();
    s.sort_by(|a, b| a.total_cmp(b));
    s[s.len() / 2]
}

#[derive(Default)]
pub struct Uvb76Dec {
    dec: Decimator,
    gate: CarrierGate,
    notify: Notifier,
    rate: f64,
    t: f64,
    on_t: f64,
    last_on: f64,
    last_on_start: f64,
    block_n: usize,
    cnt: usize,
    breaks: u32,
    long_tx: u32,
    lp1: f32,
    lp2: f32,
    lp: f32,
    dc: f32,
    acc: f32,
    smooth_db: f32,
    floor: f32,
    on: bool,
    locked: bool,
    started: bool,
    break_logged: bool,
    total: u64,
    periods: VecDeque<f64>,
    lens: VecDeque<f64>,
}

impl Uvb76Dec {
    pub fn new() -> Self {
        Uvb76Dec::default()
    }
    fn median_period(&self) -> f64 {
        median(&self.periods)
    }
    fn median_len(&self) -> f64 {
        median(&self.lens)
    }
    fn per_minute(&self) -> f64 {
        let p = self.median_period();
        if p > 0.0 { 60.0 / p } else { 0.0 }
    }
    fn spread_ms(&self) -> f64 {
        let m = self.median_period();
        let d: VecDeque<f64> = self.periods.iter().map(|p| (p - m).abs()).collect();
        median(&d) * 1e3
    }
    fn note(&mut self, e: Ev, out: &mut Sink) {
        match e {
            Ev::BuzzStopped => out.row(
                "Buzz stopped",
                "",
                format!("no buzz for over {STOP_SEC:.0} s"),
                self.smooth_db,
            ),
            Ev::VoiceStarted => out.row(
                "Voice started",
                "",
                "a voice message; not decoded",
                self.smooth_db,
            ),
            Ev::None => {}
        }
    }
    fn block(&mut self, p: f32, carrier: f32, out: &mut Sink) {
        if !self.gate.present() {
            self.on = false;
            let e = self.notify.update(self.t, false);
            self.note(e, out);
            return;
        }
        let db = to_db(p / (carrier * carrier).max(1e-12));
        if self.smooth_db < -150.0 {
            self.smooth_db = db;
        } else {
            self.smooth_db += 0.5 * (db - self.smooth_db);
        }
        if self.floor < -150.0 {
            self.floor = self.smooth_db;
        } else if self.smooth_db < self.floor {
            self.floor += 0.5 * (self.smooth_db - self.floor);
        } else if !self.on {
            self.floor += 0.0005 * (self.smooth_db - self.floor);
        }
        let thr = self.floor.max(-45.0) + if self.on { 6.0 } else { 9.0 };
        let now = self.t;
        if !self.on && self.smooth_db > thr {
            self.on = true;
            self.on_t = now;
        } else if self.on && self.smooth_db < thr {
            self.on = false;
            self.event(self.on_t, now, out);
        }
        if self.on {
            out.energy();
        }
        let e = self.notify.update(now, self.on);
        self.note(e, out);
        if self.locked
            && !self.on
            && self.last_on >= 0.0
            && now - self.last_on > 3.0 * self.median_period()
            && !self.break_logged
        {
            self.break_logged = true;
            self.breaks += 1;
            out.row(
                "Train break",
                format!("{:.0} s", now - self.last_on),
                "the buzz train stopped",
                self.smooth_db,
            );
        }
    }
    fn event(&mut self, on: f64, off: f64, out: &mut Sink) {
        let len = off - on;
        if len < 0.15 {
            return;
        }
        if len > 4.0 && (!self.locked || len > 3.0 * self.median_len()) {
            self.long_tx += 1;
            out.good(
                if self.floor >= -150.0 {
                    self.smooth_db - self.floor
                } else {
                    0.0
                },
                0.0,
            );
            out.row(
                "Long transmission",
                format!("{len:.1} s"),
                "not a buzz (a voice message is possible; not decoded)",
                self.smooth_db,
            );
            self.last_on = off;
            self.break_logged = false;
            self.periods.clear();
            self.locked = false;
            return;
        }
        self.total += 1;
        if self.last_on >= 0.0 && self.started {
            let per = on - self.last_on_start;
            if per > 0.5 && per < 15.0 {
                self.periods.push_back(per);
                if self.periods.len() > 12 {
                    self.periods.pop_front();
                }
            }
        }
        self.lens.push_back(len);
        if self.lens.len() > 12 {
            self.lens.pop_front();
        }
        self.started = true;
        self.last_on_start = on;
        self.last_on = off;
        self.break_logged = false;
        out.good(self.smooth_db - self.floor, 0.0);
        if !self.locked && self.periods.len() >= 4 {
            let m = self.median_period();
            if self.spread_ms() < 0.15 * m * 1e3 {
                self.locked = true;
                out.row(
                    "Buzz train",
                    format!("{:.1} /min", self.per_minute()),
                    format!("period {m:.2} s, buzz {:.2} s", self.median_len()),
                    self.smooth_db,
                );
            }
        }
    }
}

impl Decoder for Uvb76Dec {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK).floor() as usize).max(1);
        if !self.dec.configure(fs, d, CUT) {
            return false;
        }
        self.rate = self.dec.out_rate();
        self.gate.configure(self.rate, 0.012);
        self.lp = (1.0 - (-2.0 * std::f64::consts::PI * 1500.0 / self.rate).exp()) as f32;
        self.block_n = ((self.rate * BLOCK) as usize).max(8);
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.gate.reset();
        self.lp1 = 0.0;
        self.lp2 = 0.0;
        self.dc = 0.0;
        self.acc = 0.0;
        self.cnt = 0;
        self.t = 0.0;
        self.floor = -200.0;
        self.on = false;
        self.on_t = 0.0;
        self.last_on = -1.0;
        self.periods.clear();
        self.lens.clear();
        self.smooth_db = -200.0;
        self.locked = false;
        self.started = false;
        self.break_logged = false;
        self.notify = Notifier::default();
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            let Some(a) = self.dec.push(s) else { continue };
            let e = a.norm();
            self.gate.push(a);
            self.dc += (e - self.dc) * (1.0 / self.rate) as f32;
            let raw = e - self.dc;
            self.lp1 += self.lp * (raw - self.lp1);
            self.lp2 += self.lp * (self.lp1 - self.lp2);
            self.acc += self.lp2 * self.lp2;
            self.t += 1.0 / self.rate;
            self.cnt += 1;
            if self.cnt >= self.block_n {
                let p = self.acc / self.cnt as f32;
                self.acc = 0.0;
                self.cnt = 0;
                self.block(p, self.dc, out);
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        if self.total == 0 {
            t.headline = "no buzz heard".into();
        } else if self.locked {
            t.headline = format!(
                "buzz train {:.1} per minute, buzz {:.2} s",
                self.per_minute(),
                self.median_len()
            );
        } else {
            t.headline = format!("{} buzzes heard", self.total);
        }
        t.fact("buzzes heard", self.total.to_string());
        if self.locked {
            t.fact("buzz rate", format!("{:.1} per minute", self.per_minute()));
            t.fact("buzz length", format!("{:.2} s", self.median_len()));
            t.fact("period", format!("{:.2} s", self.median_period()));
            t.fact("period spread", format!("{:.0} ms", self.spread_ms()));
        }
        t.fact("breaks logged", self.breaks.to_string());
        t.fact("long transmissions", self.long_tx.to_string());
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Measure,
        RATE,
        Box::new(Uvb76Dec::new()),
    ))
}

/// The buzz train on an AM carrier: a 30 Hz sawtooth buzz of `len` s every `period` s; optional break and voice-like span.
pub struct Buzz {
    pub period: f64,
    pub len: f64,
    pub depth: f64,
    pub ppm: f64,
    pub break_at: f64,
    pub break_len: f64,
    pub voice_at: f64,
    pub voice_len: f64,
}

impl Default for Buzz {
    fn default() -> Self {
        Buzz {
            period: 2.4,
            len: 1.2,
            depth: 0.6,
            ppm: 0.0,
            break_at: -1.0,
            break_len: 0.0,
            voice_at: -1.0,
            voice_len: 0.0,
        }
    }
}

pub fn buzzer(b: &Buzz, fs: f64, seconds: f64) -> Vec<C32> {
    use std::f64::consts::PI;
    let per = b.period * (1.0 + b.ppm * 1e-6);
    (0..(fs * seconds) as usize)
        .map(|i| {
            let t = i as f64 / fs;
            let brk = b.break_at >= 0.0 && t >= b.break_at && t < b.break_at + b.break_len;
            let voice = b.voice_at >= 0.0 && t >= b.voice_at && t < b.voice_at + b.voice_len;
            let a = if voice {
                0.5 * (2.0 * PI * 300.0 * t).sin() * (0.6 + 0.4 * (2.0 * PI * 3.1 * t).sin())
                    + 0.3 * (2.0 * PI * 1100.0 * t).sin() * (2.0 * PI * 2.3 * t).sin()
            } else if !brk && t % per < b.len {
                ((t * 30.0) % 1.0 * 2.0 - 1.0) * 0.7
            } else {
                0.0
            };
            C32::new((1.0 + b.depth * a) as f32, 0.0)
        })
        .collect()
}

pub fn generator() -> Box<dyn Generator> {
    let x = buzzer(&Buzz::default(), RATE, 24.0);
    Box::new(LoopGen::new(ID, x, 0.01, 1))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    fn mix(x: &mut [C32], hz: f64, drift: f64, fs: f64) {
        let mut p = 0f64;
        for (i, v) in x.iter_mut().enumerate() {
            let f = hz + drift * i as f64 / fs;
            *v *= C32::new(p.cos() as f32, p.sin() as f32);
            p += 2.0 * std::f64::consts::PI * f / fs;
        }
    }

    fn count(o: &rusty_air_sdr_core::RxOutput, k: &str) -> usize {
        events(o).iter().filter(|e| e.starts_with(k)).count()
    }

    #[test]
    fn rate_and_length() {
        for (period, off, snr, ppm) in [
            (2.0, 0.0, 40.0, 0.0),
            (2.4, 700.0, 25.0, 20_000.0),
            (3.0, -2500.0, 15.0, 0.0),
        ] {
            let b = Buzz {
                period,
                len: period / 2.0,
                ppm,
                ..Default::default()
            };
            let mut x = buzzer(&b, RATE, 40.0);
            mix(&mut x, off, 3.0, RATE);
            // carrier to noise in the 4.5 kHz audio band
            add_noise(
                &mut x,
                (10f64.powf(-snr / 10.0) * RATE / 4500.0 / 4.0).sqrt(),
                11,
            );
            let o = run(receiver().as_mut(), &x, 4096);
            let want = 60.0 / (period * (1.0 + ppm * 1e-6));
            assert!(
                (fact_num(&o, "buzz rate") - want).abs() < 0.6,
                "{period} {snr}: {}",
                fact(&o, "buzz rate")
            );
            assert!((fact_num(&o, "buzz length") - period / 2.0).abs() < 0.12);
        }
    }

    #[test]
    fn break_and_long_transmission() {
        let b = Buzz {
            break_at: 30.0,
            break_len: 20.0,
            voice_at: 60.0,
            voice_len: 9.0,
            ..Default::default()
        };
        let x = buzzer(&b, RATE, 100.0);
        let a = run(receiver().as_mut(), &x, 4096);
        assert_eq!(count(&a, "Train break"), 1, "{:?}", events(&a));
        assert_eq!(count(&a, "Long transmission"), 1);
        assert!(count(&a, "Buzz train") >= 1);
        assert!(count(&a, "Buzz stopped") >= 1);
        assert_eq!(count(&a, "Voice started"), 1);
        let b = run(receiver().as_mut(), &x, 37);
        assert_eq!(events(&a), events(&b));
    }

    #[test]
    fn nothing_on_noise_or_carrier() {
        let mut z = vec![C32::default(); (RATE * 30.0) as usize];
        add_noise(&mut z, 0.7, 3);
        let o = run(receiver().as_mut(), &z, 4096);
        assert!(o.text.is_empty(), "{:?}", events(&o));
        let mut c = vec![C32::new(1.0, 0.0); (RATE * 30.0) as usize];
        add_noise(&mut c, 0.02, 3);
        assert!(run(receiver().as_mut(), &c, 4096).text.is_empty());
        let mut g = generator();
        let x = gen_samples(g.as_mut(), (RATE * 20.0) as usize);
        let a = run(receiver().as_mut(), &x, 1);
        let b = run(receiver().as_mut(), &x, 4096);
        assert_eq!(events(&a), events(&b));
        assert!(fact_num(&a, "buzz rate") > 24.0);
        robustness(receiver(), RATE);
    }
}
