// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ELT 121.5 MHz (port of `core/src/w1a/w1a_elt.cpp`): detector of the swept-tone AM signal of an emergency locator
//! transmitter, and its test generator. Public description (UK CAA ELT specification text, ICAO Annex 10 Vol III): AM carrier,
//! modulation factor at least 0.85, the tone sweeps downwards over at least 700 Hz inside 1600 - 300 Hz at 2 - 4 sweeps per
//! second. Detection only: no beacon data is carried. One decode when the sweep is confirmed (three regular periods).

use super::RATE;
use rusty_air_sdr_core::{Complex32, Decode, ModeId, Receiver, RxOutput, RxStatus};
use std::f64::consts::PI;

const WIN: usize = 240;
const HOP: usize = 120;
const F0: f64 = 250.0;
const STEP: f64 = 25.0;
const NB: usize = 65;

pub struct EltReceiver {
    mode: ModeId,
    c: Vec<[f32; WIN]>,
    s: Vec<[f32; WIN]>,
    ring: [f32; WIN],
    fill: usize,
    dc: f32,
    t: f64,
    sweeps: u64,
    starts: Vec<f64>,
    run: bool,
    gap: u32,
    confirmed: bool,
    rate: f64,
    hi: f64,
    lo: f64,
    depth: f64,
    depth_acc: f64,
    ratio: f32,
    state: u8,
    start_t: f64,
    last_t: f64,
    start_f: f64,
    last_f: f64,
    min_f: f64,
    last_sweep_t: f64,
    found: u64,
    level_db: f32,
    pw: f64,
    pn: u32,
}

impl EltReceiver {
    pub fn new(mode: ModeId) -> Self {
        let win: Vec<f32> = (0..WIN)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * (i as f64 + 0.5) / WIN as f64).cos()) as f32)
            .collect();
        let mut c = vec![[0f32; WIN]; NB];
        let mut s = vec![[0f32; WIN]; NB];
        for b in 0..NB {
            let w = 2.0 * PI * (F0 + STEP * b as f64) / RATE;
            for i in 0..WIN {
                c[b][i] = (w * i as f64).cos() as f32 * win[i];
                s[b][i] = (w * i as f64).sin() as f32 * win[i];
            }
        }
        let mut r = EltReceiver {
            mode,

            c,
            s,
            ring: [0.0; WIN],
            fill: 0,
            dc: 0.0,
            t: 0.0,
            sweeps: 0,
            starts: Vec::new(),
            run: false,
            gap: 0,
            confirmed: false,
            rate: 0.0,
            hi: 0.0,
            lo: 0.0,
            depth: 0.0,
            depth_acc: 0.0,
            ratio: 0.0,
            state: 0,
            start_t: 0.0,
            last_t: 0.0,
            start_f: 0.0,
            last_f: 0.0,
            min_f: 0.0,
            last_sweep_t: 0.0,
            found: 0,
            level_db: -200.0,
            pw: 0.0,
            pn: 0,
        };
        r.reset_state();
        r
    }

    fn reset_state(&mut self) {
        self.fill = 0;
        self.dc = 0.0;
        self.t = 0.0;
        self.sweeps = 0;
        self.starts.clear();
        self.run = false;
        self.gap = 0;
        self.confirmed = false;
        self.rate = 0.0;
        self.hi = 0.0;
        self.lo = 0.0;
        self.depth = 0.0;
        self.depth_acc = 0.0;
        self.ratio = 0.0;
        self.state = 0;
        self.ring = [0.0; WIN];
    }

    fn frame(&mut self, out: &mut RxOutput) {
        self.t += HOP as f64 / RATE;
        let now = self.t;
        let (mut pk, mut tot, mut ib) = (0.0f64, 0.0f64, 0usize);
        let mut p = [0.0f64; NB];
        for b in 0..NB {
            let (mut re, mut im) = (0.0f64, 0.0f64);
            for i in 0..WIN {
                re += (self.ring[i] * self.c[b][i]) as f64;
                im += (self.ring[i] * self.s[b][i]) as f64;
            }
            p[b] = re * re + im * im;
            tot += p[b];
            if p[b] > pk {
                pk = p[b];
                ib = b;
            }
        }
        let mut f = F0 + STEP * ib as f64;
        if ib > 0 && ib < NB - 1 {
            let (a, b, c) = (
                (p[ib - 1] + 1e-30).ln(),
                (p[ib] + 1e-30).ln(),
                (p[ib + 1] + 1e-30).ln(),
            );
            let den = a - 2.0 * b + c;
            if den < -1e-9 {
                f += STEP * 0.5 * (a - c) / den;
            }
        }
        let amp = 2.0 * pk.sqrt() / 120.0;
        let carrier = (self.dc as f64).max(1e-6);
        let mean = tot / NB as f64;
        let strong = pk > 12.0 * mean && amp / carrier > 0.25 && f > 250.0 && f < 1850.0;
        self.ratio = (10.0 * (pk / (mean + 1e-30) + 1e-9).log10()) as f32;
        if strong {
            self.gap = 0;
            self.depth_acc = 0.9 * self.depth_acc + 0.1 * amp / carrier;
            if self.depth_acc == 0.0 {
                self.depth_acc = amp / carrier;
            }
            if !self.run {
                self.start_run(now, f);
            } else if f > self.last_f + 250.0 {
                self.end_run(out);
                self.start_run(now, f);
            } else if f <= self.last_f + 120.0 {
                self.last_f = self.last_f.min(f);
                self.min_f = self.min_f.min(f);
                self.last_t = now;
            }
        } else if self.run {
            self.gap += 1;
            if self.gap > 4 {
                self.end_run(out);
            }
        }
        if self.confirmed && now - self.last_sweep_t > 2.0 {
            self.confirmed = false;
            self.state = 0;
            self.rate = 0.0;
        }
    }

    fn start_run(&mut self, t: f64, f: f64) {
        self.run = true;
        self.start_t = t;
        self.last_t = t;
        self.start_f = f;
        self.last_f = f;
        self.min_f = f;
        self.gap = 0;
    }

    fn end_run(&mut self, out: &mut RxOutput) {
        self.run = false;
        let range = self.start_f - self.min_f;
        if !(self.start_f >= 900.0 && range >= 600.0 && self.last_t - self.start_t >= 0.08) {
            return;
        }
        self.sweeps += 1;
        self.last_sweep_t = self.last_t;
        if self.starts.last().is_some_and(|&s| self.start_t - s > 1.5) {
            self.starts.clear();
        }
        self.starts.push(self.start_t);
        if self.starts.len() > 9 {
            self.starts.remove(0);
        }
        self.hi = 0.7 * if self.hi > 0.0 { self.hi } else { self.start_f } + 0.3 * self.start_f;
        self.lo = 0.7 * if self.lo > 0.0 { self.lo } else { self.min_f } + 0.3 * self.min_f;
        self.depth = self.depth_acc.min(1.0);
        self.state = 1;
        let per: Vec<f64> = self.starts.windows(2).map(|w| w[1] - w[0]).collect();
        if per.len() >= 3 {
            let mut sp = per.clone();
            sp.sort_by(|a, b| a.total_cmp(b));
            let med = sp[sp.len() / 2];
            let ok = per.iter().filter(|&&q| (q - med).abs() < 0.2 * med).count();
            if (0.2..=0.6).contains(&med) && ok >= 3 {
                self.rate = 1.0 / med;
                self.state = 2;
                if !self.confirmed {
                    self.confirmed = true;
                    self.found += 1;
                    out.decodes.push(
                        Decode::new(
                            self.mode,
                            format!(
                                "ELT swept tone: {:.1} sweeps/s, {:.0} to {:.0} Hz, AM {:.0} %",
                                self.rate,
                                self.hi,
                                self.lo,
                                self.depth * 100.0
                            ),
                        )
                        .field("sweep_rate_hz", format!("{:.2}", self.rate))
                        .field("sweep_high_hz", format!("{:.0}", self.hi))
                        .field("sweep_low_hz", format!("{:.0}", self.lo))
                        .field("am_depth_pct", format!("{:.0}", self.depth * 100.0))
                        .field("sweeps", self.sweeps),
                    );
                }
            }
        }
    }
}

impl Receiver for EltReceiver {
    fn mode(&self) -> ModeId {
        self.mode
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for x in iq {
            let env = if x.re.is_finite() && x.im.is_finite() {
                x.norm().min(1e6)
            } else {
                0.0
            };
            self.pw += (env * env) as f64;
            self.pn += 1;
            if self.pn >= 12_000 {
                self.level_db = (10.0 * (self.pw / self.pn as f64 + 1e-20).log10()) as f32;
                self.pw = 0.0;
                self.pn = 0;
            }
            self.dc += 0.0005 * (env - self.dc);
            self.ring[self.fill] = env - self.dc;
            self.fill += 1;
            if self.fill == WIN {
                self.frame(out);
                self.ring.copy_within(HOP..WIN, 0);
                self.fill = WIN - HOP;
            }
        }
    }
    fn status(&self) -> RxStatus {
        let text = if self.confirmed {
            format!(
                "ELT tone: {:.1} sweeps/s, {:.0} to {:.0} Hz, AM {:.0} %",
                self.rate,
                self.hi,
                self.lo,
                self.depth * 100.0
            )
        } else if self.sweeps > 0 {
            format!("ELT: swept tone seen ({}), not confirmed", self.sweeps)
        } else {
            "ELT: searching".to_string()
        };
        RxStatus {
            locked: self.confirmed,
            level_db: self.level_db,
            snr_db: Some(self.ratio),
            text,
            decodes: self.found,
        }
    }
    fn reset(&mut self) {
        self.reset_state();
    }
}

/// Test generator options.
#[derive(Clone, Debug)]
pub struct EltOptions {
    pub seconds: f64,
    pub lead_sec: f64,
    pub sweep_hz: f64,
    pub duty_pct: f64,
    pub high_hz: f64,
    pub low_hz: f64,
    pub depth: f64,
}

impl Default for EltOptions {
    fn default() -> Self {
        EltOptions {
            seconds: 6.0,
            lead_sec: 0.3,
            sweep_hz: 3.0,
            duty_pct: 60.0,
            high_hz: 1600.0,
            low_hz: 300.0,
            depth: 0.9,
        }
    }
}

/// An AM carrier at 0 Hz with the swept tone.
pub fn gen_elt(o: &EltOptions) -> Vec<Complex32> {
    let n = (o.seconds * RATE) as usize;
    let t_per = 1.0 / o.sweep_hz.max(0.1);
    let duty = (o.duty_pct / 100.0).clamp(0.1, 1.0);
    let mut ph = 0.0f64;
    (0..n)
        .map(|i| {
            let t = i as f64 / RATE;
            let mut m = 0.0;
            if t > o.lead_sec {
                let u = ((t - o.lead_sec) % t_per) / t_per;
                if u < duty {
                    let f = o.high_hz - (o.high_hz - o.low_hz) * (u / duty);
                    ph += 2.0 * PI * f / RATE;
                    if ph > 2.0 * PI {
                        ph -= 2.0 * PI;
                    }
                    m = o.depth * ph.sin();
                }
            }
            Complex32::new((0.5 * (1.0 + m)) as f32, 0.0)
        })
        .collect()
}
