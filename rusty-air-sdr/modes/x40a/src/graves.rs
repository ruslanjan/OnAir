// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! GRAVES meteor echoes (port of `core/src/x40/x40_graves.cpp` and `graves_hours.h`): the GRAVES carrier on 143.050 MHz is the
//! strongest steady line of the averaged spectrum; an echo is a second peak near it that stands 12 dB over the noise in at
//! least two spectra in a row (Blackman-Harris window, 1024 points at 2400 Hz, 50 % overlap). Each echo is logged with its
//! Doppler, strength, duration and drift; the Doppler-against-time points and the echoes per hour are kept.

use crate::common::*;
use rusty_air_sdr_core::{Generator, ModeId, Receiver};
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("graves");
pub const RATE: f64 = 24_000.0;

const N: usize = 1024;
const WORK: f64 = 2400.0;
const CUT: f64 = 1000.0;
const THR_DB: f32 = 12.0;
const GUARD: i64 = 5;
const TRACK: i64 = 4;
const MISS_MAX: i32 = 2;
const MAX_PTS: usize = 5000;

/// Echo start times bucketed per hour: (hour index, count) for the last 24 hour slots ending at the current hour.
pub fn echoes_per_hour(times: &[f64], now_s: f64) -> Vec<(f64, f64)> {
    let cur = if now_s > 0.0 {
        (now_s / 3600.0) as i64
    } else {
        0
    };
    let first = (cur - 23).max(0);
    let mut cnt = vec![0f64; (cur - first + 1) as usize];
    for &t in times {
        let h = if t > 0.0 { (t / 3600.0) as i64 } else { 0 };
        if h >= first && h <= cur {
            cnt[(h - first) as usize] += 1.0;
        }
    }
    cnt.iter()
        .enumerate()
        .map(|(i, c)| ((first + i as i64) as f64, *c))
        .collect()
}

#[derive(Clone, Default)]
struct Event {
    open: bool,
    frames: i32,
    miss: i32,
    bin: i64,
    dop_sum: f64,
    first: f64,
    first_dop: f64,
    last_dop: f64,
    max_db: f32,
}

#[derive(Default)]
pub struct GravesDec {
    dec: Decimator,
    buf: Vec<C32>,
    win: Vec<f32>,
    avg: Vec<f32>,
    fill_n: usize,
    avg_n: usize,
    echoes: usize,
    frames: u64,
    dop_pts: Vec<(f64, f64)>,
    echo_t: Vec<f64>,
    rate: f64,
    bin_hz: f64,
    t: f64,
    carrier_hz: f64,
    carrier_db: f32,
    carrier_ok: bool,
    ev: Event,
}

fn sbin(b: usize) -> i64 {
    if b >= N / 2 {
        b as i64 - N as i64
    } else {
        b as i64
    }
}

fn wrap(mut d: i64) -> i64 {
    if d > N as i64 / 2 {
        d -= N as i64;
    }
    if d < -(N as i64) / 2 {
        d += N as i64;
    }
    d
}

impl GravesDec {
    pub fn new() -> Self {
        GravesDec::default()
    }

    fn frame(&mut self, out: &mut Sink) {
        let mut a: Vec<C32> = self.buf.iter().zip(&self.win).map(|(v, w)| v * w).collect();
        fftx(&mut a);
        let p: Vec<f32> = a.iter().map(|v| v.norm_sqr()).collect();
        self.t += (N / 2) as f64 / self.rate;
        self.frames += 1;
        let al = if self.avg_n < 20 {
            1.0 / (self.avg_n + 1) as f32
        } else {
            1.0 / 20.0
        };
        self.avg_n += 1;
        for i in 0..N {
            self.avg[i] += al * (p[i] - self.avg[i]);
        }
        let mut cb = 0;
        for i in 1..N {
            if self.avg[i] > self.avg[cb] {
                cb = i;
            }
        }
        let mut s = p.clone();
        s.select_nth_unstable_by(N / 2, |a, b| a.total_cmp(b));
        let med = s[N / 2].max(1e-20);
        let noise = med / 0.693;
        self.carrier_db = to_db(self.avg[cb] / noise);
        self.carrier_ok = self.avg_n >= 4 && self.carrier_db > 15.0;
        self.carrier_hz = sbin(cb) as f64 * self.bin_hz;
        if !self.carrier_ok {
            self.close_event(out);
            return;
        }
        out.energy();
        let mut pb: Option<usize> = None;
        let mut pv = 0f32;
        for i in 0..N {
            let d = wrap(sbin(i) - sbin(cb));
            if d.abs() <= GUARD {
                continue;
            }
            if p[i] > pv {
                pv = p[i];
                pb = Some(i);
            }
        }
        let db = to_db(pv / noise);
        match pb {
            Some(pb) if db > THR_DB => {
                let d = wrap(sbin(pb) - sbin(cb));
                let dop = d as f64 * self.bin_hz;
                if self.ev.open && (d - self.ev.bin).abs() <= TRACK {
                    let ev = &mut self.ev;
                    ev.frames += 1;
                    ev.miss = 0;
                    ev.bin = d;
                    ev.dop_sum += dop;
                    ev.last_dop = dop;
                    ev.max_db = ev.max_db.max(db);
                } else {
                    self.close_event(out);
                    self.ev = Event {
                        open: true,
                        frames: 1,
                        bin: d,
                        dop_sum: dop,
                        first: self.t,
                        first_dop: dop,
                        last_dop: dop,
                        max_db: db,
                        miss: 0,
                    };
                }
            }
            _ => {
                if self.ev.open {
                    self.ev.miss += 1;
                    if self.ev.miss > MISS_MAX {
                        self.close_event(out);
                    }
                }
            }
        }
    }

    fn close_event(&mut self, out: &mut Sink) {
        if !self.ev.open {
            return;
        }
        let ev = std::mem::take(&mut self.ev);
        if ev.frames >= 2 {
            let half = (N / 2) as f64 / self.rate;
            let dur = ev.frames as f64 * half + half;
            let drift = (ev.last_dop - ev.first_dop) / dur.max(0.2);
            let mean = ev.dop_sum / ev.frames as f64;
            self.echoes += 1;
            if self.dop_pts.len() >= MAX_PTS {
                self.dop_pts.remove(0);
            }
            self.dop_pts.push((ev.first, mean));
            if self.echo_t.len() >= MAX_PTS * 4 {
                self.echo_t.remove(0);
            }
            self.echo_t.push(ev.first);
            out.good(ev.max_db, self.carrier_hz);
            out.row_with(
                "Meteor echo",
                format!("{mean:+.0} Hz"),
                format!(
                    "{:.1} dB above noise, {:.1} s, drift {:+.0} Hz/s",
                    ev.max_db, dur, drift
                ),
                ev.max_db,
                vec![
                    ("doppler_hz".into(), format!("{mean:.1}")),
                    ("start_s".into(), format!("{:.2}", ev.first)),
                ],
            );
        }
    }
}

impl Decoder for GravesDec {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK).floor() as usize).max(1);
        if !self.dec.configure(fs, d, CUT) {
            return false;
        }
        self.rate = self.dec.out_rate();
        self.bin_hz = self.rate / N as f64;
        self.win = (0..N)
            .map(|i| {
                let x = 2.0 * PI * i as f64 / (N - 1) as f64;
                (0.35875 - 0.48829 * x.cos() + 0.14128 * (2.0 * x).cos()
                    - 0.01168 * (3.0 * x).cos()) as f32
            })
            .collect();
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.buf = vec![C32::default(); N];
        self.fill_n = 0;
        self.avg = vec![0.0; N];
        self.avg_n = 0;
        self.ev = Event::default();
        self.t = 0.0;
        self.frames = 0;
        self.echoes = 0;
        self.dop_pts.clear();
        self.echo_t.clear();
        self.carrier_ok = false;
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            let Some(a) = self.dec.push(s) else { continue };
            self.buf[self.fill_n] = a;
            self.fill_n += 1;
            if self.fill_n == N {
                self.frame(out);
                self.buf.copy_within(N / 2.., 0);
                self.fill_n = N / 2;
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        t.headline = if self.frames == 0 {
            "waiting for data".into()
        } else if self.carrier_ok {
            format!("carrier {:+.1} Hz, {} echoes", self.carrier_hz, self.echoes)
        } else {
            "no carrier found".into()
        };
        if self.carrier_ok {
            t.fact(
                "carrier offset",
                format!("{:+.1} Hz from the tuned frequency", self.carrier_hz),
            );
            t.fact("carrier above noise", format!("{:.1} dB", self.carrier_db));
            t.fact("echoes", format!("{}", self.echoes));
            t.fact("frequency resolution", format!("{:.2} Hz", self.bin_hz));
        }
        if !self.dop_pts.is_empty() {
            t.plots.push(Plot {
                title: "Echo Doppler against time".into(),
                x: "time s".into(),
                y: "Doppler Hz".into(),
                pts: self.dop_pts.clone(),
            });
        }
        if !self.echo_t.is_empty() {
            t.plots.push(Plot {
                title: "Echoes per hour, last 24 h".into(),
                x: "hour".into(),
                y: "echoes".into(),
                pts: echoes_per_hour(&self.echo_t, self.t),
            });
        }
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Measure,
        RATE,
        Box::new(GravesDec::new()),
    ))
}

/// One meteor echo: start, duration (s), Doppler (Hz), amplitude.
#[derive(Clone, Copy)]
pub struct Echo {
    pub start: f64,
    pub dur: f64,
    pub dop: f64,
    pub amp: f64,
}

/// The GRAVES carrier with echoes (smooth half-sine envelopes).
pub fn graves_signal(
    fs: f64,
    seconds: f64,
    carrier_hz: f64,
    carrier_amp: f64,
    e: &[Echo],
) -> Vec<C32> {
    let mut pc = 0f64;
    let mut pe = vec![0f64; e.len()];
    (0..(fs * seconds) as usize)
        .map(|i| {
            let t = i as f64 / fs;
            let mut v = C32::new(
                (carrier_amp * pc.cos()) as f32,
                (carrier_amp * pc.sin()) as f32,
            );
            pc = (pc + 2.0 * PI * carrier_hz / fs).rem_euclid(2.0 * PI);
            for (k, ec) in e.iter().enumerate() {
                if t >= ec.start && t < ec.start + ec.dur {
                    pe[k] = (pe[k] + 2.0 * PI * (carrier_hz + ec.dop) / fs).rem_euclid(2.0 * PI);
                    let env = ec.amp * (PI * (t - ec.start) / ec.dur).sin();
                    v += C32::new((env * pe[k].cos()) as f32, (env * pe[k].sin()) as f32);
                }
            }
            v
        })
        .collect()
}

/// Noise sigma per quadrature that puts a tone of amplitude `amp` `snr_bin_db` over the noise in a bin.
pub fn bin_noise_sigma(fs: f64, amp: f64, snr_bin_db: f64) -> f64 {
    (amp * amp * 510.0 / 10f64.powf(snr_bin_db / 10.0) * fs / 2202.0 / 2.0).sqrt()
}

pub fn generator() -> Box<dyn Generator> {
    let e = [
        Echo {
            start: 3.0,
            dur: 1.2,
            dop: -300.0,
            amp: 0.03,
        },
        Echo {
            start: 9.0,
            dur: 2.0,
            dop: 140.0,
            amp: 0.03,
        },
    ];
    Box::new(LoopGen::new(
        ID,
        graves_signal(RATE, 14.0, 60.0, 1.0, &e),
        bin_noise_sigma(RATE, 0.02, 20.0),
        8,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    #[test]
    fn echoes_found() {
        for (carrier, dop) in [(0.0, -700.0), (150.0, 60.0), (-380.0, 420.0)] {
            let e = [
                Echo {
                    start: 6.0,
                    dur: 1.5,
                    dop,
                    amp: 0.02,
                },
                Echo {
                    start: 14.0,
                    dur: 2.5,
                    dop: dop * 0.5 + 30.0,
                    amp: 0.02,
                },
            ];
            let mut x = graves_signal(RATE, 20.0, carrier, 1.0, &e);
            add_noise(&mut x, bin_noise_sigma(RATE, 0.02, 20.0), 21);
            let o = run(receiver().as_mut(), &x, 4096);
            let ev: Vec<_> = o
                .text
                .iter()
                .filter(|t| t.text.contains("Meteor echo"))
                .collect();
            assert_eq!(ev.len(), 2, "carrier {carrier} dop {dop}: {:?}", o.text);
            let off = fact_num(&o, "carrier offset");
            assert!((off - carrier).abs() < 4.0, "carrier {off}");
            let pl = last_table(&o, "-plot0").unwrap();
            assert_eq!(pl.rows.len(), 2);
            let d0: f64 = pl.rows[0][1].parse().unwrap();
            assert!((d0 - dop).abs() < 12.0, "dop {d0} want {dop}");
            assert!(last_table(&o, "-plot1").is_some());
        }
    }

    #[test]
    fn hours_and_blocks_and_noise() {
        assert_eq!(
            echoes_per_hour(&[10.0, 4000.0, 4100.0], 7300.0),
            vec![(0.0, 1.0), (1.0, 2.0), (2.0, 0.0)]
        );
        let e = [Echo {
            start: 3.0,
            dur: 1.5,
            dop: 200.0,
            amp: 0.02,
        }];
        let mut x = graves_signal(RATE, 7.0, 30.0, 1.0, &e);
        add_noise(&mut x, bin_noise_sigma(RATE, 0.02, 20.0), 2);
        let a = run(receiver().as_mut(), &x, 1);
        let b = run(receiver().as_mut(), &x, 37);
        assert_eq!(a.text.len(), 1);
        assert_eq!(events(&a), events(&b));
        let mut n = vec![C32::default(); (RATE * 30.0) as usize];
        add_noise(&mut n, 1.0, 9);
        assert!(run(receiver().as_mut(), &n, 4096).text.is_empty());
        robustness(receiver(), RATE);
    }
}
