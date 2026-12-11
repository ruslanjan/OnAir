// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Spectrum occupancy monitor (port of `core/src/x40/x40_occupancy.cpp`): the span cut into 25 kHz channels, each judged
//! busy or idle every 10 ms against a floor that follows the quietest fifth of the channels (on at 6 dB over it for 3
//! decisions, off under 4 dB for 5). Per channel the duty cycle, the transmissions and the longest; the band occupancy;
//! every finished transmission of 50 ms or more is logged with its length and strength.

use crate::common::*;
use rusty_air_sdr_core::{Generator, ModeId, Receiver};

pub const ID: ModeId = ModeId("occupancy");
pub const RATE: f64 = 2_000_000.0;

const FFT: usize = 2048;
const CHAN_HZ: f64 = 25_000.0;
const DECISION_SEC: f64 = 0.01;
const ON_DB: f64 = 6.0;
const OFF_DB: f64 = 4.0;
const MIN_LOG_SEC: f64 = 0.05;
const EDGE: f64 = 0.45;
const ON_COUNT: u32 = 3;
const OFF_COUNT: u32 = 5;
const WARMUP: u64 = 30;

#[derive(Clone, Copy, Default)]
struct Chan {
    busy: bool,
    on: u32,
    off: u32,
    start: f64,
    busy_sec: f64,
    longest: f64,
    peak_over: f64,
    events: u32,
}

#[derive(Default)]
pub struct OccupancyDec {
    fs: f64,
    bin_hz: f64,
    ch_bins: usize,
    n_ch: usize,
    map: Vec<i32>,
    cnt: Vec<usize>,
    win: Vec<f32>,
    frames: usize,
    ch: Vec<Chan>,
    acc: Vec<f64>,
    fill: usize,
    t: f64,
    decisions: u64,
    floor_lin: f64,
    floor_db: f64,
    have_floor: bool,
    buf: Vec<C32>,
    centre: f64,
}

impl OccupancyDec {
    pub fn new() -> Self {
        Self::default()
    }

    fn chan_off(&self, c: usize) -> f64 {
        (c as f64 - self.n_ch as f64 / 2.0 + 0.5) * self.ch_bins as f64 * self.bin_hz
    }

    fn freq(&self, c: usize) -> String {
        freq_str(self.centre, self.chan_off(c), 4, 1)
    }

    fn frame(&mut self, out: &mut Sink) {
        let mut a: Vec<C32> = self.buf.iter().zip(&self.win).map(|(v, w)| v * w).collect();
        fftx(&mut a);
        for k in 0..FFT {
            if self.map[k] >= 0 {
                self.acc[self.map[k] as usize] += a[k].norm_sqr() as f64;
            }
        }
        self.fill += 1;
        if self.fill < self.frames {
            return;
        }
        let dt = (self.frames * FFT) as f64 / self.fs;
        self.t += dt;
        self.decisions += 1;
        let p: Vec<f64> = (0..self.n_ch)
            .map(|c| {
                self.acc[c] / (self.fill as f64 * self.cnt[c].max(1) as f64 * FFT as f64) + 1e-18
            })
            .collect();
        self.acc.iter_mut().for_each(|v| *v = 0.0);
        self.fill = 0;
        let mut s = p.clone();
        let q = rank_f64(&mut s, (0.2 * (self.n_ch - 1) as f64) as usize);
        self.floor_lin = if self.have_floor {
            (0.97 * self.floor_lin.ln() + 0.03 * q.ln()).exp()
        } else {
            q
        };
        self.have_floor = true;
        self.floor_db = 10.0 * self.floor_lin.log10();
        let on = self.floor_lin * 10f64.powf(ON_DB / 10.0);
        let off = self.floor_lin * 10f64.powf(OFF_DB / 10.0);
        let mut busy = 0;
        for c in 0..self.n_ch {
            if self.decisions < WARMUP {
                continue;
            }
            let fq = self.freq(c);
            let off_hz = self.chan_off(c);
            let floor_lin = self.floor_lin;
            let t = self.t;
            let h = &mut self.ch[c];
            let above = if h.busy { p[c] > off } else { p[c] > on };
            if above {
                h.on += 1;
                h.off = 0;
            } else {
                h.off += 1;
                h.on = 0;
            }
            let over = 10.0 * (p[c] / floor_lin).log10();
            if !h.busy && h.on >= ON_COUNT {
                h.busy = true;
                h.start = t - ON_COUNT as f64 * dt;
                h.peak_over = over;
                h.busy_sec += ON_COUNT as f64 * dt;
            } else if h.busy {
                if above {
                    h.busy_sec += dt;
                    h.peak_over = h.peak_over.max(over);
                } else if h.off >= OFF_COUNT {
                    h.busy = false;
                    // the idle decisions counted while waiting
                    h.busy_sec -= (OFF_COUNT - 1) as f64 * dt;
                    let len = t - h.start - OFF_COUNT as f64 * dt;
                    h.events += 1;
                    h.longest = h.longest.max(len);
                    if len >= MIN_LOG_SEC {
                        out.row_at(
                            "Activity",
                            fq,
                            format!("busy {:.2} s, {:.1} dB over the floor", len, h.peak_over),
                            (10.0 * p[c].log10()) as f32,
                            off_hz,
                        );
                    }
                } else {
                    h.busy_sec += dt;
                }
            }
            if h.busy {
                busy += 1;
            }
        }
        if busy > 0 {
            out.good(0.0, 0.0);
        } else {
            out.energy();
        }
    }
}

impl Decoder for OccupancyDec {
    fn configure(&mut self, fs: f64) -> bool {
        if !(fs > 0.0) {
            return false;
        }
        self.fs = fs;
        self.bin_hz = fs / FFT as f64;
        self.ch_bins = ((CHAN_HZ / self.bin_hz).round() as usize).max(2);
        self.n_ch = ((2.0 * EDGE * FFT as f64 / self.ch_bins as f64).floor() as usize).max(1);
        if self.n_ch < 3 {
            return false;
        }
        let (nc, cb) = (self.n_ch as i64, self.ch_bins as i64);
        self.map = (0..FFT)
            .map(|k| {
                let j = if k < FFT / 2 {
                    k as i64
                } else {
                    k as i64 - FFT as i64
                };
                if (-1..=1).contains(&j) {
                    // the radio's own DC spike
                    return -1;
                }
                let c = ((j as f64 + (nc * cb) as f64 / 2.0) / cb as f64).floor() as i64;
                if (0..nc).contains(&c) { c as i32 } else { -1 }
            })
            .collect();
        self.cnt = vec![0; self.n_ch];
        for &m in &self.map {
            if m >= 0 {
                self.cnt[m as usize] += 1;
            }
        }
        self.win = hann(FFT);
        self.frames = ((DECISION_SEC * fs / FFT as f64).round() as usize).max(1);
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.ch = vec![Chan::default(); self.n_ch];
        self.acc = vec![0.0; self.n_ch];
        self.fill = 0;
        self.t = 0.0;
        self.decisions = 0;
        self.floor_lin = 0.0;
        self.floor_db = -120.0;
        self.have_floor = false;
        self.buf.clear();
    }
    fn set_center_hz(&mut self, hz: f64) {
        self.centre = hz;
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &v in x {
            self.buf.push(v);
            if self.buf.len() == FFT {
                self.frame(out);
                self.buf.clear();
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        if self.decisions < WARMUP {
            t.headline = "measuring the noise floor".into();
            return;
        }
        let busy = self.ch.iter().filter(|c| c.busy).count();
        let occ: f64 = self.ch.iter().map(|c| c.busy_sec).sum();
        let el = self.t;
        let band_occ = if el > 0.0 {
            100.0 * occ / (el * self.n_ch as f64)
        } else {
            0.0
        };
        t.headline = format!(
            "{} of {} channels busy now, band occupancy {:.1} % over {:.0} s",
            busy, self.n_ch, band_occ, el
        );
        t.fact(
            "channels",
            format!(
                "{} of {:.1} kHz over {:.3} MHz",
                self.n_ch,
                self.ch_bins as f64 * self.bin_hz / 1000.0,
                (self.n_ch * self.ch_bins) as f64 * self.bin_hz / 1e6
            ),
        );
        t.fact(
            "noise floor",
            format!(
                "{:.1} dB (relative, per bin); busy above +{:.0} dB",
                self.floor_db, ON_DB
            ),
        );
        t.fact("busy now", format!("{busy} channels"));
        t.fact("band occupancy", format!("{band_occ:.1} % of channel-time"));
        let mut idx: Vec<usize> = (0..self.n_ch).collect();
        idx.sort_by(|&a, &b| self.ch[b].busy_sec.total_cmp(&self.ch[a].busy_sec));
        for (r, &c) in idx.iter().take(5).enumerate() {
            let h = &self.ch[c];
            if h.busy_sec <= 0.0 {
                break;
            }
            t.fact(
                &format!("busiest {}", r + 1),
                format!(
                    "{}: busy {:.1} % of the time, {} transmissions, longest {:.1} s",
                    self.freq(c),
                    if el > 0.0 {
                        100.0 * h.busy_sec / el
                    } else {
                        0.0
                    },
                    h.events,
                    h.longest
                ),
            );
        }
        if el > 0.0 {
            let mut p = Plot::new(
                "Duty cycle per channel",
                "kHz from the centre",
                "percent busy",
            );
            p.add(
                "",
                (0..self.n_ch)
                    .map(|c| (self.chan_off(c) / 1000.0, 100.0 * self.ch[c].busy_sec / el))
                    .collect(),
            );
            t.plots.push(p);
        }
    }
}

pub fn receiver_at(fs: f64) -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Measure,
        fs,
        Box::new(OccupancyDec::new()),
    ))
}

pub fn receiver() -> Box<dyn Receiver> {
    receiver_at(RATE)
}

/// One keyed signal: a band of `bw` Hz at `offset` Hz, `snr` dB over the noise in its band, on for `on` s every `period` s
/// starting at `start` s.
#[derive(Clone, Copy)]
pub struct Tx {
    pub offset: f64,
    pub bw: f64,
    pub snr: f64,
    pub start: f64,
    pub on: f64,
    pub period: f64,
}

/// White noise of power 1 with keyed signals.
pub fn occ_gen(fs: f64, txs: &[Tx], seed: u64) -> Box<dyn Generator> {
    let mut r = Rng::new(seed);
    let mut srcs: Vec<(Tx, BandNoise)> = txs
        .iter()
        .enumerate()
        .map(|(i, tx)| {
            let p = 10f64.powf(tx.snr / 10.0) * tx.bw / fs;
            (
                *tx,
                BandNoise::new(fs, tx.bw, tx.offset, p, seed + 1 + i as u64),
            )
        })
        .collect();
    let mut n = 0u64;
    Box::new(FnGen {
        id: ID,
        f: move || {
            let t = n as f64 / fs;
            n += 1;
            let mut v = r.cnoise(0.5f64.sqrt());
            for (tx, s) in srcs.iter_mut() {
                let x = s.sample();
                if t >= tx.start && (t - tx.start) % tx.period < tx.on {
                    v += x;
                }
            }
            v * 0.01
        },
    })
}

pub fn generator() -> Box<dyn Generator> {
    occ_gen(
        RATE,
        &[
            Tx {
                offset: 200_000.0,
                bw: 12_000.0,
                snr: 20.0,
                start: 0.5,
                on: 1.0,
                period: 3.0,
            },
            Tx {
                offset: -450_000.0,
                bw: 16_000.0,
                snr: 15.0,
                start: 1.0,
                on: 0.2,
                period: 0.7,
            },
        ],
        1,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    const FS: f64 = 500_000.0;

    #[test]
    fn transmissions_duty_and_floor() {
        // channels of 24.9 kHz: 18 of them; the signals sit in the middle of channels 13 and 4
        let mut rx = receiver_at(FS);
        rx.set_tuning(145e6, 0.0);
        let c13 = (13.0 - 9.0 + 0.5) * 102.0 * FS / 2048.0;
        let c4 = (4.0 - 9.0 + 0.5) * 102.0 * FS / 2048.0;
        let mut g = occ_gen(
            FS,
            &[
                Tx {
                    offset: c13,
                    bw: 12_000.0,
                    snr: 15.0,
                    start: 1.0,
                    on: 1.0,
                    period: 2.5,
                },
                Tx {
                    offset: c4,
                    bw: 8_000.0,
                    snr: 12.0,
                    start: 1.2,
                    on: 0.3,
                    period: 1.0,
                },
            ],
            1,
        );
        let o = run_gen(rx.as_mut(), g.as_mut(), (FS * 10.0) as usize, 8192);
        let ev = events(&o);
        let a: Vec<&String> = ev
            .iter()
            .filter(|e| e.contains("busy 0.9") || e.contains("busy 1.0"))
            .collect();
        let b: Vec<&String> = ev
            .iter()
            .filter(|e| e.contains("busy 0.2") || e.contains("busy 0.3"))
            .collect();
        assert_eq!(a.len(), 4, "{ev:?}");
        assert!(b.len() >= 8, "{ev:?}");
        assert_eq!(a.len() + b.len(), ev.len(), "{ev:?}");
        assert!(
            a[0].starts_with(&format!("Activity {:.4} MHz", (145e6 + c13) / 1e6)),
            "{ev:?}"
        );
        let b1 = fact(&o, "busiest 1");
        assert!(b1.contains("% of the time, 4 transmissions"), "{b1}");
        assert!(o.images.iter().any(|i| i.key == "occupancy-plot0"));
    }

    #[test]
    fn noise_only() {
        let mut r = Rng::new(9);
        let mut g = FnGen {
            id: ID,
            f: move || r.cnoise(0.05),
        };
        let o = run_gen(receiver_at(FS).as_mut(), &mut g, (FS * 6.0) as usize, 8192);
        assert!(o.text.is_empty(), "{:?}", o.text);
        assert!(
            status_text(&o).starts_with("0 of 18 channels busy"),
            "{}",
            status_text(&o)
        );
    }

    #[test]
    fn blocks_and_robust() {
        let fs = 200_000.0;
        let mut g = occ_gen(
            fs,
            &[Tx {
                offset: 30_000.0,
                bw: 10_000.0,
                snr: 15.0,
                start: 0.8,
                on: 0.4,
                period: 0.8,
            }],
            3,
        );
        let x = gen_samples(g.as_mut(), (fs * 3.0) as usize);
        let a = run(receiver_at(fs).as_mut(), &x, 1);
        let b = run(receiver_at(fs).as_mut(), &x, 37);
        let c = run(receiver_at(fs).as_mut(), &x, 4096);
        assert!(a.text.len() >= 2);
        assert_eq!(events(&a), events(&b));
        assert_eq!(events(&a), events(&c));
        robustness(receiver(), RATE);
    }
}
