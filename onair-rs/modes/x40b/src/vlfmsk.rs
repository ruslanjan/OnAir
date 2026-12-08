// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! VLF MSK transmitter monitor, 10 - 30 kHz naval stations (port of `core/src/x40/x40_vlfmsk.cpp` and
//! `x40_msk_station.h`). Squaring an MSK signal gives two lines whose spacing is the bit rate and whose middle is twice the
//! carrier. Every 4 s: the carrier offset, the bit rate (compared with 50 - 300 bit/s), the level, on / off air; a station
//! going on, off or changing rate is logged (two reports of hysteresis). A list of public carrier frequencies names the
//! likely station within 60 Hz (a hint). The traffic is encrypted: nothing is decoded.

use crate::common::*;
use onair_core::{Generator, ModeId, Receiver};
use std::collections::HashMap;

pub const ID: ModeId = ModeId("vlf_msk");
pub const RATE: f64 = 8_000.0;

const WORK: f64 = 4_000.0;
const CUT: f64 = 1_700.0;
const REPORT_SEC: f64 = 4.0;
const NFFT: usize = 4096;

const STATIONS: &[(f64, &str)] = &[
    (24.0, "NAA, Cutler, USA"),
    (24.8, "NLK, Jim Creek, USA"),
    (25.2, "NML, LaMoure, USA"),
    (21.4, "NPM, Lualualei, USA"),
    (19.8, "NWC, Exmouth, Australia"),
    (18.3, "HWU, Rosnay, France"),
    (22.1, "GQD, Anthorn, UK"),
    (23.4, "DHO38, Rhauderfehn, Germany"),
    (20.27, "ICV, Tavolara, Italy"),
    (22.2, "JJI, Ebino, Japan"),
];

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum EvKind {
    None,
    On,
    Off,
    RateChanged,
}

#[derive(Default, Clone)]
struct Station {
    on: bool,
    on_cnt: u32,
    off_cnt: u32,
    rate_cnt: u32,
    rate: f64,
}

/// Per-station on / off / rate state with two reports of hysteresis and 8 % rate tolerance.
#[derive(Default)]
struct Tracker {
    st: HashMap<String, Station>,
}

impl Tracker {
    fn update(&mut self, key: &str, present: bool, rate: f64) -> (EvKind, f64) {
        if self.st.len() > 64 && !self.st.contains_key(key) {
            self.st.retain(|_, s| s.on);
        }
        let s = self.st.entry(key.to_owned()).or_default();
        if !s.on {
            if !present {
                s.on_cnt = 0;
                return (EvKind::None, 0.0);
            }
            s.on_cnt += 1;
            if s.on_cnt < 2 {
                return (EvKind::None, 0.0);
            }
            *s = Station {
                on: true,
                rate,
                ..Default::default()
            };
            return (EvKind::On, rate);
        }
        if !present {
            s.on_cnt = 0;
            s.off_cnt += 1;
            if s.off_cnt < 2 {
                return (EvKind::None, 0.0);
            }
            *s = Station::default();
            return (EvKind::Off, 0.0);
        }
        s.off_cnt = 0;
        if rate <= 0.0 {
            s.rate_cnt = 0;
            return (EvKind::None, 0.0);
        }
        if s.rate <= 0.0 {
            s.rate = rate;
            s.rate_cnt = 0;
            return (EvKind::None, 0.0);
        }
        if (rate - s.rate).abs() <= 0.08 * s.rate {
            s.rate_cnt = 0;
            return (EvKind::None, 0.0);
        }
        s.rate_cnt += 1;
        if s.rate_cnt < 2 {
            return (EvKind::None, 0.0);
        }
        s.rate = rate;
        s.rate_cnt = 0;
        (EvKind::RateChanged, rate)
    }
}

#[derive(Default)]
pub struct MskDec {
    dec: Decimator,
    buf: Vec<C32>,
    win: Vec<f32>,
    acc: Vec<f64>,
    acc_x: Vec<f64>,
    segs: usize,
    n: u64,
    rate: f64,
    tuned_khz: f64,
    trk: Tracker,
    last_key: String,
    have: bool,
    on: bool,
    rate_bd: f64,
    fc_hz: f64,
    snr_db: f32,
    station: String,
    cls: String,
}

impl MskDec {
    pub fn new() -> Self {
        MskDec::default()
    }
    fn segment(&mut self) {
        let mut a = vec![C32::default(); NFFT];
        let mut b = vec![C32::default(); NFFT];
        for i in 0..NFFT {
            let v = self.buf[i] * self.win[i];
            a[i] = v * v;
            b[i] = v;
        }
        fftx(&mut a);
        fftx(&mut b);
        for k in 0..NFFT {
            self.acc[k] += a[k].norm_sqr() as f64;
            self.acc_x[k] += b[k].norm_sqr() as f64;
        }
        self.segs += 1;
    }
    fn station_near(&self, fc: f64) -> Option<&'static str> {
        if self.tuned_khz <= 0.0 {
            return None;
        }
        let abs_khz = self.tuned_khz + fc / 1000.0;
        STATIONS
            .iter()
            .filter(|s| (abs_khz - s.0).abs() < 0.06)
            .map(|s| s.1)
            .next_back()
    }
    fn report(&mut self, out: &mut Sink) {
        self.have = true;
        if self.segs < 3 {
            return;
        }
        let segs = self.segs as f64;
        let bin = self.rate / NFFT as f64;
        let mut s = self.acc_x.clone();
        s.sort_by(|a, b| a.total_cmp(b));
        let med = (s[NFFT / 2] / segs).max(1e-30);
        let total_sig: f64 = self.acc_x.iter().sum::<f64>() / segs;
        let noise_tot = med / 0.693 * NFFT as f64 * 0.9;
        let snr = 10.0 * (total_sig / noise_tot.max(1e-30) - 1.0).max(1e-6).log10();
        let q: Vec<f64> = self.acc.iter().map(|v| v / segs).collect();
        let mut qs = q.clone();
        qs.sort_by(|a, b| a.total_cmp(b));
        let qmed = qs[NFFT / 2].max(1e-30);
        let freq_of = |k: usize| {
            if k < NFFT / 2 {
                k as f64 * bin
            } else {
                (k as f64 - NFFT as f64) * bin
            }
        };
        let mut p1 = None;
        let mut v1 = 0.0;
        for k in 0..NFFT {
            if freq_of(k).abs() > 1200.0 {
                continue;
            }
            if q[k] > v1 {
                v1 = q[k];
                p1 = Some(k);
            }
        }
        let sig = p1.is_some() && v1 > 9.0 * qmed;
        let (mut rate, mut fc) = (0.0, 0.0);
        if let (true, Some(p1)) = (sig, p1) {
            let pos = |k: usize| {
                let l = q[(k + NFFT - 1) % NFFT];
                let c = q[k];
                let r = q[(k + 1) % NFFT];
                let den = l - 2.0 * c + r;
                let d = if den.abs() > 1e-30 {
                    0.5 * (l - r) / den
                } else {
                    0.0
                };
                freq_of(k) + d * bin
            };
            let mut p2 = None;
            let mut v2 = 0.0;
            for k in 0..NFFT {
                let f = freq_of(k);
                if f.abs() > 1200.0 {
                    continue;
                }
                let dist = (f - freq_of(p1)).abs();
                if !(20.0..=420.0).contains(&dist) {
                    continue;
                }
                if q[k] > v2 {
                    v2 = q[k];
                    p2 = Some(k);
                }
            }
            let f1 = pos(p1);
            match p2 {
                Some(p2) if v2 > 0.2 * v1 && v2 > 9.0 * qmed => {
                    let f2 = pos(p2);
                    rate = (f2 - f1).abs();
                    fc = (f1 + f2) / 4.0;
                }
                _ => fc = f1 / 2.0,
            }
        }
        let st = if sig { self.station_near(fc) } else { None };
        if sig {
            self.last_key = st.unwrap_or("carrier").to_owned();
        }
        let key = self.last_key.clone();
        let (ev, ev_rate) = self.trk.update(&key, sig, if sig { rate } else { 0.0 });
        match ev {
            EvKind::On => {
                self.on = true;
                self.rate_bd = rate;
                self.fc_hz = fc;
                self.log("on", rate, fc, snr, out);
            }
            EvKind::Off => {
                self.on = false;
                out.row("Transmitter", "off", "the signal has gone", self.snr_db);
            }
            EvKind::RateChanged => self.log("changed", ev_rate, fc, snr, out),
            EvKind::None => {}
        }
        if self.on && sig {
            self.fc_hz = fc;
            self.rate_bd = rate;
            self.snr_db = snr as f32;
            self.cls = if rate > 0.0 {
                let best = [50.0, 75.0, 100.0, 150.0, 200.0, 300.0]
                    .iter()
                    .copied()
                    .rfind(|r| (rate - r).abs() < 0.08 * r);
                match best {
                    Some(b) => format!("MSK {b:.0} bit/s"),
                    None => format!("MSK about {rate:.0} bit/s"),
                }
            } else {
                "carrier only".into()
            };
            self.station = st.unwrap_or("").to_owned();
            out.good(snr as f32, fc);
        }
        self.acc.iter_mut().for_each(|v| *v = 0.0);
        self.acc_x.iter_mut().for_each(|v| *v = 0.0);
        self.segs = 0;
    }
    fn log(&self, what: &str, rate: f64, fc: f64, snr: f64, out: &mut Sink) {
        let c = if rate > 0.0 {
            format!("{rate:.0} bit/s")
        } else {
            "carrier only".into()
        };
        let st = self
            .station_near(fc)
            .map(|s| format!(", near the listed frequency of {s}"))
            .unwrap_or_default();
        out.row(
            "Transmitter",
            what,
            format!(
                "{c}, carrier {fc:+.2} Hz from the tuned frequency, {snr:.1} dB over the noise{st}"
            ),
            snr as f32,
        );
    }
}

impl Decoder for MskDec {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK).floor() as usize).max(1);
        if !self.dec.configure(fs, d, CUT) {
            return false;
        }
        self.rate = self.dec.out_rate();
        self.win = (0..NFFT)
            .map(|i| {
                (0.5 - 0.5 * (2.0 * std::f64::consts::PI * i as f64 / NFFT as f64).cos()) as f32
            })
            .collect();
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.buf.clear();
        self.acc = vec![0.0; NFFT];
        self.acc_x = vec![0.0; NFFT];
        self.segs = 0;
        self.n = 0;
        self.have = false;
        self.on = false;
        self.rate_bd = 0.0;
        self.fc_hz = 0.0;
        self.snr_db = 0.0;
        self.station.clear();
        self.cls.clear();
        self.trk = Tracker::default();
        self.last_key = "carrier".into();
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            let Some(a) = self.dec.push(s) else { continue };
            self.buf.push(a);
            self.n += 1;
            if self.buf.len() == NFFT {
                self.segment();
                self.buf.drain(..NFFT / 2);
            }
            if self.n >= (REPORT_SEC * self.rate) as u64 {
                self.n = 0;
                self.report(out);
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        if !self.have {
            t.headline = "waiting for data".into();
            return;
        }
        t.headline = if self.on {
            format!(
                "{}, carrier {:+.1} Hz from the tuned frequency{}",
                self.cls,
                self.fc_hz,
                if self.station.is_empty() {
                    String::new()
                } else {
                    format!(", likely {}", self.station)
                }
            )
        } else {
            "no MSK signal".into()
        };
        t.fact(
            "state",
            if self.on {
                self.cls.clone()
            } else {
                "off air or too weak".into()
            },
        );
        if self.on {
            t.fact(
                "carrier",
                format!("{:+.2} Hz from the tuned frequency", self.fc_hz),
            );
            t.fact(
                "bit rate",
                if self.rate_bd > 0.0 {
                    format!(
                        "{:.1} bit/s (the two lines are {:.1} Hz apart)",
                        self.rate_bd, self.rate_bd
                    )
                } else {
                    "not modulated, or under 25 bit/s".into()
                },
            );
            t.fact("level over the noise", format!("{:.1} dB", self.snr_db));
            if !self.station.is_empty() {
                t.fact("carrier near the listed", self.station.clone());
            }
        }
    }
    fn set_center_hz(&mut self, hz: f64) {
        self.tuned_khz = if hz.is_finite() { hz / 1000.0 } else { 0.0 };
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(ID, Kind::Measure, RATE, Box::new(MskDec::new())))
}

/// MSK test signal: carrier `fc` Hz, random bits at `rate` bit/s, on from `from` to `to` s, `snr` dB over the noise in 2 kHz.
pub fn msk_signal(
    fs: f64,
    seconds: f64,
    fc: f64,
    rate: f64,
    drift: f64,
    snr: f64,
    from: f64,
    to: f64,
    seed: u64,
) -> Vec<C32> {
    let mut r = Rng::new(seed);
    let sigma = (10f64.powf(-snr / 10.0) * fs / 2000.0 / 2.0).sqrt();
    let mut ph = 0f64;
    let mut bit = 1.0;
    let mut next = 0.0;
    (0..(fs * seconds) as usize)
        .map(|i| {
            let t = i as f64 / fs;
            if t >= next {
                bit = if r.bit() == 1 { 1.0 } else { -1.0 };
                next += 1.0 / rate;
            }
            ph += 2.0 * std::f64::consts::PI * (fc + drift * t + bit * rate / 4.0) / fs;
            let a = if t >= from && t < to { 1.0 } else { 0.0 };
            C32::new((a * ph.cos()) as f32, (a * ph.sin()) as f32) + r.cnoise(sigma)
        })
        .collect()
}

pub fn generator() -> Box<dyn Generator> {
    // 200 bit/s: a whole number of bits and carrier cycles in the 8 s loop
    let x = msk_signal(RATE, 8.0, 50.0, 200.0, 0.0, 200.0, 0.0, 1e9, 1);
    Box::new(LoopGen::new(
        ID,
        x,
        (10f64.powf(-1.2) * RATE / 2000.0 / 2.0).sqrt(),
        2,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    fn go(x: &[C32], centre: f64) -> onair_core::RxOutput {
        let mut rx = receiver();
        rx.set_tuning(centre, 0.0);
        run(rx.as_mut(), x, 4096)
    }

    #[test]
    fn rates_and_carrier() {
        for rate in [50.0, 100.0, 200.0, 300.0] {
            for fc in [0.0, 140.0, -260.0] {
                let drift = if fc == 0.0 { 0.5 } else { 0.0 };
                let x = msk_signal(RATE, 40.0, fc, rate, drift, 12.0, 0.0, 1e9, 1);
                let o = go(&x, 0.0);
                let want = fc + drift * 34.0;
                assert!(
                    fact(&o, "state").starts_with("MSK"),
                    "{rate} {fc}: {}",
                    fact(&o, "state")
                );
                assert!(
                    (fact_num(&o, "bit rate") - rate).abs() < 2.5,
                    "{}",
                    fact(&o, "bit rate")
                );
                assert!(
                    (fact_num(&o, "carrier") - want).abs() < 4.0,
                    "{} want {want}",
                    fact(&o, "carrier")
                );
            }
        }
    }

    #[test]
    fn on_off_change_and_hint() {
        let x = msk_signal(RATE, 48.0, 0.0, 200.0, 0.0, 12.0, 8.0, 32.0, 1);
        let o = go(&x, 0.0);
        let ev = events(&o);
        assert_eq!(
            ev.iter().filter(|e| e.contains(" on:")).count(),
            1,
            "{ev:?}"
        );
        assert_eq!(
            ev.iter().filter(|e| e.contains(" off:")).count(),
            1,
            "{ev:?}"
        );
        let mut a = msk_signal(RATE, 24.0, 0.0, 50.0, 0.0, 12.0, 0.0, 24.0, 1);
        a.extend(msk_signal(RATE, 24.0, 0.0, 100.0, 0.0, 12.0, 0.0, 1e9, 2));
        let ev = events(&go(&a, 0.0));
        assert_eq!(
            ev.iter().filter(|e| e.contains(" changed:")).count(),
            1,
            "{ev:?}"
        );
        let x = msk_signal(RATE, 40.0, 30.0, 200.0, 0.0, 12.0, 0.0, 1e9, 1);
        assert!(fact(&go(&x, 24_000.0), "carrier near the listed").contains("NAA"));
        assert!(fact(&go(&x, 25_000.0), "carrier near the listed").is_empty());
    }

    #[test]
    fn noise_threshold_and_false() {
        // 3 dB over the noise in 2 kHz still reads 200 bit/s
        let x = msk_signal(RATE, 40.0, 0.0, 200.0, 0.0, 3.0, 0.0, 1e9, 3);
        let o = go(&x, 0.0);
        assert_eq!(fact(&o, "state"), "MSK 200 bit/s");
        for seed in 0..8 {
            let z = msk_signal(RATE, 40.0, 0.0, 200.0, 0.0, 0.0, 0.0, 0.0, 50 + seed);
            let o = go(&z, 0.0);
            assert!(
                !events(&o).iter().any(|e| e.contains(" on:")),
                "{:?}",
                events(&o)
            );
        }
        let mut g = generator();
        let x = gen_samples(g.as_mut(), (RATE * 20.0) as usize);
        let a = run(receiver().as_mut(), &x, 1);
        let b = run(receiver().as_mut(), &x, 37);
        assert_eq!(fact(&a, "state"), "MSK 200 bit/s");
        assert_eq!(events(&a), events(&b));
        robustness(receiver(), RATE);
    }
}
