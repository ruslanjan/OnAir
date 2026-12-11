// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Telephone-style FSK modems as audio tones in a single-sideband channel (port of `core/src/x40/x40_fskmodem.cpp` and
//! `fskmodem_cfg.h`): Bell 103 originate / answer and V.21 channels 1 / 2 (300 baud), V.23 mode 2 and Bell 202 (1200 baud),
//! or a custom baud rate and shift (setting). Bursts of tone energy (32 ms frames, 3 times the floor) are analysed: the
//! sideband from a Welch spectrum, each standard is tried with a dial error of ±40 Hz (10 Hz steps, then refined to 2 Hz);
//! a matched correlator per tone gives mark minus space, each start bit is found as a crossing, 8 data bits and the stop
//! bit are read at their centres. The standard with the most tone energy in valid bytes wins (at least 4 bytes, at most
//! 15 % framing errors). One row per burst with the bytes in hex and ASCII. The meaning of the bytes is not known.

use crate::common::*;
use rusty_air_sdr_core::{Error, Generator, ModeId, Param, ParamKind, Receiver, Result};
use std::collections::VecDeque;
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("fsk_modem");
pub const RATE: f64 = 8_000.0;

const WORK: f64 = 8_000.0;
const CUT: f64 = 3_400.0;
const FRAME: usize = 256;

#[derive(Clone)]
struct Std {
    name: String,
    mark: f64,
    space: f64,
    baud: f64,
}

/// (name, mark Hz, space Hz, baud)
pub const STANDARDS: [(&str, f64, f64, f64); 6] = [
    ("Bell 103 originate, 300 baud", 1270.0, 1070.0, 300.0),
    ("Bell 103 answer, 300 baud", 2225.0, 2025.0, 300.0),
    ("V.21 channel 1, 300 baud", 980.0, 1180.0, 300.0),
    ("V.21 channel 2, 300 baud", 1650.0, 1850.0, 300.0),
    ("V.23 mode 2, 1200 baud", 1300.0, 2100.0, 1200.0),
    ("Bell 202, 1200 baud", 1200.0, 2200.0, 1200.0),
];

#[derive(Clone, Default)]
struct Res {
    ok: bool,
    negative: bool,
    std: String,
    mark: f64,
    space: f64,
    offset: f64,
    dur: f64,
    nbytes: usize,
    frame_err: i32,
}

#[derive(Default, Clone)]
struct Trial {
    bytes: Vec<u8>,
    ferr: i32,
    decisive: f64,
    cap: f64,
}

pub struct ModemDec {
    dec: Decimator,
    rate: f64,
    bin_hz: f64,
    n_msg: u32,
    on_cnt: u32,
    off_cnt: u32,
    skip: usize,
    have: bool,
    in_burst: bool,
    win: Vec<f32>,
    fr: Vec<C32>,
    burst: Vec<C32>,
    prev_fr: Vec<C32>,
    hist: VecDeque<f32>,
    res: Res,
    custom: bool,
    custom_baud: f64,
    custom_shift: f64,
}

impl Default for ModemDec {
    fn default() -> Self {
        ModemDec {
            dec: Decimator::default(),
            rate: 1.0,
            bin_hz: 1.0,
            n_msg: 0,
            on_cnt: 0,
            off_cnt: 0,
            skip: 0,
            have: false,
            in_burst: false,
            win: Vec::new(),
            fr: Vec::new(),
            burst: Vec::new(),
            prev_fr: Vec::new(),
            hist: VecDeque::new(),
            res: Res::default(),
            custom: false,
            custom_baud: 600.0,
            custom_shift: 400.0,
        }
    }
}

impl ModemDec {
    pub fn new() -> Self {
        ModemDec::default()
    }
    fn frame(&mut self, out: &mut Sink) {
        self.have = true;
        let mut a: Vec<C32> = self.fr.iter().zip(&self.win).map(|(v, w)| v * w).collect();
        fftx(&mut a);
        let mut pb = 0f64;
        for k in 0..FRAME {
            let f = (if k < FRAME / 2 {
                k as f64
            } else {
                k as f64 - FRAME as f64
            } * self.bin_hz)
                .abs();
            if (350.0..=2800.0).contains(&f) {
                pb += a[k].norm_sqr() as f64;
            }
        }
        self.hist.push_back(pb as f32);
        if self.hist.len() > (10.0 * self.rate / FRAME as f64) as usize {
            self.hist.pop_front();
        }
        let mut s: Vec<f32> = self.hist.iter().copied().collect();
        let k = s.len() / 5;
        s.select_nth_unstable_by(k, |a, b| a.total_cmp(b));
        let floor = (s[k] as f64).max(1e-12);
        let on = pb > 3.0 * floor;
        let off = pb < 1.8 * floor;
        if !self.in_burst {
            if on {
                self.on_cnt += 1;
                if self.on_cnt >= 3 {
                    self.in_burst = true;
                    self.burst.clear();
                    self.burst.extend_from_slice(&self.prev_fr);
                    self.off_cnt = 0;
                }
            } else {
                self.on_cnt = 0;
            }
        }
        if self.in_burst {
            self.burst.extend_from_slice(&self.fr);
            if off {
                self.off_cnt += 1;
                if self.off_cnt >= 6 {
                    self.end_burst(out);
                }
            } else {
                self.off_cnt = 0;
            }
            if self.burst.len() > (25.0 * self.rate) as usize {
                self.end_burst(out);
            }
        } else {
            self.prev_fr.extend_from_slice(&self.fr);
            if self.prev_fr.len() > 3 * FRAME {
                let d = self.prev_fr.len() - 3 * FRAME;
                self.prev_fr.drain(..d);
            }
            if off {
                out.energy();
            }
        }
    }
    fn end_burst(&mut self, out: &mut Sink) {
        self.in_burst = false;
        self.on_cnt = 0;
        self.off_cnt = 0;
        let b = std::mem::take(&mut self.burst);
        let dur = b.len() as f64 / self.rate;
        if dur < 0.2 {
            return;
        }
        self.analyse(&b, dur, out);
    }
}
impl Decoder for ModemDec {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK).floor() as usize).max(1);
        if !self.dec.configure(fs, d, CUT.min(0.45 * fs / d as f64)) {
            return false;
        }
        self.rate = self.dec.out_rate();
        self.bin_hz = self.rate / FRAME as f64;
        self.win = (0..FRAME)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * i as f64 / FRAME as f64).cos()) as f32)
            .collect();
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.fr.clear();
        self.hist.clear();
        self.in_burst = false;
        self.burst.clear();
        self.on_cnt = 0;
        self.off_cnt = 0;
        self.n_msg = 0;
        self.skip = (0.3 * self.rate) as usize;
        self.have = false;
        self.res = Res::default();
        self.prev_fr.clear();
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            let Some(a) = self.dec.push(s) else { continue };
            if self.skip > 0 {
                self.skip -= 1;
                continue;
            }
            self.fr.push(a);
            if self.fr.len() >= FRAME {
                self.frame(out);
                self.fr.clear();
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        if !self.have {
            t.headline = "waiting for data".into();
            return;
        }
        let r = &self.res;
        if !r.ok {
            t.headline = if self.n_msg > 0 {
                format!("{} message(s) so far", self.n_msg)
            } else {
                "no FSK modem signal yet".into()
            };
            return;
        }
        t.headline = format!("{}: {} bytes", r.std, r.nbytes);
        t.fact("standard", r.std.clone());
        t.fact(
            "tones (mark / space)",
            format!(
                "{:.1} / {:.1} Hz, {} sideband, offset {:+.0} Hz",
                r.mark,
                r.space,
                if r.negative { "lower" } else { "upper" },
                r.offset
            ),
        );
        t.fact(
            "last message",
            format!(
                "{} bytes, {} framing errors, {:.1} s",
                r.nbytes, r.frame_err, r.dur
            ),
        );
        t.fact("messages", self.n_msg.to_string());
    }
    fn params(&self) -> Vec<Param> {
        vec![
            Param::new(
                "standard",
                "Standards tried",
                if self.custom { "custom" } else { "presets" },
                ParamKind::Choice(vec!["presets".into(), "custom".into()]),
            ),
            Param::new(
                "custom_baud",
                "Custom baud rate",
                self.custom_baud,
                ParamKind::Float {
                    min: 10.0,
                    max: 9600.0,
                },
            ),
            Param::new(
                "custom_shift",
                "Custom shift (Hz, tones around 1700 Hz)",
                self.custom_shift,
                ParamKind::Float {
                    min: 10.0,
                    max: 2000.0,
                },
            ),
        ]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let bad = || Error::Unsupported(format!("bad value \"{value}\" for \"{key}\""));
        match key {
            "standard" => {
                self.custom = match value.trim() {
                    "presets" => false,
                    "custom" => true,
                    _ => return Err(bad()),
                }
            }
            "custom_baud" | "custom_shift" => {
                let v: f64 = value.trim().parse().map_err(|_| bad())?;
                let (lo, hi) = if key == "custom_baud" {
                    (10.0, 9600.0)
                } else {
                    (10.0, 2000.0)
                };
                if !(lo..=hi).contains(&v) {
                    return Err(bad());
                }
                if key == "custom_baud" {
                    self.custom_baud = v;
                } else {
                    self.custom_shift = v;
                }
            }
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        Ok(())
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Decoder,
        RATE,
        Box::new(ModemDec::new()),
    ))
}

mod analyse;
mod generator;
pub use generator::*;

#[cfg(test)]
mod tests;
