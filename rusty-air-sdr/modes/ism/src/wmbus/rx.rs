// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Wireless M-Bus receiver: every channel of the plan that fits in the input is mixed down and integrated to its working rate
//! (400 kHz for S1 and T1 / C1, 48 kHz for R2 and N), filtered by two biquads, and FM-demodulated; each mode of a channel has
//! its own chip clock (a zero-crossing loop), sync search, symbol decoder (Manchester, 3-of-6 or NRZ) and byte assembly up to
//! the length of the L field; then the block CRCs and the records. Port of core/src/wmbus/wmbus_live.cpp without the AES
//! decryption (it needs the key store) and the frame log / trace views.

use super::proto::{self, ChannelDef, Coding, Phy};
use crate::util::{Ddc, lowpass};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use std::f64::consts::PI;

const DEV_MAX: usize = 64;
const MAX_FRAME: usize = 300;

#[derive(Clone, Copy, Debug, Default)]
struct Biquad {
    b0: f64,
    b1: f64,
    b2: f64,
    a1: f64,
    a2: f64,
}

impl Biquad {
    fn lowpass(fc: f64, fs: f64, q: f64) -> Biquad {
        let w = 2.0 * PI * fc / fs;
        let (c, al) = (w.cos(), w.sin() / (2.0 * q));
        let a0 = 1.0 + al;
        Biquad {
            b0: (1.0 - c) / 2.0 / a0,
            b1: (1.0 - c) / a0,
            b2: (1.0 - c) / 2.0 / a0,
            a1: -2.0 * c / a0,
            a2: (1.0 - al) / a0,
        }
    }
    fn run(&self, s: &mut [f64; 2], x: f64) -> f64 {
        let y = self.b0 * x + s[0];
        s[0] = self.b1 * x - self.a1 * y + s[1];
        s[1] = self.b2 * x - self.a2 * y;
        y
    }
}

/// One chip demodulator: clock recovery, sync search and byte assembly for one mode of one channel.
#[derive(Clone, Debug)]
struct Chip {
    phy: Phy,
    /// T1 and C1 share the sync word: the format marker tells them apart.
    tc: bool,
    sps: f64,
    phase: f64,
    acc_sum: f64,
    acc_n: u32,
    prev_slice: bool,
    sh: u64,
    seen: u32,
    collecting: bool,
    invert: bool,
    coding: Coding,
    format_b: bool,
    pend: Vec<(u8, f32)>,
    decided: bool,
    chip_idx: u32,
    sym_acc: u32,
    nib: Option<u8>,
    man_prev: Option<(u8, f32)>,
    sym_soft: [f32; 6],
    sym_n: u32,
    bad_sym: u32,
    bytes: Vec<u8>,
    need: usize,
    rssi: f32,
    cfo_hz: f64,
}

/// A complete frame, waiting for the check.
struct Done {
    chan: usize,
    phy: Phy,
    format_b: bool,
    bytes: Vec<u8>,
    rssi: f32,
    snr: f32,
    cfo_hz: f64,
}

#[derive(Clone, Debug)]
struct Chan {
    def: ChannelDef,
    ddc: Ddc,
    tmp: Vec<Complex32>,
    k: u64,
    bq: [Biquad; 2],
    si: [[f64; 2]; 2],
    sq: [[f64; 2]; 2],
    prev: Option<(f64, f64)>,
    dc: f64,
    dc_alpha: f64,
    p_slow: f64,
    p_fast: f64,
    fast_alpha: f64,
    noise: f64,
    n_coll: i32,
    chips: Vec<Chip>,
    frames: u64,
    bad: u64,
    norm: f64,
}

#[derive(Clone, Debug)]
struct Meter {
    mfr: String,
    id: String,
    typ: &'static str,
    version: u8,
    phy: Phy,
    count: u64,
    last_sec: f64,
    rssi: f32,
    encrypted: bool,
    status: String,
    last: String,
}

fn pop(x: u64) -> u32 {
    x.count_ones()
}

fn to_db(p: f64) -> f32 {
    if p > 1e-20 {
        (10.0 * p.log10()) as f32
    } else {
        -200.0
    }
}

pub struct WmbusReceiver {
    mode: ModeId,
    rate: f64,
    centre: f64,
    chans: Vec<Chan>,
    n_in: u64,
    done: Vec<Done>,
    meters: Vec<Meter>,
    ok: u64,
    bad: u64,
    enc: u64,
    syncs: u64,
    false_syncs: u64,
    last_good: f64,
    level_db: f32,
    snr_db: Option<f32>,
    changed: bool,
}

impl WmbusReceiver {
    pub fn new(mode: ModeId, rate: f64) -> WmbusReceiver {
        let mut r = WmbusReceiver {
            mode,
            rate,
            centre: super::DEFAULT_HZ,
            chans: Vec::new(),
            n_in: 0,
            done: Vec::new(),
            meters: Vec::new(),
            ok: 0,
            bad: 0,
            enc: 0,
            syncs: 0,
            false_syncs: 0,
            last_good: -1e9,
            level_db: -200.0,
            snr_db: None,
            changed: true,
        };
        r.rebuild();
        r
    }

    fn now(&self) -> f64 {
        self.n_in as f64 / self.rate
    }
}
impl Receiver for WmbusReceiver {
    fn mode(&self) -> ModeId {
        self.mode
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() || self.chans.is_empty() {
            return;
        }
        let nch = self.chans.len();
        for &x in iq {
            self.n_in += 1;
            for ci in 0..nch {
                let (before, rest) = self.chans.split_at_mut(ci);
                let Some((c, after)) = rest.split_first_mut() else {
                    continue;
                };
                c.tmp.clear();
                c.ddc.process(&[x], &mut c.tmp);
                if let Some(&y) = c.tmp.first() {
                    let neighbour_p = if c.def.wide {
                        0.0
                    } else {
                        before
                            .iter()
                            .chain(after.iter())
                            .filter(|o| !o.def.wide && (o.def.freq_hz - c.def.freq_hz).abs() < 15e3)
                            .map(|o| o.p_fast)
                            .fold(0.0, f64::max)
                    };
                    let mut ctx = Ctx {
                        done: &mut self.done,
                        syncs: &mut self.syncs,
                        false_syncs: &mut self.false_syncs,
                        chan: ci,
                        neighbour_p,
                    };
                    sample_out(c, &mut ctx, y.re as f64, y.im as f64);
                }
            }
            if !self.done.is_empty() {
                self.finish(out);
            }
        }
        if self.changed {
            self.changed = false;
            self.tables(out);
        }
    }

    fn status(&self) -> RxStatus {
        let best = self
            .chans
            .iter()
            .max_by(|a, b| a.p_slow.total_cmp(&b.p_slow));
        let level = best.map_or(-200.0, |c| to_db(c.p_slow));
        let chans = self
            .chans
            .iter()
            .map(|c| format!("{:.3}", c.def.freq_hz / 1e6))
            .collect::<Vec<_>>()
            .join(", ");
        RxStatus {
            locked: self.now() - self.last_good < 10.0,
            level_db: if self.ok > 0 { self.level_db } else { level },
            snr_db: self.snr_db,
            text: format!(
                "{} MHz; {} frames, {} CRC failed, {} encrypted, {} syncs, {} meters",
                if chans.is_empty() {
                    "no channel in the band".to_owned()
                } else {
                    chans
                },
                self.ok,
                self.bad,
                self.enc,
                self.syncs,
                self.meters.len()
            ),
            decodes: self.ok,
        }
    }

    fn reset(&mut self) {
        self.rebuild();
    }

    fn params(&self) -> Vec<Param> {
        vec![Param::bool("clear", "Clear the meter list", false)]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "clear" => match value {
                "true" => {
                    self.meters.clear();
                    self.ok = 0;
                    self.bad = 0;
                    self.enc = 0;
                    self.syncs = 0;
                    self.false_syncs = 0;
                    self.changed = true;
                    Ok(())
                }
                "false" => Ok(()),
                _ => Err(Error::Format(format!("\"{value}\": not true or false"))),
            },
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        let c = center + offset;
        let c = if c.is_finite() && c > 0.0 {
            c
        } else {
            super::DEFAULT_HZ
        };
        if c != self.centre {
            self.centre = c;
            self.rebuild();
        }
    }
}

mod chip;
mod frames;
use chip::*;
