// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! NFC / RFID physical layer and receiver. Reader (PCD) frames: the field envelope is tracked and a pause is a sharp dip; Type A
//! pauses sit on a half-etu grid (modified Miller), ISO/IEC 15693 pauses are sparse (1 of 4 pulse position). Tag (PICC)
//! answers: the 847.5 kHz (14443) or 423.75 kHz (15693) subcarrier is mixed down, low-passed and Manchester-decoded. Then the
//! protocol layer, a tag table and NDEF. Receive only. Port of core/src/nfc/nfc_rx.cpp and nfc_engine.cpp.

use super::proto::{self, AKind};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use std::f64::consts::PI;

pub const FC: f64 = 13.56e6;
/// Type A / B load-modulation subcarrier.
pub const SUB_A: f64 = FC / 16.0;
/// ISO 15693 single subcarrier.
pub const SUB_V: f64 = FC / 32.0;
/// One bit (elementary time unit), seconds.
pub const ETU: f64 = 128.0 / FC;

/// A gap of this many etu ends a burst (more than an ISO 15693 Manchester gap).
const IDLE_ETU: f64 = 6.0;
/// The same for an ISO 15693 reader frame (pauses up to 14 etu apart).
const IDLE_ETU_SPARSE: f64 = 18.0;
/// Below this the carrier is not there.
const MIN_FIELD: f32 = 0.003;
/// Envelope below this fraction of the field: a pause.
const PAUSE_FRAC: f32 = 0.4;
const TAG_MAX: usize = 64;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Proto {
    TypeA,
    V15693,
}

/// One recovered frame as bytes, before the protocol layer names it.
#[derive(Clone, Debug, PartialEq)]
pub struct RawFrame {
    pub proto: Proto,
    pub from_reader: bool,
    pub bits: usize,
    pub parity_ok: bool,
    pub bytes: Vec<u8>,
    pub time_sec: f64,
    pub level_db: f32,
}

/// The streaming demodulator: bursts of activity (a pause or a subcarrier) are captured and decoded when they end.
#[derive(Clone, Debug)]
pub struct Demod {
    fs: f64,
    field: f64,
    noise_a: f64,
    noise_v: f64,
    ph_a: f64,
    ph_v: f64,
    lp_a: [Complex32; 3],
    lp_v: [Complex32; 3],
    alpha_a: f32,
    alpha_v: f32,
    env: Vec<f32>,
    sub_a: Vec<f32>,
    sub_v: Vec<f32>,
    in_burst: bool,
    idle_run: usize,
    burst_time: f64,
    n: u64,
    /// Pauses in this burst: the count, where the first started, whether the samples before were a pause, and whether
    /// they are sparse (ISO 15693 pulse position: up to 14 etu apart, so the burst must wait longer before it ends).
    pauses: u32,
    first_pause: usize,
    was_pause: bool,
    sparse: bool,
}

impl Demod {
    pub fn new(fs: f64) -> Demod {
        let a = |fc: f64| (1.0 - (-2.0 * PI * fc / fs).exp()) as f32;
        Demod {
            fs,
            field: 0.0,
            noise_a: 0.0,
            noise_v: 0.0,
            ph_a: 0.0,
            ph_v: 0.0,
            lp_a: [Complex32::default(); 3],
            lp_v: [Complex32::default(); 3],
            alpha_a: a(160e3),
            alpha_v: a(55e3),
            env: Vec::new(),
            sub_a: Vec::new(),
            sub_v: Vec::new(),
            in_burst: false,
            idle_run: 0,
            burst_time: 0.0,
            n: 0,
            pauses: 0,
            first_pause: 0,
            was_pause: false,
            sparse: false,
        }
    }

    pub fn field(&self) -> f32 {
        self.field as f32
    }

    pub fn time(&self) -> f64 {
        self.n as f64 / self.fs
    }

    fn end_burst(&mut self) -> Option<RawFrame> {
        self.in_burst = false;
        self.idle_run = 0;
        decode_burst(
            self.fs,
            &self.env,
            &self.sub_a,
            &self.sub_v,
            self.burst_time,
            self.field as f32,
            self.noise_a as f32,
            self.noise_v as f32,
        )
    }

    /// One sample; a frame when a burst ends.
    pub fn feed(&mut self, x: Complex32) -> Option<RawFrame> {
        let x = if x.re.is_finite() && x.im.is_finite() {
            x
        } else {
            Complex32::default()
        };
        let mag = x.norm();
        let m = mag as f64;
        self.field += (m - self.field) * if m > self.field { 0.05 } else { 0.0005 };
        let rot = |ph: f64| Complex32::new(ph.cos() as f32, ph.sin() as f32);
        let (ra, rv) = (rot(self.ph_a), rot(self.ph_v));
        self.ph_a -= 2.0 * PI * SUB_A / self.fs;
        if self.ph_a < -PI {
            self.ph_a += 2.0 * PI;
        }
        self.ph_v -= 2.0 * PI * SUB_V / self.fs;
        if self.ph_v < -PI {
            self.ph_v += 2.0 * PI;
        }
        let mut ya = x * ra;
        for k in 0..3 {
            self.lp_a[k] += (ya - self.lp_a[k]) * self.alpha_a;
            ya = self.lp_a[k];
        }
        let mut yv = x * rv;
        for k in 0..3 {
            self.lp_v[k] += (yv - self.lp_v[k]) * self.alpha_v;
            yv = self.lp_v[k];
        }
        let (sa, sv) = (ya.norm() as f64, yv.norm() as f64);
        let pause = self.field > 1e-6 && mag < self.field as f32 * PAUSE_FRAC;
        if self.field > 1e-6 {
            // the detectors' own noise: follows a fall at once and a rise slowly
            if self.noise_a == 0.0 {
                self.noise_a = sa;
                self.noise_v = sv;
            }
            self.noise_a += (sa - self.noise_a) * if sa < self.noise_a { 0.01 } else { 0.0002 };
            self.noise_v += (sv - self.noise_v) * if sv < self.noise_v { 0.01 } else { 0.0002 };
        }
        let subc = sa > (self.field * 0.05).max(self.noise_a * 4.0)
            || sv > (self.field * 0.05).max(self.noise_v * 4.0);
        let active = pause || subc;
        let t = self.time();
        self.n += 1;
        if active {
            if !self.in_burst {
                self.in_burst = true;
                self.env.clear();
                self.sub_a.clear();
                self.sub_v.clear();
                self.burst_time = t;
                self.pauses = 0;
                self.was_pause = false;
                self.sparse = false;
            }
            self.idle_run = 0;
        }
        if self.in_burst && pause && !self.was_pause {
            if self.pauses == 0 {
                self.first_pause = self.env.len();
            } else if self.pauses == 1 {
                self.sparse = (self.env.len() - self.first_pause) as f64 > 4.0 * self.fs * ETU;
            }
            self.pauses += 1;
        }
        self.was_pause = pause;
        if self.in_burst {
            self.env.push(mag);
            self.sub_a.push(sa as f32);
            self.sub_v.push(sv as f32);
            if !active {
                self.idle_run += 1;
                // one pause so far may be the start pause of an ISO 15693 frame (its first symbol is up to 14 etu on)
                let idle = if self.sparse || self.pauses == 1 {
                    IDLE_ETU_SPARSE
                } else {
                    IDLE_ETU
                };
                if self.idle_run as f64 > idle * self.fs * ETU {
                    return self.end_burst();
                }
            }
            if self.env.len() as f64 > self.fs * 0.02 {
                return self.end_burst(); // a 20 ms cap
            }
        }
        None
    }
}

#[derive(Clone, Debug, Default)]
struct Tag {
    uid: String,
    typ: String,
    atqa: Option<u16>,
    sak: Option<u8>,
    ats: String,
    ndef: String,
    seen: u64,
    last: f64,
}

pub struct NfcReceiver {
    mode: ModeId,
    rate: f64,
    demod: Demod,
    tags: Vec<Tag>,
    /// The tag being assembled from the current anticollision / select exchange.
    build: Tag,
    uid_acc: Vec<u8>,
    sel_acc: Vec<u8>,
    crypto: bool,
    ok: u64,
    bad: u64,
    level_db: f32,
    last_good: f64,
    changed: bool,
}

fn hex(b: &[u8]) -> String {
    b.iter().map(|v| format!("{v:02X}")).collect()
}

impl Receiver for NfcReceiver {
    fn mode(&self) -> ModeId {
        self.mode
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if self.rate.is_nan() || self.rate < super::MIN_RATE {
            return;
        }
        for &x in iq {
            if let Some(f) = self.demod.feed(x) {
                self.on_frame(f, out);
            }
        }
        if self.changed {
            self.changed = false;
            self.tables(out);
        }
    }

    fn status(&self) -> RxStatus {
        let field = self.demod.field();
        RxStatus {
            locked: self.demod.time() - self.last_good < 2.0,
            level_db: if self.ok > 0 {
                self.level_db
            } else {
                db(field)
            },
            snr_db: None,
            text: if self.rate.is_nan() || self.rate < super::MIN_RATE {
                "needs at least 2 Msps".into()
            } else if field < MIN_FIELD {
                "no 13.56 MHz field".into()
            } else {
                format!(
                    "field {:.1} dB; {} frames, {} failed checks, {} tags",
                    db(field),
                    self.ok,
                    self.bad,
                    self.tags.len()
                )
            },
            decodes: self.ok,
        }
    }

    fn reset(&mut self) {
        self.demod = Demod::new(self.rate);
        self.build = Tag::default();
        self.uid_acc.clear();
        self.sel_acc.clear();
        self.crypto = false;
        self.changed = true;
    }

    fn params(&self) -> Vec<Param> {
        vec![Param::bool("clear", "Clear the tag list", false)]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match (key, value) {
            ("clear", "true") => {
                self.tags.clear();
                self.ok = 0;
                self.bad = 0;
                self.changed = true;
                Ok(())
            }
            ("clear", "false") => Ok(()),
            ("clear", _) => Err(Error::Format(format!("\"{value}\": not true or false"))),
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }

    fn set_tuning(&mut self, _center: f64, _offset: f64) {}
}

mod burst;
mod receiver;
pub use burst::*;
