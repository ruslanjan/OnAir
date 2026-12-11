// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! VOR and ILS (port of `core/src/vor/vor_rx.cpp` and `vor_gen.cpp`, ICAO Annex 10 Volume I 3.1 and 3.3).
//!
//! The channel arrives at 50 kHz with the dial frequency at 0 Hz. The carrier is found (FFT, +-8 kHz) and moved to 0 Hz,
//! filtered +-12.5 kHz and envelope detected. From the envelope:
//!  - VOR: the 30 Hz AM and the 30 Hz FM of the 9960 Hz subcarrier are measured against the same 30 Hz phasor over 0.5 s
//!    blocks (Hann) every 0.25 s; the radial is phase(FM 30 Hz) - phase(AM 30 Hz). A Doppler VOR gives the same answer.
//!  - ILS: the depths of the 90 and 150 Hz AM; DDM = m90 - m150 (localizer, glide slope); marker beacons (400 / 1300 /
//!    3000 Hz keyed AM) with their keying.
//!  - The 1020 Hz identification read as Morse ([`IdentReader`]); the voice (ATIS) played 300 - 3000 Hz.

use crate::common::*;
use crate::ident::{IdentEvent, IdentReader};
use rusty_air_sdr_core::{
    AudioBlock, Decode, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use std::collections::VecDeque;
use std::f64::consts::PI;

mod demod;
mod generator;

pub use generator::*;

pub const VOR_ID: ModeId = ModeId("vor");
pub const ILS_ID: ModeId = ModeId("ils");
/// The receiver's input rate.
pub const RATE: f64 = 50_000.0;

const BLOCK_SEC: f64 = 0.5;
const HIST: usize = 20;
const MARKER_HZ: [f64; 3] = [400.0, 1300.0, 3000.0];
const MARKER_NAMES: [&str; 3] = ["outer", "middle", "inner"];

/// What the receiver measures.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NavFunction {
    Vor,
    Localizer,
    Glideslope,
    Marker,
}

impl NavFunction {
    pub fn name(self) -> &'static str {
        match self {
            NavFunction::Vor => "VOR",
            NavFunction::Localizer => "Localizer",
            NavFunction::Glideslope => "Glide slope",
            NavFunction::Marker => "Marker beacon",
        }
    }
}

/// One of the 40 ILS localizer channels (108.10 - 111.95 MHz, odd tenths, 50 kHz steps), within 5 kHz.
pub fn ils_is_localizer(mhz: f64) -> bool {
    if !(108.095..=111.955).contains(&mhz) {
        return false;
    }
    let k = (mhz * 20.0).round();
    if (mhz * 20.0 - k).abs() * 50.0 > 5.0 {
        return false;
    }
    let tenths = ((k / 2.0).floor() as i64) % 10;
    tenths % 2 == 1
}

/// What a setting measures at a dial frequency: `ils` false = VOR; true = localizer, glide slope or marker by the
/// frequency (localizer when unknown).
pub fn nav_function_for(ils: bool, dial_hz: f64) -> NavFunction {
    if !ils {
        return NavFunction::Vor;
    }
    let mhz = dial_hz / 1e6;
    if (328.6..=335.4).contains(&mhz) {
        NavFunction::Glideslope
    } else if (74.5..=75.5).contains(&mhz) {
        NavFunction::Marker
    } else {
        NavFunction::Localizer
    }
}

fn circ_std_deg(v: &VecDeque<f64>) -> f64 {
    if v.len() < 2 {
        return 0.0;
    }
    let (mut s, mut c) = (0.0, 0.0);
    for &d in v {
        s += (d * PI / 180.0).sin();
        c += (d * PI / 180.0).cos();
    }
    let r = (s.hypot(c) / v.len() as f64).min(1.0);
    (-2.0 * r.max(1e-12).ln()).max(0.0).sqrt() * 180.0 / PI
}

/// The measurements, refreshed every 0.25 s.
#[derive(Clone, Debug, Default)]
pub struct NavState {
    pub function: Option<NavFunction>,
    pub acquired: bool,
    pub cfo_hz: f64,
    pub cnr_db: f32,
    pub vor_valid: bool,
    pub radial_deg: f64,
    pub radial_raw_deg: f64,
    pub radial_std_deg: f64,
    pub am30: f64,
    pub fm_dev_hz: f64,
    pub sub9960: f64,
    pub ils_valid: bool,
    pub m90: f64,
    pub m150: f64,
    pub ddm: f64,
    pub ddm_std: f64,
    /// 0 none, 1 outer, 2 middle, 3 inner.
    pub marker: usize,
    pub marker_depth: f32,
    /// 0 not known, 1 dashes, 2 dot-dash, 3 dots.
    pub marker_keying: u8,
    pub marker_keying_ok: bool,
    pub ident: String,
    pub blocks_ok: u64,
    pub blocks_bad: u64,
}

pub struct VorRx {
    id: ModeId,
    ils: bool,
    ils_force: u8,
    dial: f64,
    ident_filter: bool,
    // carrier
    fft_buf: Vec<C64>,
    fft_n: usize,
    far: u32,
    rot: C64,
    h2: DecimFir,
    carrier: f64,
    n1: u64,
    // tone paths
    lp_a: DecimFir,
    lp_b: DecimFir,
    lp_id: DecimFir,
    fs2: f64,
    n2: u64,
    prev_b: C64,
    prev_a: f64,
    buf_a: VecDeque<f64>,
    buf_aavg: VecDeque<f64>,
    buf_fm: VecDeque<f64>,
    mag_b: VecDeque<f64>,
    block_len: usize,
    hop: usize,
    block_start: u64,
    radials: VecDeque<f64>,
    ddms: VecDeque<f64>,
    rad_smooth: C64,
    have_ddm: bool,
    // marker
    mk_acc: [C64; 3],
    mk_n: usize,
    mk_len: usize,
    mk_depth: [f32; 3],
    mk_hold: [f32; 3],
    mk_on: [bool; 3],
    mk_run: [u32; 3],
    mk_on_len: [VecDeque<u32>; 3],
    last_marker: (usize, bool),
    // ident
    idr: IdentReader,
    // audio
    hp1: Bq,
    hp2: Bq,
    lp1: Bq,
    lp2: Bq,
    lp3: Bq,
    notch: Bq,
    aud: Vec<f32>,
    to48: ToAudio,
    // report
    power: f64,
    n_power: u64,
    level_db: f32,
    pub st: NavState,
    decodes: u64,
    pending: Vec<Decode>,
    table_due: bool,
}

impl VorRx {
    pub fn new(ils: bool) -> VorRx {
        let fs1 = RATE;
        let d3 = (fs1 / 2500.0).round().max(1.0) as usize;
        let fs2 = fs1 / d3 as f64;
        let d4 = (fs1 / 200.0).round().max(1.0) as usize;
        let fs3 = fs1 / d4 as f64;
        let h_a = lowpass(800.0 / fs1, (5.5 * fs1 / 500.0) as usize);
        let block_len = (BLOCK_SEC * fs2).round() as usize;
        let mut fft_n = 8192;
        while fft_n as f64 > fs1 * 0.25 && fft_n > 1024 {
            fft_n /= 2;
        }
        let mut idr = IdentReader::new(fs3);
        idr.min_depth = 0.03;
        VorRx {
            id: if ils { ILS_ID } else { VOR_ID },
            ils,
            ils_force: 0,
            dial: 0.0,
            ident_filter: true,
            fft_buf: Vec::with_capacity(fft_n),
            fft_n,
            far: 0,
            rot: C64::new(1.0, 0.0),
            h2: DecimFir::new(lowpass(12.5e3 / fs1, (5.5 * fs1 / 4.5e3) as usize), 1),
            carrier: 0.0,
            n1: 0,
            lp_a: DecimFir::new(h_a.clone(), d3),
            lp_b: DecimFir::new(h_a, d3),
            lp_id: DecimFir::new(lowpass(70.0 / fs1, (5.5 * fs1 / 70.0) as usize), d4),
            fs2,
            n2: 0,
            prev_b: C64::new(0.0, 0.0),
            prev_a: 0.0,
            buf_a: VecDeque::new(),
            buf_aavg: VecDeque::new(),
            buf_fm: VecDeque::new(),
            mag_b: VecDeque::new(),
            block_len,
            hop: block_len / 2,
            block_start: 0,
            radials: VecDeque::new(),
            ddms: VecDeque::new(),
            rad_smooth: C64::new(0.0, 0.0),
            have_ddm: false,
            mk_acc: [C64::new(0.0, 0.0); 3],
            mk_n: 0,
            mk_len: (0.025 * fs1).round() as usize,
            mk_depth: [0.0; 3],
            mk_hold: [0.0; 3],
            mk_on: [false; 3],
            mk_run: [0; 3],
            mk_on_len: Default::default(),
            last_marker: (0, false),
            idr,
            hp1: Bq::highpass(300.0, 0.707, fs1),
            hp2: Bq::highpass(300.0, 0.707, fs1),
            lp1: Bq::lowpass(3000.0, 0.707, fs1),
            lp2: Bq::lowpass(3000.0, 0.707, fs1),
            lp3: Bq::lowpass(3400.0, 0.6, fs1),
            notch: Bq::notch(1020.0, 4.0, fs1),
            aud: Vec::new(),
            to48: ToAudio::default(),
            power: 0.0,
            n_power: 0,
            level_db: -200.0,
            st: NavState {
                cnr_db: -99.0,
                ..NavState::default()
            },
            decodes: 0,
            pending: Vec::new(),
            table_due: false,
        }
    }

    pub fn func(&self) -> NavFunction {
        if !self.ils {
            return NavFunction::Vor;
        }
        match self.ils_force {
            1 => NavFunction::Localizer,
            2 => NavFunction::Glideslope,
            3 => NavFunction::Marker,
            _ => nav_function_for(true, self.dial),
        }
    }

    fn table(&self) -> TableOut {
        let s = &self.st;
        let mut rows: Vec<Vec<String>> = vec![
            vec!["Function".into(), self.func().name().into()],
            vec![
                "Carrier".into(),
                if s.acquired {
                    format!("{:+.0} Hz, C/N {:.1} dB", s.cfo_hz, s.cnr_db)
                } else {
                    "searching".into()
                },
            ],
        ];
        match self.func() {
            NavFunction::Vor => {
                rows.push(vec![
                    "Radial".into(),
                    if s.vor_valid {
                        format!(
                            "{:.1} deg (bearing to station {:.1}), spread {:.1}",
                            s.radial_deg,
                            wrap360(s.radial_deg + 180.0),
                            s.radial_std_deg
                        )
                    } else {
                        "-".into()
                    },
                ]);
                rows.push(vec![
                    "30 Hz".into(),
                    format!(
                        "AM {:.0} %, FM {:.0} Hz, subcarrier {:.0} %",
                        s.am30 * 100.0,
                        s.fm_dev_hz,
                        s.sub9960 * 100.0
                    ),
                ]);
            }
            NavFunction::Marker => {}
            _ => {
                rows.push(vec![
                    "DDM".into(),
                    if s.ils_valid {
                        format!("{:+.4} (spread {:.4})", s.ddm, s.ddm_std)
                    } else {
                        "-".into()
                    },
                ]);
                rows.push(vec![
                    "90 / 150 Hz".into(),
                    format!("{:.1} % / {:.1} %", s.m90 * 100.0, s.m150 * 100.0),
                ]);
            }
        }
        if self.func() != NavFunction::Vor {
            rows.push(vec![
                "Marker".into(),
                if s.marker > 0 {
                    format!(
                        "{} ({:.0} Hz), depth {:.0} %{}",
                        MARKER_NAMES[s.marker - 1],
                        MARKER_HZ[s.marker - 1],
                        s.marker_depth * 100.0,
                        if s.marker_keying_ok {
                            ", keying fits"
                        } else {
                            ""
                        }
                    )
                } else {
                    "-".into()
                },
            ]);
        }
        rows.push(vec![
            "Ident".into(),
            format!(
                "{} (reading {} {}, {:.1} WPM)",
                if s.ident.is_empty() { "-" } else { &s.ident },
                self.idr.partial(),
                if self.idr.key { "key down" } else { "" },
                self.idr.wpm()
            ),
        ]);
        TableOut {
            key: self.id.0.into(),
            title: if self.ils { "ILS".into() } else { "VOR".into() },
            columns: vec!["Item".into(), "Value".into()],
            rows,
        }
    }
}

impl Receiver for VorRx {
    fn mode(&self) -> ModeId {
        self.id
    }

    fn process(&mut self, iq: &[C32], out: &mut RxOutput) {
        for &x in iq {
            let x = clean(x, 2.0);
            self.power += x.norm_sqr() as f64;
            self.n_power += 1;
            self.at_fs1(C64::new(x.re as f64, x.im as f64));
        }
        out.decodes.append(&mut self.pending);
        self.decodes = self.decodes.saturating_add(out.decodes.len() as u64);
        if !self.aud.is_empty() {
            let mut pcm = Vec::with_capacity(self.aud.len());
            self.to48.push(&self.aud, RATE, true, &mut pcm);
            self.aud.clear();
            if !pcm.is_empty() {
                out.audio = Some(AudioBlock {
                    rate: 48_000,
                    channels: 1,
                    samples: pcm,
                });
            }
        }
        if self.table_due {
            self.table_due = false;
            out.tables.push(self.table());
        }
    }

    fn status(&self) -> RxStatus {
        let s = &self.st;
        let text = match self.func() {
            NavFunction::Vor if s.vor_valid => format!("radial {:.1}", s.radial_deg),
            NavFunction::Localizer | NavFunction::Glideslope if s.ils_valid => {
                format!("{} DDM {:+.3}", self.func().name(), s.ddm)
            }
            NavFunction::Marker if s.marker > 0 => {
                format!("{} marker", MARKER_NAMES[s.marker - 1])
            }
            f if s.acquired => format!("{}: carrier, no data", f.name()),
            _ => "no carrier".into(),
        };
        let text = if s.ident.is_empty() {
            text
        } else {
            format!("{} {}", s.ident, text)
        };
        RxStatus {
            locked: s.vor_valid || s.ils_valid || s.marker > 0,
            level_db: self.level_db,
            snr_db: if s.acquired { Some(s.cnr_db) } else { None },
            text,
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        let mut n = VorRx::new(self.ils);
        n.dial = self.dial;
        n.ils_force = self.ils_force;
        n.ident_filter = self.ident_filter;
        *self = n;
    }

    fn params(&self) -> Vec<Param> {
        let mut v = vec![Param::bool(
            "ident_filter",
            "Take the 1020 Hz ident out of the voice",
            self.ident_filter,
        )];
        if self.ils {
            let opts = ["auto", "localizer", "glide slope", "marker"];
            v.push(Param::choice(
                "function",
                "Measure",
                opts[self.ils_force as usize],
                &opts,
            ));
        }
        v
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        for p in self.params() {
            if p.key == key {
                p.kind.check(value)?;
                match key {
                    "ident_filter" => self.ident_filter = value == "true",
                    _ => {
                        self.ils_force = match value {
                            "localizer" => 1,
                            "glide slope" => 2,
                            "marker" => 3,
                            _ => 0,
                        }
                    }
                }
                return Ok(());
            }
        }
        Err(rusty_air_sdr_core::Error::Unsupported(format!(
            "no setting \"{key}\""
        )))
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        let d = center + offset;
        self.dial = if d.is_finite() && d > 0.0 { d } else { 0.0 };
    }
}

#[cfg(test)]
mod tests;
