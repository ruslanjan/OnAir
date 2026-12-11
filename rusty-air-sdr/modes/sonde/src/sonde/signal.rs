// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Radiosonde test signal: one sonde of a chosen type, GFSK at its deviation (two one-pole filters at 0.75 of the baud rate
//! shape the frequency, as the C++ synthesiser), bursts with a carrier ramp, a rising balloon drifting east, optional noise,
//! carrier offset and clock error.

use super::bits::Truth;
use super::{ID, Kind, RATE, dfm, extra, gth, m10, rs41, rs92};
use crate::util::Noise;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

/// 2026-06-01 00:00:00 UTC: the time in the frames at the start of the signal.
pub const START_UNIX: f64 = 1780272000.0;

#[derive(Clone, Debug)]
pub struct GenCfg {
    pub kind: Kind,
    /// Carrier over the noise in 10 kHz, dB; None = no noise.
    pub snr_db: Option<f64>,
    /// Carrier offset from the channel centre, Hz.
    pub offset_hz: f64,
    /// Clock error of the sonde's symbol clock, ppm.
    pub clock_ppm: f64,
    pub seed: u64,
    /// MRZ: send the temperature as an ADC reading with an empty T word.
    pub mrz_empty_t: bool,
}

impl GenCfg {
    pub fn new(kind: Kind) -> GenCfg {
        GenCfg {
            kind,
            snr_db: None,
            offset_hz: 0.0,
            clock_ppm: 0.0,
            seed: 1,
            mrz_empty_t: false,
        }
    }
}

/// The serial number the test signal sends for each type (as the decoder reports it).
pub fn test_serial(kind: Kind) -> &'static str {
    match kind {
        Kind::Rs41 => "N4750123",
        Kind::Rs92 => "P4953934",
        Kind::Dfm => "17012345",
        Kind::M10 => "310-2-11329",
        Kind::M20 => "211-4-01234",
        Kind::Lms6 => "77668800",
        Kind::Imet => "",
        Kind::Imet54 => "iMet54-100123",
        Kind::Mrz => "MRZ-11223-4455",
        Kind::Meisei => "12345678",
        Kind::Gth => "GTH-26407413",
    }
}

pub fn baud_of(kind: Kind) -> f64 {
    match kind {
        Kind::Rs41 | Kind::Rs92 | Kind::Imet54 => 4800.0,
        Kind::Dfm => 2500.0,
        Kind::M10 => 9615.0,
        Kind::M20 => 9600.0,
        Kind::Lms6 => 9616.0,
        Kind::Imet => 1200.0,
        Kind::Mrz | Kind::Meisei | Kind::Gth => 2400.0,
    }
}

fn dev_of(kind: Kind) -> f64 {
    match kind {
        Kind::M10 | Kind::M20 | Kind::Imet => 4800.0,
        Kind::Lms6 => 40000.0,
        _ => 2400.0,
    }
}

fn period_of(kind: Kind) -> f64 {
    match kind {
        Kind::Dfm => dfm::FRAME_PERIOD_S,
        Kind::Mrz => 2.2,
        Kind::Meisei | Kind::Lms6 => 0.5,
        _ => 1.0,
    }
}

/// The standard atmosphere: (temperature C, humidity %, pressure hPa).
fn atmosphere(alt: f64) -> (f64, f64, f64) {
    let h = alt / 1000.0;
    let t = if h < 11.0 {
        15.0 - 6.5 * h
    } else if h < 20.0 {
        -56.5
    } else {
        -56.5 + (h - 20.0)
    };
    let rh = if h < 11.0 {
        80.0 * (-h / 3.5).exp()
    } else {
        3.0
    };
    let p = if h < 11.0 {
        1013.25 * (1.0 - 0.0065 * alt / 288.15).powf(5.255)
    } else {
        226.3 * (-(alt - 11000.0) / 6342.0).exp()
    };
    (t, rh, p)
}

/// Start position of the test sonde: (lat, lon, alt, vertical speed).
pub const START: (f64, f64, f64, f64) = (54.70, 25.30, 12000.0, 5.0);
/// Eastward drift, m/s.
pub const EAST: f64 = 10.0;

/// What the sonde sends at time `t` (s from the start).
pub fn truth_at(kind: Kind, t: f64, frame: i64) -> Truth {
    let alt = (START.2 + START.3 * t).max(100.0);
    let (temp_c, humidity, pressure_hpa) = atmosphere(alt);
    Truth {
        serial: test_serial(kind).into(),
        frame,
        lat: START.0,
        lon: START.1 + EAST * t / (111320.0 * START.0.to_radians().cos()),
        alt_m: alt,
        v_speed: START.3,
        h_speed: EAST,
        heading_deg: 90.0,
        sats: 9,
        unix_time: START_UNIX + t,
        temp_c,
        humidity,
        pressure_hpa,
        battery_v: 2.9,
    }
}

pub struct SondeGen {
    cfg: GenCfg,
    fs: f64,
    n: u64,
    noise: Noise,
    noise_var: f64,
    ampl: f64,
    sym: Vec<u8>,
    sym_idx: usize,
    sym_ph: f64,
    burst: bool,
    next_burst: f64,
    frame: i64,
    rs41_cal: Vec<u8>,
    lp1: f64,
    lp2: f64,
    phi: f64,
    env: f64,
    nco: f64,
    audio_ph: f64,
}

impl SondeGen {
    pub fn new(cfg: GenCfg) -> SondeGen {
        let fs = RATE;
        let a2 = 0.04;
        let noise_var = cfg
            .snr_db
            .map_or(0.0, |s| a2 * (fs / 1e4) / 10f64.powf(s / 10.0));
        let seed = cfg.seed;
        SondeGen {
            fs,
            n: 0,
            noise: Noise::new(seed),
            noise_var,
            ampl: a2.sqrt(),
            sym: Vec::new(),
            sym_idx: 0,
            sym_ph: 0.0,
            burst: false,
            next_burst: 0.05,
            frame: 100 + (seed % 500) as i64,
            rs41_cal: rs41::make_cal(403.0e6, Some(9000)),
            lp1: 0.0,
            lp2: 0.0,
            phi: 0.3,
            env: 0.0,
            nco: 0.0,
            audio_ph: 0.0,
            cfg,
        }
    }

    fn frame_symbols(&mut self, t: f64) -> Vec<u8> {
        let k = self.cfg.kind;
        let tr = truth_at(k, t, self.frame);
        let f = self.frame;
        match k {
            Kind::Rs41 => rs41::symbols(&rs41::frame(&tr, &self.rs41_cal, (f % 51) as usize), true),
            Kind::Rs92 => {
                let mut s: Vec<u8> = (0..80).map(|i| (i & 1) as u8).collect();
                s.extend(rs92::symbols(&rs92::frame(&tr, 405.3e6, (f % 32) as usize)));
                s
            }
            Kind::Dfm => dfm::symbols(&tr, 17),
            Kind::M10 => m10::dm_symbols(&m10::m10_frame(&tr)),
            Kind::M20 => m10::dm_symbols(&m10::m20_frame(&tr)),
            Kind::Lms6 => {
                let mut s = gth::lms6_symbols(&gth::lms6_met_frame(&tr));
                s.extend(gth::lms6_symbols(&gth::lms6_frame(&tr)));
                s
            }
            Kind::Imet => extra::imet_bits(&tr),
            Kind::Imet54 => extra::imet54_symbols(&extra::imet54_frame(&tr, 100123)),
            Kind::Mrz => {
                let subs = [0xC, 0xD, 0, 1, 2, 3, 4, 5];
                let sub = subs[(f as usize) % subs.len()];
                extra::mrz_symbols(&extra::mrz_frame(&tr, sub, false, self.cfg.mrz_empty_t))
            }
            Kind::Meisei => extra::meisei_symbols(&tr, (2 * f) as u32, 12345678),
            Kind::Gth => gth::gth_symbols(&gth::gth_frame(&tr, f as u16, 0x2640_7413)),
        }
    }

    fn next(&mut self) -> Complex32 {
        let t = self.n as f64 / self.fs;
        self.n += 1;
        let k = self.cfg.kind;
        if !self.burst && t >= self.next_burst {
            let s = self.frame_symbols(t);
            self.frame += 1;
            self.next_burst += period_of(k);
            if !s.is_empty() {
                self.sym = s;
                self.sym_idx = 0;
                self.sym_ph = 0.0;
                self.burst = true;
            }
        }
        let baud = baud_of(k) * (1.0 + self.cfg.clock_ppm * 1e-6);
        let (mut target, mut level) = (0.0, 0.0);
        if self.burst {
            target = 1.0;
            let bit = self.sym[self.sym_idx];
            level = if bit == 1 { 1.0 } else { -1.0 };
            if k == Kind::Imet {
                // Bell 202 AFSK in the FM audio: 1200 Hz = 1, 2200 Hz = 0
                let f = if bit == 1 { 1200.0 } else { 2200.0 };
                self.audio_ph += 2.0 * PI * f / self.fs;
                level = self.audio_ph.sin();
            }
            self.sym_ph += baud / self.fs;
            if self.sym_ph >= 1.0 {
                self.sym_ph -= 1.0;
                self.sym_idx += 1;
                if self.sym_idx >= self.sym.len() {
                    self.burst = false;
                    self.sym.clear();
                }
            }
        }
        let shaped = if k == Kind::Imet {
            level
        } else {
            let a = 1.0 - (-2.0 * PI * 0.75 * baud_of(k) / self.fs).exp();
            self.lp1 += a * (level - self.lp1);
            self.lp2 += a * (self.lp1 - self.lp2);
            self.lp2
        };
        self.phi = (self.phi + 2.0 * PI * dev_of(k) * shaped / self.fs) % (2.0 * PI);
        self.env += (target - self.env) * (1.0 - (-1.0 / (0.0005 * self.fs)).exp());
        self.nco = (self.nco + 2.0 * PI * self.cfg.offset_hz / self.fs) % (2.0 * PI);
        let a = self.ampl * self.env;
        let p = self.phi + self.nco;
        Complex32::new((a * p.cos()) as f32, (a * p.sin()) as f32)
    }
}

impl Generator for SondeGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for x in out.iter_mut() {
            *x = self.next();
        }
        let v = self.noise_var;
        self.noise.add(out, v);
    }
}
