// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Shortwave test signal (port of core/src/shortwave/shortwave_gen.cpp): a slice of an HF band so the whole mode can
//! be tried without a radio. Positions from the tuned frequency (the C++ positions in its samples, where the dial
//! sat 20 kHz below the centre):
//!
//!   +5.000 kHz         an AM broadcast station: carrier, 1 kHz tone at 60 %
//!   +31.275 / .445 kHz an RTTY transmission (mark the lower tone, 45.45 baud, 170 Hz), centre +31.360 kHz
//!   +31.360 kHz        a CW carrier keying "CQ CQ DE ONAIR ONAIR K" at 20 WPM, on the RTTY centre
//!   +33.000 kHz        a BPSK31 signal "CQ CQ DE LY2ABC LY2ABC PSE K"
//!
//! `snr_db` is the RTTY's in 3 kHz (the noise floor follows from it); `cfo_hz` moves the whole slice; `extra_hz`
//! moves the RTTY / CW / PSK signals.

use crate::common::Rng;
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_mode_cw::cw::signal::{CwGen, CwSignal};
use rusty_air_sdr_mode_cw::psk::signal::{PskGen, PskSignal};
use std::f64::consts::TAU;

/// The CW and PSK generators set levels as if the noise were 0.02 per component; it is 0.01 here.
const REF_DB: f64 = -6.0206;

pub const AM_HZ: f64 = 5000.0;
pub const RTTY_CENTRE_HZ: f64 = 31_360.0;
pub const PSK_HZ: f64 = 33_000.0;
pub const CW_TEXT: &str = "CQ CQ DE ONAIR ONAIR K";
pub const PSK_TEXT: &str = "CQ CQ DE LY2ABC LY2ABC PSE K\n";
pub const RTTY_TEXT: &str = "RYRYRY CQ CQ DE ONAIR TEST 0123456789 THE QUICK BROWN FOX\n";

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SwGenConfig {
    pub am: bool,
    pub rtty: bool,
    pub cw: bool,
    pub psk: bool,
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub extra_hz: f64,
    pub seed: u64,
}

impl Default for SwGenConfig {
    fn default() -> Self {
        SwGenConfig {
            am: true,
            rtty: true,
            cw: true,
            psk: true,
            snr_db: 30.0,
            cfo_hz: 0.0,
            extra_hz: 0.0,
            seed: 1,
        }
    }
}

const LETTERS: &[u8; 32] = b"\0E\nA SIU\rDRJNFCKTZLWHYPQOBG\0MXV\0";
const FIGURES: &[u8; 32] = b"\x003\n- '87\r$4\x00,!:(5\")2#6019?&\x00./;\x00";
const FIGS: u8 = 27;
const LTRS: u8 = 31;

/// ITA2 start / data / stop elements of a text: (mark, length in bits), with idle mark around it.
pub fn ita2(text: &str) -> Vec<(bool, f64)> {
    let mut s = vec![(true, 20.0)];
    let put = |s: &mut Vec<(bool, f64)>, code: u8| {
        s.push((false, 1.0));
        for b in 0..5 {
            s.push(((code >> b) & 1 != 0, 1.0));
        }
        s.push((true, 1.5));
    };
    put(&mut s, LTRS);
    let mut figs = false;
    for ch in text.bytes() {
        let (code, need) = match LETTERS.iter().position(|&c| c == ch && c != 0) {
            Some(k) => (k as u8, false),
            None => match FIGURES.iter().position(|&c| c == ch && c != 0) {
                Some(k) => (k as u8, true),
                None => continue,
            },
        };
        if ch != b' ' && ch != b'\n' && ch != b'\r' && need != figs {
            put(&mut s, if need { FIGS } else { LTRS });
            figs = need;
        }
        put(&mut s, code);
    }
    s.push((true, 20.0));
    s
}

pub struct SwGen {
    rate: f64,
    cfg: SwGenConfig,
    sigma: f64,
    rng: Rng,
    // AM
    am_w: f64,
    ph: f64,
    tph: f64,
    // RTTY
    segs: Vec<(bool, f64)>,
    seg: usize,
    rem: f64,
    step: f64,
    rph: f64,
    rtty_amp: f64,
    mark_w: f64,
    space_w: f64,
    cw: Option<CwGen>,
    psk: Option<PskGen>,
    tmp: Vec<Complex32>,
}

impl SwGen {
    pub fn new(rate: f64, cfg: SwGenConfig) -> SwGen {
        let snr = if cfg.snr_db.is_finite() && cfg.snr_db > 0.0 && cfg.snr_db < 99.0 {
            cfg.snr_db
        } else {
            30.0
        };
        // the noise per component; the RTTY's amplitude is set from it (snr in 3 kHz)
        let sigma = 0.01;
        let rtty_amp = (10f64.powf(snr / 10.0) * 2.0 * sigma * sigma * 3000.0 / rate).sqrt();
        let pos = cfg.cfo_hz + RTTY_CENTRE_HZ + cfg.extra_hz;
        let cw = cfg.cw.then(|| {
            CwGen::new(
                rate,
                vec![CwSignal {
                    offset_hz: pos,
                    wpm: 20.0,
                    text: CW_TEXT.into(),
                    // the C++ levels over this noise (the generator sets them for a 0.02 noise)
                    snr_db: 38.0 + REF_DB,
                    pause_sec: 3.0,
                    ..Default::default()
                }],
                0.0,
                cfg.seed ^ 0x11,
            )
        });
        let psk = cfg.psk.then(|| {
            PskGen::new(
                rate,
                vec![PskSignal {
                    offset_hz: cfg.cfo_hz + PSK_HZ + cfg.extra_hz,
                    text: PSK_TEXT.into(),
                    snr_db: 28.0 + REF_DB,
                    pause_sec: 2.0,
                    ..Default::default()
                }],
                0.0,
                cfg.seed ^ 0x22,
            )
        });
        let segs = ita2(RTTY_TEXT);
        SwGen {
            rate,
            cfg,
            sigma,
            rng: Rng::new(cfg.seed),
            am_w: TAU * (cfg.cfo_hz + AM_HZ) / rate,
            ph: 0.0,
            tph: 0.0,
            rem: segs[0].1,
            segs,
            seg: 0,
            step: 45.45 / rate,
            rph: 0.0,
            rtty_amp,
            mark_w: TAU * (pos - 85.0) / rate,
            space_w: TAU * (pos + 85.0) / rate,
            cw,
            psk,
            tmp: Vec::new(),
        }
    }

    pub fn fill(&mut self, out: &mut [Complex32]) {
        let wt = TAU * 1000.0 / self.rate;
        for o in out.iter_mut() {
            let mut v = Complex32::new(
                (self.sigma * self.rng.gauss()) as f32,
                (self.sigma * self.rng.gauss()) as f32,
            );
            if self.cfg.am {
                let env = 0.12 * (1.0 + 0.6 * self.tph.sin());
                v += Complex32::new((env * self.ph.cos()) as f32, (env * self.ph.sin()) as f32);
                self.ph = (self.ph + self.am_w).rem_euclid(TAU);
                self.tph = (self.tph + wt).rem_euclid(TAU);
            }
            if self.cfg.rtty {
                self.rem -= self.step;
                while self.rem <= 0.0 {
                    self.seg = (self.seg + 1) % self.segs.len();
                    self.rem += self.segs[self.seg].1;
                }
                self.rph = (self.rph
                    + if self.segs[self.seg].0 {
                        self.mark_w
                    } else {
                        self.space_w
                    })
                .rem_euclid(TAU);
                v += Complex32::new(
                    (self.rtty_amp * self.rph.cos()) as f32,
                    (self.rtty_amp * self.rph.sin()) as f32,
                );
            }
            *o = v;
        }
        self.tmp.resize(out.len(), Complex32::default());
        if let Some(g) = &mut self.cw {
            g.fill(&mut self.tmp);
            out.iter_mut().zip(&self.tmp).for_each(|(o, t)| *o += *t);
        }
        if let Some(g) = &mut self.psk {
            g.fill(&mut self.tmp);
            out.iter_mut().zip(&self.tmp).for_each(|(o, t)| *o += *t);
        }
    }
}
