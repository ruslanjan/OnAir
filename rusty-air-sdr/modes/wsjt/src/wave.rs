// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! The modes, their timing (slot period, nominal start, symbol length, tone spacing) and the waveforms: continuous-phase
//! (G)FSK with the Gaussian pulse of FT8 / FT4 / FT2 / FST4 and the ramps at the ends. Port of `spec`, `specCfg`, `dtRange`,
//! `addWave` / `addWaveIQ` of core/src/hfdig/hfdig_ftx.cpp and `addFsk` / `addFst4` of hfdig_wsjt.cpp / hfdig_fst4.cpp.

use std::f64::consts::PI;

/// The modes of this crate (FST4W is a variant of the FST4 row).
#[derive(Clone, Copy, PartialEq, Eq, Debug, Hash)]
pub enum Mode {
    Ft8,
    Ft4,
    Ft2,
    Wspr,
    Jt65,
    Jt9,
    Q65,
    Fst4,
    Msk144,
    Fst4w,
    Jt4,
}

impl Mode {
    pub fn name(self) -> &'static str {
        match self {
            Mode::Ft8 => "FT8",
            Mode::Ft4 => "FT4",
            Mode::Ft2 => "FT2",
            Mode::Wspr => "WSPR",
            Mode::Jt65 => "JT65",
            Mode::Jt9 => "JT9",
            Mode::Q65 => "Q65",
            Mode::Fst4 => "FST4",
            Mode::Msk144 => "MSK144",
            Mode::Fst4w => "FST4W",
            Mode::Jt4 => "JT4",
        }
    }
    pub fn is_ftx(self) -> bool {
        matches!(self, Mode::Ft8 | Mode::Ft4 | Mode::Ft2 | Mode::Wspr)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Spec {
    /// Slot, s.
    pub period: f64,
    /// Nominal start of the transmission in the slot, s.
    pub t0: f64,
    /// Symbol length, s.
    pub sym_sec: f64,
    /// Tone spacing, Hz.
    pub spacing: f64,
    /// Symbols sent (FT4 / FT2 with the two ramp symbols).
    pub nn: usize,
    pub tones: usize,
    /// GFSK bandwidth-time product (0 = plain FSK).
    pub bt: f64,
}

pub fn spec(m: Mode) -> Spec {
    let s = |period, t0, sym_sec, spacing, nn, tones, bt| Spec {
        period,
        t0,
        sym_sec,
        spacing,
        nn,
        tones,
        bt,
    };
    match m {
        Mode::Ft8 => s(15.0, 0.5, 0.160, 6.25, 79, 8, 2.0),
        Mode::Ft4 => s(7.5, 0.5, 0.048, 12000.0 / 576.0, 105, 4, 1.0),
        Mode::Ft2 => s(3.75, 0.5, 0.024, 12000.0 / 288.0, 105, 4, 1.0),
        Mode::Wspr => s(120.0, 1.0, 8192.0 / 12000.0, 12000.0 / 8192.0, 162, 4, 0.0),
        Mode::Jt65 => s(60.0, 1.0, 4096.0 / 11025.0, 11025.0 / 4096.0, 126, 66, 0.0),
        Mode::Jt9 => s(60.0, 1.0, 6912.0 / 12000.0, 12000.0 / 6912.0, 85, 9, 0.0),
        Mode::Q65 => s(60.0, 1.0, 7200.0 / 12000.0, 12000.0 / 7200.0, 85, 65, 0.0),
        Mode::Fst4 => s(60.0, 1.0, 3888.0 / 12000.0, 12000.0 / 3888.0, 160, 4, 0.0),
        Mode::Msk144 => s(15.0, 0.0, 0.072, 2000.0, 208, 2, 0.0),
        Mode::Fst4w => s(120.0, 1.0, 8200.0 / 12000.0, 12000.0 / 8200.0, 160, 4, 0.0),
        Mode::Jt4 => s(60.0, 1.0, 2520.0 / 11025.0, 11025.0 / 2520.0, 206, 4, 0.0),
    }
}

pub const Q65_PERIODS: [f64; 5] = [15.0, 30.0, 60.0, 120.0, 300.0];
pub const Q65_NSPS: [usize; 5] = [1800, 3600, 7200, 16000, 41472];
pub const FST4_PERIODS: [f64; 7] = [15.0, 30.0, 60.0, 120.0, 300.0, 900.0, 1800.0];
pub const FST4_NSPS: [usize; 7] = [720, 1680, 3888, 8200, 21504, 66560, 134400];

/// The timing of a mode for its sub-mode and period.
pub fn spec_cfg(mode: Mode, sub: usize, period: f64) -> Spec {
    let mut s = spec(mode);
    match mode {
        Mode::Jt65 => s.spacing *= (1usize << sub.min(2)) as f64,
        Mode::Jt4 => s.spacing *= (1usize << sub.min(6)) as f64,
        Mode::Q65 => {
            let i = Q65_PERIODS
                .iter()
                .position(|p| (p - period).abs() < 0.5)
                .unwrap_or(2);
            s.period = Q65_PERIODS[i];
            s.sym_sec = Q65_NSPS[i] as f64 / 12000.0;
            s.spacing = 12000.0 / Q65_NSPS[i] as f64 * (1usize << sub.min(4)) as f64;
            s.t0 = if i == 0 { 0.5 } else { 1.0 };
        }
        Mode::Fst4 | Mode::Fst4w => {
            let def = if mode == Mode::Fst4 { 2 } else { 3 };
            let i = FST4_PERIODS
                .iter()
                .position(|p| (p - period).abs() < 0.5)
                .unwrap_or(def);
            s.period = FST4_PERIODS[i];
            s.sym_sec = FST4_NSPS[i] as f64 / 12000.0;
            s.spacing = 12000.0 / FST4_NSPS[i] as f64;
            s.t0 = if i == 0 { 0.5 } else { 1.0 };
        }
        Mode::Msk144 => {
            s.period = if period > 20.0 { 30.0 } else { 15.0 };
            s.nn = (s.period / s.sym_sec).round() as usize;
        }
        _ => {}
    }
    s
}

/// The largest start offset searched, s.
pub fn dt_range(mode: Mode, period: f64) -> f64 {
    match mode {
        Mode::Jt65 => 8.0,
        Mode::Jt9 => 4.0,
        Mode::Jt4 => 5.5,
        Mode::Q65 | Mode::Fst4 | Mode::Fst4w => (0.1 * period).min(3.0),
        Mode::Msk144 => 0.0,
        Mode::Ft2 => 1.0,
        _ => 2.5,
    }
}

/// The earliest start offset searched, as a positive number of seconds early.
pub fn dt_low(mode: Mode, period: f64) -> f64 {
    match mode {
        Mode::Jt65 | Mode::Jt9 | Mode::Jt4 => 3.0,
        _ => dt_range(mode, period),
    }
}

/// erf (Abramowitz-Stegun 7.1.26, |error| < 1.5e-7): Rust's std has none.
pub fn erf(x: f64) -> f64 {
    let s = x.signum();
    let x = x.abs();
    let t = 1.0 / (1.0 + 0.327_591_1 * x);
    let y = 1.0
        - (((((1.061_405_429 * t - 1.453_152_027) * t) + 1.421_413_741) * t - 0.284_496_736) * t
            + 0.254_829_592)
            * t
            * (-x * x).exp();
    s * y
}

/// A continuous-phase FSK waveform: symbol k sends `f0 + spacing * tone(k)`, the deviation smoothed by a Gaussian pulse
/// (`bt` > 0), the ends ramped over `ramp` symbols.
#[derive(Clone, Debug)]
pub struct Wave {
    pub f0: f64,
    pub spacing: f64,
    /// Sample rate, Hz.
    pub rate: f64,
    /// Samples per symbol.
    pub sym: f64,
    pub bt: f64,
    /// Ramp symbols before the first tone (FT4 / FT2: 1).
    pub lead: usize,
    /// Raised-cosine ramp at each end, in symbols (0: none).
    pub ramp: f64,
    /// The tones outside the transmission are held (FT) or zero (FST4).
    pub hold: bool,
    /// Tones go down from f0 (a lower sideband transmission heard on the upper sideband).
    pub mirrored: bool,
}

impl Wave {
    pub fn ftx(mode: Mode, f0: f64, rate: f64, mirrored: bool) -> Wave {
        let s = spec(mode);
        let lead = usize::from(matches!(mode, Mode::Ft4 | Mode::Ft2));
        let ramp = match mode {
            Mode::Ft8 => 0.125,
            Mode::Ft4 | Mode::Ft2 => 1.0,
            _ => 0.0,
        };
        Wave {
            f0,
            spacing: s.spacing,
            rate,
            sym: s.sym_sec * rate,
            bt: s.bt,
            lead,
            ramp,
            hold: true,
            mirrored,
        }
    }

    /// Calls `out(n, envelope, phase)` for every sample n in 0 .. len that the transmission (from sample `start`) covers.
    pub fn render(
        &self,
        tones: &[u8],
        start: f64,
        len: usize,
        mut out: impl FnMut(usize, f64, f64),
    ) {
        let nsym = tones.len();
        if nsym == 0 || !(self.sym > 0.0) || !start.is_finite() {
            return;
        }
        let total = (nsym + 2 * self.lead) as f64;
        let tone = |k: i64| -> f64 {
            let i = k - self.lead as i64;
            if self.hold {
                f64::from(tones[i.clamp(0, nsym as i64 - 1) as usize])
            } else if i >= 0 && (i as usize) < nsym && k >= 0 {
                f64::from(tones[i as usize])
            } else {
                0.0
            }
        };
        let c = PI * (2.0 / 2f64.ln()).sqrt();
        // the Gaussian pulse from a table (+-3 symbols)
        const TAB: usize = 1 << 12;
        const LIM: f64 = 3.0;
        let tab: Vec<f64> = if self.bt > 0.0 {
            (0..TAB + 2)
                .map(|i| {
                    let x = -LIM + 2.0 * LIM * i as f64 / TAB as f64;
                    0.5 * (erf(c * self.bt * (x + 0.5)) - erf(c * self.bt * (x - 0.5)))
                })
                .collect()
        } else {
            Vec::new()
        };
        let pulse = |x: f64| -> f64 {
            let q = ((x + LIM) * (TAB as f64 / (2.0 * LIM))).clamp(0.0, TAB as f64);
            let i = q as usize;
            let f = q - i as f64;
            tab[i] + f * (tab[i + 1] - tab[i])
        };
        let n0 = start.ceil().max(0.0) as usize;
        let n1 = ((start + total * self.sym).floor().max(0.0) as usize).min(len);
        let sg = if self.mirrored { -1.0 } else { 1.0 };
        let mut ph = 0.0;
        for n in n0..n1 {
            let u = (n as f64 - start) / self.sym;
            let k0 = u.floor() as i64;
            let dev = if self.bt <= 0.0 {
                tone(k0)
            } else {
                (k0 - 2..=k0 + 2)
                    .map(|k| tone(k) * pulse(u - k as f64 - 0.5))
                    .sum()
            };
            let mut env = 1.0;
            if self.ramp > 0.0 {
                let r = self.ramp;
                if u < r {
                    env = 0.5 * (1.0 - (PI * u / r).cos());
                } else if u > total - r {
                    env = 0.5 * (1.0 - (PI * (total - u) / r).cos());
                }
            }
            out(n, env, ph);
            ph += 2.0 * PI * (self.f0 + sg * self.spacing * dev) / self.rate;
            if ph > 1e4 {
                ph %= 2.0 * PI;
            }
        }
    }
}
