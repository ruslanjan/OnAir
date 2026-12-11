// SPDX-License-Identifier: GPL-3.0-or-later
//! Narrowband FM at 48 kHz with the settings of the C++ general receiver:
//! channel width (6.25, 12.5, 25 kHz or a typed bandwidth), squelch (auto
//! noise squelch, off, or a level), de-emphasis and the audio filters
//! (high-pass, low-pass, notch).
//!
//! The defaults give the receiver that the port had before the settings:
//! 12.5 kHz, noise squelch, 300 Hz high-pass (CTCSS), 3 kHz low-pass.

use super::voice::{FS, Meter, clean, number, push_audio};
use rusty_air_sdr_core::{
    Complex32, Error, ModeId, Param, ParamKind, Receiver, Result, RxOutput, RxStatus,
};
use rusty_air_sdr_dsp::fir::lowpass_taps;
use rusty_air_sdr_dsp::util::{db_to_power, mean_power, power_to_db};
use rusty_air_sdr_dsp::{Biquad, ComplexFir, Deemphasis, FmDemod};

/// Butterworth 4th order as two biquads.
const Q1: f32 = 0.541_196;
const Q2: f32 = 1.306_563;
/// Below this channel power (dBFS) nothing is there at all.
const POWER_FLOOR_DB: f32 = -110.0;
/// Noise power (out-of-band, 1.0 = the deviation squared) that opens and closes the squelch.
const NOISE_OPEN: f32 = 0.02;
const NOISE_CLOSE: f32 = 0.05;

/// The channel width presets, as the C++ buttons "6.25 k", "12.5 k", "25 k".
pub const WIDTHS: [(&str, f32); 3] = [
    ("6.25 kHz", 6_250.0),
    ("12.5 kHz", 12_500.0),
    ("25 kHz", 25_000.0),
];
const WIDTH_CUSTOM: &str = "custom";
/// Limits of the typed bandwidth, Hz (the input is 48 kHz wide).
pub const BW_MIN: f32 = 1_000.0;
pub const BW_MAX: f32 = 40_000.0;

const SQUELCH: [&str; 3] = ["Auto", "Off", "Level"];
const DEEMPH: [(&str, f32); 4] = [
    ("off", 0.0),
    ("750 us", 750e-6),
    ("75 us", 75e-6),
    ("50 us", 50e-6),
];

/// How the squelch decides.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Squelch {
    /// Noise squelch: a carrier quiets the discriminator.
    Auto,
    /// Always open.
    Off,
    /// Open above a channel power, dBFS.
    Level,
}

/// The settings of the NFM receiver.
#[derive(Debug, Clone, PartialEq)]
pub struct NfmConfig {
    pub bandwidth_hz: f32,
    pub squelch: Squelch,
    pub squelch_db: f32,
    /// De-emphasis time constant in seconds; 0 = off.
    pub deemphasis_s: f32,
    /// Audio filters in Hz; 0 = off.
    pub highpass_hz: f32,
    pub lowpass_hz: f32,
    pub notch_hz: f32,
}

impl Default for NfmConfig {
    fn default() -> Self {
        NfmConfig {
            bandwidth_hz: 12_500.0,
            squelch: Squelch::Auto,
            squelch_db: -60.0,
            deemphasis_s: 0.0,
            highpass_hz: 300.0,
            lowpass_hz: 3_000.0,
            notch_hz: 0.0,
        }
    }
}

impl NfmConfig {
    /// The deviation that gives full audio level: 5 kHz from 12.5 kHz up, less for a narrower channel.
    fn deviation_hz(&self) -> f32 {
        (0.4 * self.bandwidth_hz).clamp(1_000.0, 5_000.0)
    }
    /// The discriminator noise above this frequency drives the noise squelch.
    fn noise_hz(&self) -> f32 {
        (0.56 * self.bandwidth_hz).clamp(2_000.0, 7_000.0)
    }
    fn width_name(&self) -> &'static str {
        WIDTHS
            .iter()
            .find(|w| (w.1 - self.bandwidth_hz).abs() < 0.5)
            .map_or(WIDTH_CUSTOM, |w| w.0)
    }
}

/// Narrowband FM voice.
pub struct NfmReceiver {
    cfg: NfmConfig,
    chan: ComplexFir,
    fm: FmDemod,
    nhp1: Biquad,
    nhp2: Biquad,
    noise: f32,
    power: f32,
    open: bool,
    /// A carrier quiets the discriminator (the test of the noise squelch, kept with the squelch off for the lock).
    quiet: bool,
    hang: u32,
    gain: f32,
    hp: Option<(Biquad, Biquad)>,
    lp: Option<(Biquad, Biquad)>,
    notch: Option<Biquad>,
    deemph: Option<(Deemphasis, f32)>,
    meter: Meter,
    buf: Vec<Complex32>,
    audio: Vec<f32>,
}

impl Default for NfmReceiver {
    fn default() -> Self {
        Self::new()
    }
}

fn pair(make: fn(f32, f32, f32) -> Biquad, hz: f32) -> Option<(Biquad, Biquad)> {
    (hz > 0.0).then(|| (make(FS, hz, Q1), make(FS, hz, Q2)))
}

impl NfmReceiver {
    pub fn new() -> Self {
        Self::with_config(NfmConfig::default())
    }

    pub fn with_config(cfg: NfmConfig) -> Self {
        let bw = cfg.bandwidth_hz;
        let noise_hz = cfg.noise_hz();
        // de-emphasis lowers the level: bring 1 kHz back to where it was
        let deemph = (cfg.deemphasis_s > 0.0).then(|| {
            let w = std::f32::consts::TAU * 1_000.0 * cfg.deemphasis_s;
            (Deemphasis::new(FS, cfg.deemphasis_s), (1.0 + w * w).sqrt())
        });
        NfmReceiver {
            chan: ComplexFir::new(lowpass_taps(0.5 * bw / FS, 0.2 * bw / FS)),
            fm: FmDemod::new(FS, cfg.deviation_hz()),
            nhp1: Biquad::highpass(FS, noise_hz, Q1),
            nhp2: Biquad::highpass(FS, noise_hz, Q2),
            noise: 1.0,
            power: 0.0,
            open: false,
            quiet: false,
            hang: 0,
            gain: 0.0,
            hp: pair(Biquad::highpass, cfg.highpass_hz),
            lp: pair(Biquad::lowpass, cfg.lowpass_hz),
            notch: (cfg.notch_hz > 0.0).then(|| Biquad::notch(FS, cfg.notch_hz, 8.0)),
            deemph,
            meter: Meter::new(bw),
            buf: Vec::new(),
            audio: Vec::new(),
            cfg,
        }
    }

    pub fn config(&self) -> &NfmConfig {
        &self.cfg
    }

    /// Smoothed out-of-band noise of the discriminator (for diagnostics).
    pub fn noise(&self) -> f32 {
        self.noise
    }

    /// True when the squelch is open.
    pub fn is_open(&self) -> bool {
        self.open
    }

    /// Build the filters again for a new configuration; the squelch state stays.
    fn apply(&mut self, cfg: NfmConfig) {
        let (open, gain, hang) = (self.open, self.gain, self.hang);
        *self = NfmReceiver::with_config(cfg);
        (self.open, self.gain, self.hang) = (open, gain, hang);
    }
}

fn choice<T: Copy>(key: &str, value: &str, options: &[(&str, T)]) -> Result<T> {
    let v = value.trim();
    options
        .iter()
        .find(|o| o.0.eq_ignore_ascii_case(v))
        .map(|o| o.1)
        .ok_or_else(|| Error::Format(format!("{key}: \"{value}\" is not one of the choices")))
}

fn names<T>(options: &[(&str, T)]) -> ParamKind {
    ParamKind::Choice(options.iter().map(|o| o.0.to_owned()).collect())
}

impl Receiver for NfmReceiver {
    fn mode(&self) -> ModeId {
        crate::analog::NFM
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        self.chan.process(iq, &mut self.buf);
        self.meter.update(iq, mean_power(&self.buf));
        self.audio.clear();
        let k = 1.0 / (0.02 * FS);
        let floor = db_to_power(POWER_FLOOR_DB);
        let level = db_to_power(self.cfg.squelch_db);
        let ramp = 1.0 / (0.005 * FS);
        for &x in &self.buf {
            let p = x.norm_sqr();
            self.power += ((if p.is_finite() { p } else { 0.0 }) - self.power) * k;
            let a = self.fm.process_sample(x);
            let n = self.nhp2.process_sample(self.nhp1.process_sample(a));
            self.noise += (n * n - self.noise) * k;
            if !self.noise.is_finite() || !self.power.is_finite() {
                self.noise = 1.0;
                self.power = 0.0;
            }
            self.quiet = self.noise < if self.quiet { NOISE_CLOSE } else { NOISE_OPEN }
                && self.power > floor;
            let pass = match self.cfg.squelch {
                // Noise squelch: a carrier quiets the discriminator; nothing at all keeps it closed.
                Squelch::Auto => {
                    self.noise < if self.open { NOISE_CLOSE } else { NOISE_OPEN }
                        && self.power > floor
                }
                Squelch::Off => true,
                // 3 dB of hysteresis below the level
                Squelch::Level => self.power > if self.open { 0.5 * level } else { level },
            };
            if pass {
                self.open = true;
                self.hang = (0.15 * FS) as u32;
            } else if self.hang > 0 {
                self.hang -= 1;
            } else {
                self.open = false;
            }
            let want = if self.open { 1.0 } else { 0.0 };
            self.gain = if want > self.gain {
                (self.gain + ramp).min(want)
            } else {
                (self.gain - ramp).max(want)
            };
            let mut v = a;
            if let Some((d, makeup)) = &mut self.deemph {
                v = d.process_sample(v) * *makeup;
            }
            if let Some((a1, a2)) = &mut self.lp {
                v = a2.process_sample(a1.process_sample(v));
            }
            if let Some((a1, a2)) = &mut self.hp {
                v = a2.process_sample(a1.process_sample(v));
            }
            if let Some(nf) = &mut self.notch {
                v = nf.process_sample(v);
            }
            self.audio.push(clean(0.7 * v * self.gain));
        }
        push_audio(out, &self.audio);
    }

    fn status(&self) -> RxStatus {
        let width = self.cfg.bandwidth_hz / 1e3;
        let state = match (self.cfg.squelch, self.open) {
            (Squelch::Off, _) => "squelch off",
            (_, true) => "squelch open",
            (_, false) => "squelch closed",
        };
        RxStatus {
            // squelch off passes noise too: the lock is the carrier, not the open gate
            locked: if self.cfg.squelch == Squelch::Off {
                self.quiet
            } else {
                self.open
            },
            level_db: self.meter.level_db,
            snr_db: self.meter.snr_db(),
            text: format!(
                "{state}, {width} kHz, {:.1} dBFS",
                power_to_db(self.power.max(1e-20))
            ),
            decodes: 0,
        }
    }

    fn reset(&mut self) {
        *self = NfmReceiver::with_config(self.cfg.clone());
    }

    fn params(&self) -> Vec<Param> {
        let c = &self.cfg;
        let p = |key: &str, label: &str, value: String, kind: ParamKind| Param {
            key: key.into(),
            label: label.into(),
            value,
            kind,
        };
        let hz = |max: f32| ParamKind::Float {
            min: 0.0,
            max: f64::from(max),
        };
        let mut widths: Vec<String> = WIDTHS.iter().map(|w| w.0.to_owned()).collect();
        widths.push(WIDTH_CUSTOM.to_owned());
        let sq = match c.squelch {
            Squelch::Auto => SQUELCH[0],
            Squelch::Off => SQUELCH[1],
            Squelch::Level => SQUELCH[2],
        };
        let de = DEEMPH
            .iter()
            .find(|d| (d.1 - c.deemphasis_s).abs() < 1e-9)
            .map_or("off", |d| d.0);
        vec![
            p(
                "width",
                "Channel width",
                c.width_name().into(),
                ParamKind::Choice(widths),
            ),
            p(
                "bandwidth_khz",
                "Bandwidth (kHz)",
                format!("{}", c.bandwidth_hz / 1e3),
                ParamKind::Float {
                    min: f64::from(BW_MIN) / 1e3,
                    max: f64::from(BW_MAX) / 1e3,
                },
            ),
            p(
                "squelch",
                "Squelch",
                sq.into(),
                ParamKind::Choice(SQUELCH.iter().map(|s| (*s).to_owned()).collect()),
            ),
            p(
                "squelch_db",
                "Squelch level (dBFS)",
                format!("{}", c.squelch_db),
                ParamKind::Float {
                    min: -120.0,
                    max: 0.0,
                },
            ),
            p("deemphasis", "De-emphasis", de.into(), names(&DEEMPH)),
            p(
                "highpass_hz",
                "Audio high-pass (Hz, 0 = off)",
                format!("{}", c.highpass_hz),
                hz(1_000.0),
            ),
            p(
                "lowpass_hz",
                "Audio low-pass (Hz, 0 = off)",
                format!("{}", c.lowpass_hz),
                hz(8_000.0),
            ),
            p(
                "notch_hz",
                "Audio notch (Hz, 0 = off)",
                format!("{}", c.notch_hz),
                hz(8_000.0),
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let mut c = self.cfg.clone();
        match key {
            "width" => {
                if !value.trim().eq_ignore_ascii_case(WIDTH_CUSTOM) {
                    c.bandwidth_hz = choice(key, value, &WIDTHS)?;
                }
            }
            "bandwidth_khz" => {
                c.bandwidth_hz = 1e3 * number(key, value, BW_MIN / 1e3, BW_MAX / 1e3)?
            }
            "squelch" => {
                c.squelch = choice(
                    key,
                    value,
                    &[
                        (SQUELCH[0], Squelch::Auto),
                        (SQUELCH[1], Squelch::Off),
                        (SQUELCH[2], Squelch::Level),
                    ],
                )?
            }
            "squelch_db" => c.squelch_db = number(key, value, -120.0, 0.0)?,
            "deemphasis" => c.deemphasis_s = choice(key, value, &DEEMPH)?,
            "highpass_hz" => c.highpass_hz = number(key, value, 0.0, 1_000.0)?,
            "lowpass_hz" => c.lowpass_hz = number(key, value, 0.0, 8_000.0)?,
            "notch_hz" => c.notch_hz = number(key, value, 0.0, 8_000.0)?,
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        if c != self.cfg {
            self.apply(c);
        }
        Ok(())
    }
}
