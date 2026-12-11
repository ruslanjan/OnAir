// SPDX-License-Identifier: GPL-3.0-or-later
//! USB / LSB voice and CW at 48 kHz.
//!
//! Voice uses the Weaver demodulator of `rusty-air-sdr-dsp`. CW is the CW / CW-L
//! demodulator of the C++ general receiver (`core/src/general/general_rx.cpp`):
//! a narrow filter on the dial frequency, then the signal moved up by the
//! pitch. In the LSB mode the signal is mirrored first (CW-L), so the note
//! falls as the signal rises.

use super::voice::{FS, Meter, clean, float_param, number, push_audio};
use rusty_air_sdr_core::{Complex32, Error, ModeId, Param, Receiver, Result, RxOutput, RxStatus};
use rusty_air_sdr_dsp::fir::lowpass_taps;
use rusty_air_sdr_dsp::util::mean_power;
use rusty_air_sdr_dsp::{Agc, ComplexFir, Nco, Sideband, SsbDemod};

const SSB_LOW: f32 = 200.0;
const SSB_HIGH: f32 = 3_000.0;
/// Limits of the two cuts, Hz.
const SSB_LOW_RANGE: (f32, f32) = (0.0, 1_000.0);
const SSB_HIGH_RANGE: (f32, f32) = (1_500.0, 6_000.0);
/// CW: the note of a signal on the dial frequency, Hz (C++ default and limits).
const CW_PITCH: f32 = 700.0;
const CW_PITCH_RANGE: (f32, f32) = (200.0, 1_500.0);
/// CW filter widths, Hz (`kCwW` of the C++).
const CW_WIDTHS: [&str; 4] = ["100", "250", "500", "1000"];
const CW_WIDTH: f32 = 500.0;

/// The settings of the receiver (kept over a reset).
#[derive(Debug, Clone, Copy, PartialEq)]
struct Config {
    low_hz: f32,
    high_hz: f32,
    cw: bool,
    pitch_hz: f32,
    cw_width_hz: f32,
}

/// The CW path: narrow low-pass on the dial frequency, then the beat oscillator.
struct CwPath {
    lp: ComplexFir,
    bfo: Nco,
    buf: Vec<Complex32>,
}

/// USB / LSB: 2.8 kHz (200 .. 3000 Hz) Weaver demodulator, AGC; or CW.
pub struct SsbReceiver {
    mode: ModeId,
    cfg: Config,
    ssb: SsbDemod,
    cw: Option<CwPath>,
    agc: Agc,
    meter: Meter,
    audio: Vec<f32>,
}

impl SsbReceiver {
    /// `mode` is `crate::analog::USB` or `crate::analog::LSB` (anything else gives USB).
    pub fn new(mode: ModeId) -> Self {
        Self::with_band(mode, SSB_LOW, SSB_HIGH)
    }

    /// SSB with the audio band `low_hz` .. `high_hz`.
    pub fn with_band(mode: ModeId, low_hz: f32, high_hz: f32) -> Self {
        Self::build(
            mode,
            Config {
                low_hz,
                high_hz,
                cw: false,
                pitch_hz: CW_PITCH,
                cw_width_hz: CW_WIDTH,
            },
        )
    }

    fn build(mode: ModeId, cfg: Config) -> Self {
        let cfg = Config {
            low_hz: cfg.low_hz.clamp(SSB_LOW_RANGE.0, SSB_LOW_RANGE.1),
            high_hz: cfg.high_hz.clamp(SSB_HIGH_RANGE.0, SSB_HIGH_RANGE.1),
            pitch_hz: cfg.pitch_hz.clamp(CW_PITCH_RANGE.0, CW_PITCH_RANGE.1),
            cw_width_hz: cfg.cw_width_hz.clamp(100.0, 1_000.0),
            cw: cfg.cw,
        };
        let (mode, sb) = if mode == crate::analog::LSB {
            (crate::analog::LSB, Sideband::Lower)
        } else {
            (crate::analog::USB, Sideband::Upper)
        };
        let cw = cfg.cw.then(|| {
            let half = 0.5 * cfg.cw_width_hz;
            // The transition is not under 200 Hz: a sharper filter costs too
            // much on a small computer and rings on the keying.
            let taps = lowpass_taps(half / FS, half.max(200.0) / FS);
            CwPath {
                lp: ComplexFir::new(taps),
                bfo: Nco::new(f64::from(FS), f64::from(cfg.pitch_hz)),
                buf: Vec::new(),
            }
        });
        let band = if cfg.cw {
            cfg.cw_width_hz
        } else {
            cfg.high_hz - cfg.low_hz
        };
        SsbReceiver {
            mode,
            cfg,
            ssb: SsbDemod::new(FS, sb, cfg.low_hz, cfg.high_hz),
            cw,
            // CW keys on and off: a slower release, so the noise does not
            // rise in every gap between two elements.
            agc: if cfg.cw {
                Agc::new(FS, 0.5, 0.005, 3.0, 1000.0)
            } else {
                Agc::new(FS, 0.5, 0.01, 1.0, 1000.0)
            },
            meter: Meter::new(band),
            audio: Vec::new(),
        }
    }
}

impl Receiver for SsbReceiver {
    fn mode(&self) -> ModeId {
        self.mode
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        if let Some(cw) = &mut self.cw {
            cw.lp.process(iq, &mut cw.buf);
            self.meter.update(iq, mean_power(&cw.buf));
            let mirror = self.mode == crate::analog::LSB;
            self.audio.clear();
            for &b in &cw.buf {
                let b = if mirror { b.conj() } else { b };
                self.audio.push((b * cw.bfo.next_sample()).re);
            }
        } else {
            self.ssb.process(iq, &mut self.audio);
            // The real output holds half the power of the complex pass band.
            self.meter.update(iq, 2.0 * mean_power(&self.audio));
        }
        for v in self.audio.iter_mut() {
            *v = clean(self.agc.process_sample(*v));
        }
        push_audio(out, &self.audio);
    }

    fn status(&self) -> RxStatus {
        let snr = self.meter.snr_db();
        let locked = snr.is_some_and(|s| s > 6.0);
        RxStatus {
            locked,
            level_db: self.meter.level_db,
            snr_db: snr,
            text: if locked {
                "signal".into()
            } else {
                "noise".into()
            },
            decodes: 0,
        }
    }

    fn reset(&mut self) {
        *self = SsbReceiver::build(self.mode, self.cfg);
    }

    fn params(&self) -> Vec<Param> {
        let c = &self.cfg;
        vec![
            Param::choice(
                "detector",
                "Detector",
                if c.cw { "CW" } else { "Voice" },
                &["Voice", "CW"],
            ),
            float_param(
                "low_cut_hz",
                "Low cut (Hz)",
                c.low_hz,
                SSB_LOW_RANGE.0,
                SSB_LOW_RANGE.1,
            ),
            float_param(
                "high_cut_hz",
                "High cut (Hz)",
                c.high_hz,
                SSB_HIGH_RANGE.0,
                SSB_HIGH_RANGE.1,
            ),
            float_param(
                "cw_pitch_hz",
                "CW pitch (Hz)",
                c.pitch_hz,
                CW_PITCH_RANGE.0,
                CW_PITCH_RANGE.1,
            ),
            Param::choice(
                "cw_width_hz",
                "CW filter (Hz)",
                &format!("{}", c.cw_width_hz),
                &CW_WIDTHS,
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let mut c = self.cfg;
        match key {
            "detector" => {
                c.cw = match value.trim() {
                    "Voice" => false,
                    "CW" => true,
                    _ => return Err(Error::Format(format!("detector: \"{value}\""))),
                }
            }
            "low_cut_hz" => c.low_hz = number(key, value, SSB_LOW_RANGE.0, SSB_LOW_RANGE.1)?,
            "high_cut_hz" => c.high_hz = number(key, value, SSB_HIGH_RANGE.0, SSB_HIGH_RANGE.1)?,
            "cw_pitch_hz" => c.pitch_hz = number(key, value, CW_PITCH_RANGE.0, CW_PITCH_RANGE.1)?,
            "cw_width_hz" => {
                if !CW_WIDTHS.contains(&value.trim()) {
                    return Err(Error::Format(format!("cw_width_hz: \"{value}\"")));
                }
                c.cw_width_hz = number(key, value, 100.0, 1_000.0)?;
            }
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        if c != self.cfg {
            *self = SsbReceiver::build(self.mode, c);
        }
        Ok(())
    }
}
