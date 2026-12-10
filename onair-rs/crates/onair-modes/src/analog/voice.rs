// SPDX-License-Identifier: GPL-3.0-or-later
//! Voice receivers at 48 kHz: NFM, AM, USB and LSB.
//!
//! Port of the VFO channel of `core/src/engine/vfo.cpp` (channel filter, then
//! per-mode demodulator, AGC and squelch). Changes from the C++: the NFM
//! squelch is a noise squelch (out-of-band discriminator noise) with an
//! absolute power floor instead of a fixed dBFS threshold, the NFM audio gets
//! a 300 Hz high-pass (CTCSS) and a 3 kHz low-pass, AM carrier presence comes
//! from a carrier PLL, and SSB uses the Weaver demodulator of `onair-dsp`.

use onair_core::{
    AudioBlock, Complex32, Error, ModeId, Param, ParamKind, Receiver, Result, RxOutput, RxStatus,
};
use onair_dsp::fir::lowpass_taps;
use onair_dsp::util::{mean_power, power_to_db};
use onair_dsp::{Agc, AmDemod, ComplexFir, DcBlocker, Pll, Sideband, SsbDemod};

pub(super) const FS: f32 = 48_000.0;
pub(super) const RATE: u32 = 48_000;

/// The band the input noise is assumed to fill: the engine's resampler keeps
/// 80 % of the 48 kHz.
const NOISE_BW: f32 = 0.8 * FS;

/// Channel level, and an SNR estimate from the power inside the receiver's
/// pass band against the power outside it (taken as noise only).
#[derive(Debug, Clone)]
pub(super) struct Meter {
    pub(super) level_db: f32,
    band_hz: f32,
    p_all: f32,
    p_band: f32,
}

impl Meter {
    pub(super) fn new(band_hz: f32) -> Self {
        Meter {
            level_db: -200.0,
            band_hz: band_hz.clamp(100.0, 0.5 * NOISE_BW),
            p_all: 0.0,
            p_band: 0.0,
        }
    }
    /// `band_power`: mean power of the block inside the pass band (complex-equivalent).
    pub(super) fn update(&mut self, block: &[Complex32], band_power: f32) {
        if block.is_empty() {
            return;
        }
        let p = mean_power(block);
        let db = power_to_db(p);
        self.level_db = if self.level_db <= -199.0 {
            db
        } else {
            self.level_db + 0.3 * (db - self.level_db)
        };
        let k = 1.0 - (-(block.len() as f32) / (0.2 * FS)).exp();
        self.p_all += (p - self.p_all) * k;
        self.p_band += (band_power - self.p_band) * k;
        if !self.p_all.is_finite() || !self.p_band.is_finite() || !self.level_db.is_finite() {
            *self = Meter::new(self.band_hz);
        }
    }
    pub(super) fn snr_db(&self) -> Option<f32> {
        if self.p_all <= 0.0 {
            return None;
        }
        let noise = (self.p_all - self.p_band).max(self.p_all * 1e-9) * self.band_hz
            / (NOISE_BW - self.band_hz);
        let snr = power_to_db((self.p_band - noise).max(1e-30) / noise);
        snr.is_finite().then_some(snr.max(0.0))
    }
}

pub(super) fn push_audio(out: &mut RxOutput, audio: &[f32]) {
    if audio.is_empty() {
        return;
    }
    match &mut out.audio {
        Some(a) if a.rate == RATE && a.channels == 1 => a.samples.extend_from_slice(audio),
        _ => {
            out.audio = Some(AudioBlock {
                rate: RATE,
                channels: 1,
                samples: audio.to_vec(),
            })
        }
    }
}

pub(super) fn clean(v: f32) -> f32 {
    if v.is_finite() {
        v.clamp(-1.0, 1.0)
    } else {
        0.0
    }
}

/// Limits of the AM channel width, Hz.
const AM_BW: (f32, f32) = (2_000.0, 20_000.0);

/// A setting's number, checked against its range.
pub(super) fn number(key: &str, value: &str, min: f32, max: f32) -> Result<f32> {
    match value.trim().parse::<f32>() {
        Ok(v) if v.is_finite() && v >= min && v <= max => Ok(v),
        _ => Err(Error::Format(format!(
            "{key}: \"{value}\" is not a number from {min} to {max}"
        ))),
    }
}

pub(super) fn float_param(key: &str, label: &str, value: f32, min: f32, max: f32) -> Param {
    Param {
        key: key.into(),
        label: label.into(),
        value: format!("{value}"),
        kind: ParamKind::Float {
            min: f64::from(min),
            max: f64::from(max),
        },
    }
}

// ---------------------------------------------------------------- AM

/// AM: 10 kHz channel, envelope, DC block, AGC; carrier lock from a PLL.
pub struct AmReceiver {
    bandwidth_hz: f32,
    chan: ComplexFir,
    am: AmDemod,
    dc: DcBlocker<f32>,
    agc: Agc,
    pll: Pll,
    meter: Meter,
    buf: Vec<Complex32>,
    audio: Vec<f32>,
}

impl Default for AmReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl AmReceiver {
    pub fn new() -> Self {
        Self::with_bandwidth(10_000.0)
    }

    /// AM with a channel this wide, Hz (2 to 20 kHz).
    pub fn with_bandwidth(bandwidth_hz: f32) -> Self {
        let bw = bandwidth_hz.clamp(AM_BW.0, AM_BW.1);
        AmReceiver {
            bandwidth_hz: bw,
            chan: ComplexFir::new(lowpass_taps(0.5 * bw / FS, 0.2 * bw / FS)),
            am: AmDemod::new(FS),
            dc: DcBlocker::new(FS, 30.0),
            agc: Agc::new(FS, 0.5, 0.005, 0.5, 100.0),
            pll: Pll::new(FS, 0.0, 30.0, 3_000.0),
            meter: Meter::new(bw),
            buf: Vec::new(),
            audio: Vec::new(),
        }
    }
}

impl Receiver for AmReceiver {
    fn mode(&self) -> ModeId {
        crate::analog::AM
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        self.chan.process(iq, &mut self.buf);
        self.meter.update(iq, mean_power(&self.buf));
        self.audio.clear();
        for &x in &self.buf {
            self.pll.process_complex(x);
            let a = self.am.process_sample(x);
            let a = self.dc.process_sample(a);
            self.audio.push(clean(self.agc.process_sample(a)));
        }
        push_audio(out, &self.audio);
    }

    fn status(&self) -> RxStatus {
        let locked = self.pll.is_locked();
        RxStatus {
            locked,
            level_db: self.meter.level_db,
            snr_db: self.meter.snr_db(),
            text: if locked {
                format!("carrier {:+.0} Hz", self.pll.frequency_hz())
            } else {
                "no carrier".into()
            },
            decodes: 0,
        }
    }

    fn reset(&mut self) {
        *self = AmReceiver::with_bandwidth(self.bandwidth_hz);
    }

    fn params(&self) -> Vec<Param> {
        vec![float_param(
            "bandwidth_khz",
            "Bandwidth (kHz)",
            self.bandwidth_hz / 1e3,
            AM_BW.0 / 1e3,
            AM_BW.1 / 1e3,
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "bandwidth_khz" => {
                let bw = 1e3 * number(key, value, AM_BW.0 / 1e3, AM_BW.1 / 1e3)?;
                if bw != self.bandwidth_hz {
                    *self = AmReceiver::with_bandwidth(bw);
                }
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }
}

// ---------------------------------------------------------------- SSB

/// USB / LSB: 2.8 kHz (200 .. 3000 Hz) Weaver demodulator, AGC.
pub struct SsbReceiver {
    mode: ModeId,
    low_hz: f32,
    high_hz: f32,
    ssb: SsbDemod,
    agc: Agc,
    meter: Meter,
    audio: Vec<f32>,
}

const SSB_LOW: f32 = 200.0;
const SSB_HIGH: f32 = 3_000.0;
/// Limits of the two cuts, Hz.
const SSB_LOW_RANGE: (f32, f32) = (0.0, 1_000.0);
const SSB_HIGH_RANGE: (f32, f32) = (1_500.0, 6_000.0);

impl SsbReceiver {
    /// `mode` is `crate::analog::USB` or `crate::analog::LSB` (anything else gives USB).
    pub fn new(mode: ModeId) -> Self {
        Self::with_band(mode, SSB_LOW, SSB_HIGH)
    }

    /// SSB with the audio band `low_hz` .. `high_hz`.
    pub fn with_band(mode: ModeId, low_hz: f32, high_hz: f32) -> Self {
        let low_hz = low_hz.clamp(SSB_LOW_RANGE.0, SSB_LOW_RANGE.1);
        let high_hz = high_hz.clamp(SSB_HIGH_RANGE.0, SSB_HIGH_RANGE.1);
        let (mode, sb) = if mode == crate::analog::LSB {
            (crate::analog::LSB, Sideband::Lower)
        } else {
            (crate::analog::USB, Sideband::Upper)
        };
        SsbReceiver {
            mode,
            low_hz,
            high_hz,
            ssb: SsbDemod::new(FS, sb, low_hz, high_hz),
            agc: Agc::new(FS, 0.5, 0.01, 1.0, 1000.0),
            meter: Meter::new(high_hz - low_hz),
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
        self.ssb.process(iq, &mut self.audio);
        // The real output holds half the power of the complex pass band.
        self.meter.update(iq, 2.0 * mean_power(&self.audio));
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
        *self = SsbReceiver::with_band(self.mode, self.low_hz, self.high_hz);
    }

    fn params(&self) -> Vec<Param> {
        vec![
            float_param(
                "low_cut_hz",
                "Low cut (Hz)",
                self.low_hz,
                SSB_LOW_RANGE.0,
                SSB_LOW_RANGE.1,
            ),
            float_param(
                "high_cut_hz",
                "High cut (Hz)",
                self.high_hz,
                SSB_HIGH_RANGE.0,
                SSB_HIGH_RANGE.1,
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let (mut low, mut high) = (self.low_hz, self.high_hz);
        match key {
            "low_cut_hz" => low = number(key, value, SSB_LOW_RANGE.0, SSB_LOW_RANGE.1)?,
            "high_cut_hz" => high = number(key, value, SSB_HIGH_RANGE.0, SSB_HIGH_RANGE.1)?,
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        if (low, high) != (self.low_hz, self.high_hz) {
            *self = SsbReceiver::with_band(self.mode, low, high);
        }
        Ok(())
    }
}
