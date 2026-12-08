// SPDX-License-Identifier: GPL-3.0-or-later
//! Voice receivers at 48 kHz: NFM, AM, USB and LSB.
//!
//! Port of the VFO channel of `core/src/engine/vfo.cpp` (channel filter, then
//! per-mode demodulator, AGC and squelch). Changes from the C++: the NFM
//! squelch is a noise squelch (out-of-band discriminator noise) with an
//! absolute power floor instead of a fixed dBFS threshold, the NFM audio gets
//! a 300 Hz high-pass (CTCSS) and a 3 kHz low-pass, AM carrier presence comes
//! from a carrier PLL, and SSB uses the Weaver demodulator of `onair-dsp`.

use onair_core::{AudioBlock, Complex32, ModeId, Receiver, RxOutput, RxStatus};
use onair_dsp::fir::lowpass_taps;
use onair_dsp::util::{mean_power, power_to_db};
use onair_dsp::{Agc, AmDemod, Biquad, ComplexFir, DcBlocker, FmDemod, Pll, Sideband, SsbDemod};

const FS: f32 = 48_000.0;
const RATE: u32 = 48_000;
/// Butterworth 4th order as two biquads.
const Q1: f32 = 0.541_196;
const Q2: f32 = 1.306_563;
/// Below this channel power (dBFS) nothing is there at all.
const POWER_FLOOR_DB: f32 = -110.0;

/// The band the input noise is assumed to fill: the engine's resampler keeps
/// 80 % of the 48 kHz.
const NOISE_BW: f32 = 0.8 * FS;

/// Channel level, and an SNR estimate from the power inside the receiver's
/// pass band against the power outside it (taken as noise only).
#[derive(Debug, Clone)]
struct Meter {
    level_db: f32,
    band_hz: f32,
    p_all: f32,
    p_band: f32,
}

impl Meter {
    fn new(band_hz: f32) -> Self {
        Meter {
            level_db: -200.0,
            band_hz: band_hz.clamp(100.0, 0.5 * NOISE_BW),
            p_all: 0.0,
            p_band: 0.0,
        }
    }
    /// `band_power`: mean power of the block inside the pass band (complex-equivalent).
    fn update(&mut self, block: &[Complex32], band_power: f32) {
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
    fn snr_db(&self) -> Option<f32> {
        if self.p_all <= 0.0 {
            return None;
        }
        let noise = (self.p_all - self.p_band).max(self.p_all * 1e-9) * self.band_hz
            / (NOISE_BW - self.band_hz);
        let snr = power_to_db((self.p_band - noise).max(1e-30) / noise);
        snr.is_finite().then_some(snr.max(0.0))
    }
}

fn push_audio(out: &mut RxOutput, audio: &[f32]) {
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

fn clean(v: f32) -> f32 {
    if v.is_finite() {
        v.clamp(-1.0, 1.0)
    } else {
        0.0
    }
}

// ---------------------------------------------------------------- NFM

/// Narrowband FM: 12.5 kHz channel, 5 kHz deviation, noise squelch.
pub struct NfmReceiver {
    chan: ComplexFir,
    fm: FmDemod,
    nhp1: Biquad,
    nhp2: Biquad,
    noise: f32,
    power: f32,
    open: bool,
    hang: u32,
    gain: f32,
    hp1: Biquad,
    hp2: Biquad,
    lp1: Biquad,
    lp2: Biquad,
    meter: Meter,
    buf: Vec<Complex32>,
    audio: Vec<f32>,
}

/// Noise power (out-of-band, 1.0 = 5 kHz deviation squared) that opens and closes the squelch.
const NOISE_OPEN: f32 = 0.02;
const NOISE_CLOSE: f32 = 0.05;

impl Default for NfmReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl NfmReceiver {
    pub fn new() -> Self {
        NfmReceiver {
            chan: ComplexFir::new(lowpass_taps(6_250.0 / FS, 2_500.0 / FS)),
            fm: FmDemod::new(FS, 5_000.0),
            nhp1: Biquad::highpass(FS, 7_000.0, Q1),
            nhp2: Biquad::highpass(FS, 7_000.0, Q2),
            noise: 1.0,
            power: 0.0,
            open: false,
            hang: 0,
            gain: 0.0,
            hp1: Biquad::highpass(FS, 300.0, Q1),
            hp2: Biquad::highpass(FS, 300.0, Q2),
            lp1: Biquad::lowpass(FS, 3_000.0, Q1),
            lp2: Biquad::lowpass(FS, 3_000.0, Q2),
            meter: Meter::new(12_500.0),
            buf: Vec::new(),
            audio: Vec::new(),
        }
    }

    /// Smoothed out-of-band noise of the discriminator (for diagnostics).
    pub fn noise(&self) -> f32 {
        self.noise
    }

    /// True when the squelch is open.
    pub fn is_open(&self) -> bool {
        self.open
    }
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
        let floor = onair_dsp::util::db_to_power(POWER_FLOOR_DB);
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
            // Noise squelch: a carrier quiets the discriminator; nothing at all keeps it closed.
            let quiet = self.noise < if self.open { NOISE_CLOSE } else { NOISE_OPEN };
            if quiet && self.power > floor {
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
            let v = self.lp2.process_sample(self.lp1.process_sample(a));
            let v = self.hp2.process_sample(self.hp1.process_sample(v));
            self.audio.push(clean(0.7 * v * self.gain));
        }
        push_audio(out, &self.audio);
    }

    fn status(&self) -> RxStatus {
        RxStatus {
            locked: self.open,
            level_db: self.meter.level_db,
            snr_db: self.meter.snr_db(),
            text: if self.open {
                "squelch open".into()
            } else {
                "squelch closed".into()
            },
            decodes: 0,
        }
    }

    fn reset(&mut self) {
        *self = NfmReceiver::new();
    }
}

// ---------------------------------------------------------------- AM

/// AM: 10 kHz channel, envelope, DC block, AGC; carrier lock from a PLL.
pub struct AmReceiver {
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
        AmReceiver {
            chan: ComplexFir::new(lowpass_taps(5_000.0 / FS, 2_000.0 / FS)),
            am: AmDemod::new(FS),
            dc: DcBlocker::new(FS, 30.0),
            agc: Agc::new(FS, 0.5, 0.005, 0.5, 100.0),
            pll: Pll::new(FS, 0.0, 30.0, 3_000.0),
            meter: Meter::new(10_000.0),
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
        *self = AmReceiver::new();
    }
}

// ---------------------------------------------------------------- SSB

/// USB / LSB: 2.8 kHz (200 .. 3000 Hz) Weaver demodulator, AGC.
pub struct SsbReceiver {
    mode: ModeId,
    ssb: SsbDemod,
    agc: Agc,
    meter: Meter,
    audio: Vec<f32>,
}

const SSB_LOW: f32 = 200.0;
const SSB_HIGH: f32 = 3_000.0;

impl SsbReceiver {
    /// `mode` is `crate::analog::USB` or `crate::analog::LSB` (anything else gives USB).
    pub fn new(mode: ModeId) -> Self {
        let (mode, sb) = if mode == crate::analog::LSB {
            (crate::analog::LSB, Sideband::Lower)
        } else {
            (crate::analog::USB, Sideband::Upper)
        };
        SsbReceiver {
            mode,
            ssb: SsbDemod::new(FS, sb, SSB_LOW, SSB_HIGH),
            agc: Agc::new(FS, 0.5, 0.01, 1.0, 1000.0),
            meter: Meter::new(SSB_HIGH - SSB_LOW),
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
        *self = SsbReceiver::new(self.mode);
    }
}
