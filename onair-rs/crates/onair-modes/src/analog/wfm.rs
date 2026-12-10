// SPDX-License-Identifier: GPL-3.0-or-later
//! FM broadcast receiver: discriminator, 19 kHz pilot PLL, stereo decoder
//! with blend by pilot level, de-emphasis, and RDS (57 kHz BPSK, 1187.5 bit/s
//! biphase, differential).
//!
//! Port of `core/src/fm/fm_rx.cpp`:
//!
//! ```text
//! 240 kHz IQ -> FM discriminator -> MPX (1.0 = 75 kHz)
//! MPX -> pilot band-pass -> PLL (phase p)
//!     -> (MPX, MPX * -2 sin 2p) -> 15 kHz low-pass, /5 -> matrix -> de-emphasis -> 48 kHz stereo
//!     -> MPX * exp(-j 3p) -> 19 kHz -> low-pass -> Costas + matched filter -> bits -> RdsDecoder
//! ```
//!
//! Not ported (later work): the station finder, the multipath equaliser, the
//! click suppressor, the adjacent-station canceller, SCA/RDS2 subcarriers,
//! TMC, RT+, the MPX spectrum and BS.412 meters.

use super::rds::{RdsDecoder, RdsEvent};
use onair_core::{AudioBlock, Complex32, Decode, Error, ModeId, Param, ParamKind, Receiver, Result, RxOutput, RxStatus};
use onair_dsp::demod::TAU_50US;
use onair_dsp::fir::lowpass_taps;
use onair_dsp::util::{mean_power, power_to_db};
use onair_dsp::{Biquad, ComplexFir, Deemphasis, FirDecimator, FmDemod, Pll, Resampler};
use std::f64::consts::{PI, TAU};

const FS: f32 = 240_000.0;
const AUDIO_RATE: u32 = 48_000;
const DECIM: usize = 5;
const RDS_RATE: f64 = 19_000.0;
const RDS_BAUD: f64 = 1187.5;
/// Pilot amplitude (MPX units, 1.0 = 75 kHz) for full stereo, and the least one for any.
const PILOT_FULL: f32 = 0.06;
const PILOT_MIN: f32 = 0.02;

/// RDS symbol demodulator at 16 samples per symbol: carrier phase (Costas
/// loop at the symbol rate), matched filter, bit timing by the energy of the
/// 16 sampling phases.
#[derive(Debug, Clone)]
struct RdsDemod {
    costas_ph: f64,
    costas_fr: f64,
    mf: [Complex32; 16],
    tpl: [f32; 16],
    pos: usize,
    sample_idx: usize,
    best: usize,
    since: u32,
    energy: [f32; 16],
    prev_sym: bool,
    sym_avg: f32,
}

impl RdsDemod {
    fn new() -> Self {
        let mut tpl = [0.0; 16];
        for (k, t) in tpl.iter_mut().enumerate() {
            *t = (TAU * (k as f64 + 0.5) / 16.0).sin() as f32;
        }
        RdsDemod {
            costas_ph: 0.0,
            costas_fr: 0.0,
            mf: [Complex32::default(); 16],
            tpl,
            pos: 0,
            sample_idx: 0,
            best: 0,
            since: 0,
            energy: [0.0; 16],
            prev_sym: false,
            sym_avg: 0.01,
        }
    }

    fn reset_carrier(&mut self) {
        self.costas_ph = 0.0;
        self.costas_fr = 0.0;
    }

    /// One sample at 19 kHz; returns a data bit when a symbol is complete.
    fn sample(&mut self, z: Complex32, synced: bool) -> Option<bool> {
        let z = if z.re.is_finite() && z.im.is_finite() {
            z
        } else {
            Complex32::default()
        };
        let r = z * Complex32::from_polar(1.0, -self.costas_ph as f32);
        self.costas_ph = (self.costas_ph + self.costas_fr + PI).rem_euclid(TAU) - PI;
        self.mf[self.pos] = r;
        self.pos = (self.pos + 1) & 15;
        let mut y = Complex32::default();
        for k in 0..16 {
            y += self.mf[(self.pos + k) & 15] * self.tpl[k];
        }
        let ph = self.sample_idx & 15;
        let e = y.norm_sqr();
        self.energy[ph] += (if e.is_finite() { e } else { 0.0 } - self.energy[ph]) * 0.01;
        let mut best = 0;
        for k in 1..16 {
            if self.energy[k] > self.energy[best] {
                best = k;
            }
        }
        if self.energy[best] > 1.15 * self.energy[self.best] {
            self.best = best;
        }
        self.sample_idx = self.sample_idx.wrapping_add(1);
        self.since += 1;
        // A symbol at the best phase or up to two samples after it, at most
        // one per 8 samples: a moving best phase neither repeats nor skips one.
        if self.since < 8 || ((ph + 16 - self.best) & 15) >= 3 {
            return None;
        }
        self.since = 0;
        self.sym_avg += (y.re.abs() - self.sym_avg) * 0.02;
        if !self.sym_avg.is_finite() {
            self.sym_avg = 0.01;
        }
        let sym = y.re >= 0.0;
        // Costas loop once per symbol: wide (20 Hz) until blocks decode, then 5 Hz.
        let err = (if sym { y.im } else { -y.im }) as f64 / (self.sym_avg as f64).max(1e-9);
        let err = if err.is_finite() {
            err.clamp(-1.0, 1.0)
        } else {
            0.0
        };
        let bn = if synced { 5.0 } else { 20.0 };
        let wn = 2.0 * bn / (0.707 + 1.0 / (4.0 * 0.707));
        let wt = wn / RDS_BAUD;
        self.costas_ph += 2.0 * 0.707 * wt * err;
        let lim = TAU * 25.0 / RDS_RATE;
        self.costas_fr = (self.costas_fr + wt * wt * err / 16.0).clamp(-lim, lim);
        let bit = sym ^ self.prev_sym;
        self.prev_sym = sym;
        Some(bit)
    }
}

/// FM broadcast receiver (input 240 kHz complex, output 48 kHz stereo).
pub struct WfmReceiver {
    tau_s: f32,
    fm: FmDemod,
    dc: f32,
    bp1: Biquad,
    bp2: Biquad,
    nb_lo: [Biquad; 2],
    nb_hi: [Biquad; 2],
    pll: Pll,
    pilot_i: f32,
    pilot_q: f32,
    pilot_pow: f32,
    noise_pow: f32,
    lock_t: u32,
    unlock_t: u32,
    pilot_locked: bool,
    blend: f32,
    nco57: f64,
    audio_dec: FirDecimator<Complex32>,
    de_l: Deemphasis,
    de_r: Deemphasis,
    rds_rs: Resampler<Complex32>,
    rds_lp: ComplexFir,
    rds_demod: RdsDemod,
    rds: RdsDecoder,
    level_db: f32,
    decodes: u64,
    stereo_buf: Vec<Complex32>,
    rds_buf: Vec<Complex32>,
    tmp: Vec<Complex32>,
    tmp2: Vec<Complex32>,
}

impl Default for WfmReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl WfmReceiver {
    /// Receiver with 50 us de-emphasis (Europe and most of the world).
    pub fn new() -> Self {
        let fs = FS;
        // Mono and difference: pass 15 kHz, stop at 19 kHz (the pilot).
        let taps = lowpass_taps(17_000.0 / fs, 4_000.0 / fs);
        WfmReceiver {
            tau_s: TAU_50US,
            fm: FmDemod::new(fs, 75_000.0),
            dc: 0.0,
            bp1: Biquad::bandpass(fs, 19_000.0, 15.0),
            bp2: Biquad::bandpass(fs, 19_000.0, 15.0),
            // Noise beside the pilot, where a standard multiplex holds nothing.
            nb_lo: [
                Biquad::bandpass(fs, 16_800.0, 20.0),
                Biquad::bandpass(fs, 16_800.0, 20.0),
            ],
            nb_hi: [
                Biquad::bandpass(fs, 21_200.0, 20.0),
                Biquad::bandpass(fs, 21_200.0, 20.0),
            ],
            pll: Pll::new(fs, 19_000.0, 15.0, 60.0),
            pilot_i: 0.0,
            pilot_q: 0.0,
            pilot_pow: 0.0,
            noise_pow: 0.0,
            lock_t: 0,
            unlock_t: 0,
            pilot_locked: false,
            blend: 0.0,
            nco57: 0.0,
            audio_dec: FirDecimator::with_taps(DECIM, taps),
            de_l: Deemphasis::new(AUDIO_RATE as f32, TAU_50US),
            de_r: Deemphasis::new(AUDIO_RATE as f32, TAU_50US),
            rds_rs: Resampler::new(fs as f64, RDS_RATE),
            // RDS occupies +-2.4 kHz; the L-R upper sideband ends 4 kHz away.
            rds_lp: ComplexFir::new(lowpass_taps(
                2_900.0 / RDS_RATE as f32,
                1_200.0 / RDS_RATE as f32,
            )),
            rds_demod: RdsDemod::new(),
            rds: RdsDecoder::default(),
            level_db: -200.0,
            decodes: 0,
            stereo_buf: Vec::new(),
            rds_buf: Vec::new(),
            tmp: Vec::new(),
            tmp2: Vec::new(),
        }
    }

    /// Set the de-emphasis time constant in microseconds (50 or 75; 0 = off).
    pub fn set_deemphasis_us(&mut self, us: f32) {
        let us = if us.is_finite() {
            us.clamp(0.0, 1000.0)
        } else {
            50.0
        };
        self.tau_s = us * 1e-6;
        // tau 0 gives alpha 1: no filtering.
        self.de_l = Deemphasis::new(AUDIO_RATE as f32, self.tau_s);
        self.de_r = Deemphasis::new(AUDIO_RATE as f32, self.tau_s);
    }

    /// De-emphasis time constant in microseconds.
    pub fn deemphasis_us(&self) -> f32 {
        self.tau_s * 1e6
    }

    /// True when the 19 kHz pilot is locked.
    pub fn pilot_locked(&self) -> bool {
        self.pilot_locked
    }

    /// Pilot amplitude, MPX units (0.09 = 9 % of 75 kHz).
    pub fn pilot_level(&self) -> f32 {
        2.0 * self.pilot_i.max(0.0)
    }

    /// Stereo blend, 0 (mono) ..= 1 (full stereo).
    pub fn stereo_blend(&self) -> f32 {
        self.blend
    }

    fn pilot_snr_db(&self) -> f32 {
        power_to_db(self.pilot_pow) - power_to_db(self.noise_pow)
    }

    fn mpx_sample(&mut self, x: Complex32) {
        let fs = FS;
        let y = self.fm.process_sample(x);
        self.dc += (y - self.dc) * (1.0 / (0.3 * fs));
        if !self.dc.is_finite() {
            self.dc = 0.0;
        }
        let m = y - self.dc;
        let pb = self.bp2.process_sample(self.bp1.process_sample(m));
        // The loop phase p: the pilot is about A cos(p).
        let p = self.pll.process_real(pb) as f64;
        let (s1, c1) = p.sin_cos();
        let k = 1.0 / (0.02 * fs);
        self.pilot_i += (pb * c1 as f32 - self.pilot_i) * k;
        self.pilot_q += (pb * s1 as f32 - self.pilot_q) * k;
        let n1 = self.nb_lo.iter_mut().fold(m, |v, f| f.process_sample(v));
        let n2 = self.nb_hi.iter_mut().fold(m, |v, f| f.process_sample(v));
        self.pilot_pow += (pb * pb - self.pilot_pow) * k;
        self.noise_pow += (0.5 * (n1 * n1 + n2 * n2) - self.noise_pow) * k;
        if ![self.pilot_i, self.pilot_q, self.pilot_pow, self.noise_pow]
            .iter()
            .all(|v| v.is_finite())
        {
            self.pilot_i = 0.0;
            self.pilot_q = 0.0;
            self.pilot_pow = 0.0;
            self.noise_pow = 0.0;
        }
        // Lock judged per sample: 80 ms of a strong, clean pilot locks; 200 ms without unlocks.
        let amp = 2.0 * self.pilot_i;
        let snr = self.pilot_snr_db();
        let strong = amp > PILOT_MIN && snr > if self.pilot_locked { 8.0 } else { 12.0 };
        let clean = self.pilot_i > 0.0 && self.pilot_q.abs() < 0.35 * self.pilot_i;
        if strong && clean {
            self.lock_t = self.lock_t.saturating_add(1);
            self.unlock_t = 0;
        } else {
            self.unlock_t = self.unlock_t.saturating_add(1);
            self.lock_t = 0;
        }
        let was = self.pilot_locked;
        if !self.pilot_locked && self.lock_t as f32 >= 0.08 * fs {
            self.pilot_locked = true;
        }
        if self.pilot_locked && (self.unlock_t as f32 >= 0.2 * fs || amp < 0.5 * PILOT_MIN) {
            self.pilot_locked = false;
        }
        if was != self.pilot_locked {
            self.rds_demod.reset_carrier();
        }
        // Stereo blend by pilot level, about 20 ms.
        let target = if self.pilot_locked {
            ((amp - PILOT_MIN) / (PILOT_FULL - PILOT_MIN)).clamp(0.0, 1.0)
        } else {
            0.0
        };
        self.blend += (target - self.blend) * (1.0 / (0.02 * fs));
        // pilot = sin(t) = cos(p) => t = p + pi/2, sin(2t) = -sin(2p).
        let sin2 = 2.0 * s1 * c1;
        let diff = m * (-2.0 * sin2 as f32) * self.blend;
        self.stereo_buf.push(Complex32::new(m, diff));
        // RDS carrier: three times the pilot phase, or a 57 kHz oscillator of its own.
        let (s3, c3) = if self.pilot_locked {
            (s1 * (3.0 - 4.0 * s1 * s1), c1 * (4.0 * c1 * c1 - 3.0))
        } else {
            self.nco57.sin_cos()
        };
        self.nco57 = (self.nco57 + TAU * 57_000.0 / fs as f64).rem_euclid(TAU);
        self.rds_buf
            .push(Complex32::new(m * c3 as f32, -m * s3 as f32));
    }
}

impl Receiver for WfmReceiver {
    fn mode(&self) -> ModeId {
        crate::analog::FM
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let p = mean_power(iq);
        let db = power_to_db(p);
        self.level_db = if self.level_db <= -199.0 {
            db
        } else {
            self.level_db + 0.3 * (db - self.level_db)
        };
        self.stereo_buf.clear();
        self.rds_buf.clear();
        for &x in iq {
            self.mpx_sample(x);
        }
        // Audio
        let mut stereo = std::mem::take(&mut self.stereo_buf);
        self.audio_dec.process(&stereo, &mut self.tmp);
        let mut audio = Vec::with_capacity(self.tmp.len() * 2);
        for v in &self.tmp {
            let (m, d) = (v.re, v.im);
            let l = self.de_l.process_sample((m + d) / 0.9);
            let r = self.de_r.process_sample((m - d) / 0.9);
            let fix = |v: f32| {
                if v.is_finite() {
                    v.clamp(-1.0, 1.0)
                } else {
                    0.0
                }
            };
            audio.push(fix(l));
            audio.push(fix(r));
        }
        stereo.clear();
        self.stereo_buf = stereo;
        if !audio.is_empty() {
            match &mut out.audio {
                Some(a) if a.rate == AUDIO_RATE && a.channels == 2 => {
                    a.samples.extend_from_slice(&audio)
                }
                _ => {
                    out.audio = Some(AudioBlock {
                        rate: AUDIO_RATE,
                        channels: 2,
                        samples: audio,
                    })
                }
            }
        }
        // RDS
        self.rds_rs.process(&self.rds_buf, &mut self.tmp);
        self.rds_lp.process(&self.tmp, &mut self.tmp2);
        for i in 0..self.tmp2.len() {
            let z = self.tmp2[i];
            if let Some(bit) = self.rds_demod.sample(z, self.rds.synced()) {
                self.rds.push_bit(bit);
            }
        }
        for ev in self.rds.drain_events() {
            let d = match ev {
                RdsEvent::Ps { pi, ps } => {
                    let mut d = Decode::new(
                        crate::analog::FM,
                        format!("RDS PS \"{}\"{}", ps.trim_end(), pi_text(pi)),
                    );
                    if let Some(pi) = pi {
                        d = d.field("pi", format!("{pi:04X}"));
                    }
                    d.field("ps", ps)
                }
                RdsEvent::Rt { pi, rt } => {
                    let mut d =
                        Decode::new(crate::analog::FM, format!("RDS RT \"{rt}\"{}", pi_text(pi)));
                    if let Some(pi) = pi {
                        d = d.field("pi", format!("{pi:04X}"));
                    }
                    d.field("rt", rt)
                }
            };
            self.decodes += 1;
            out.decodes.push(d);
        }
    }

    fn status(&self) -> RxStatus {
        let stereo = self.pilot_locked && self.blend > 0.5;
        let mut text = String::from(if stereo { "stereo" } else { "mono" });
        if !self.rds.ps.is_empty() {
            text.push_str(&format!(", RDS: PS={}", self.rds.ps.trim_end()));
            if let Some(pi) = self.rds.pi {
                text.push_str(&format!(" PI={pi:04X}"));
            }
        } else if self.rds.synced() {
            text.push_str(", RDS");
        }
        if !self.rds.rt.is_empty() {
            text.push_str(&format!(" RT={}", self.rds.rt));
        }
        RxStatus {
            locked: self.pilot_locked,
            level_db: self.level_db,
            snr_db: if self.pilot_locked {
                Some(self.pilot_snr_db())
            } else {
                None
            },
            text,
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        let us = self.deemphasis_us();
        *self = WfmReceiver::new();
        self.set_deemphasis_us(us);
    }

    fn params(&self) -> Vec<Param> {
        let us = self.deemphasis_us().round() as i32;
        vec![Param {
            key: "deemphasis".into(),
            label: "De-emphasis".into(),
            value: if us == 0 { "off".into() } else { format!("{us} us") },
            kind: ParamKind::Choice(vec!["50 us".into(), "75 us".into(), "off".into()]),
        }]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        if key != "deemphasis" {
            return Err(Error::Unsupported(format!("no setting \"{key}\"")));
        }
        let us = match value.trim() {
            "50 us" => 50.0,
            "75 us" => 75.0,
            "off" => 0.0,
            _ => return Err(Error::Format(format!("deemphasis: \"{value}\" is not one of the choices"))),
        };
        self.set_deemphasis_us(us);
        Ok(())
    }
}

fn pi_text(pi: Option<u16>) -> String {
    pi.map(|p| format!(" PI {p:04X}")).unwrap_or_default()
}
