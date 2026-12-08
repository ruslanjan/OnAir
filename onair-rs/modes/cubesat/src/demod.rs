// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The radio side of the CubeSat receiver, at 96 kHz: an FM front end (channel filters, discriminators in Hz, FM clicks clipped, carrier
//! and SNR from 20 ms power blocks, an AFC that follows the Doppler shift of a pass), the direct 2-FSK / GMSK slicer (G3RUH descrambler
//! optional), the audio FSK path of the GOMspace U482C radios and the Bell 202 AFSK 1200 demodulator.
//!
//! Port of `core/include/dect2/packet/packet_demod.h`, `core/src/packet/packet_demod.cpp` and the `AudioFsk` / `DiffDet` parts of
//! `core/src/cubesat/cubesat_rx.cpp`. The input is already at 96 kHz (the engine resamples), so the decimation stages of the C++ are gone.

use onair_ax25::hdlc::{Event, Hdlc};
use onair_core::Complex32;
use onair_dsp::fir::lowpass_taps;
use onair_dsp::{ComplexFir, RealFir};
use std::collections::VecDeque;
use std::f64::consts::PI;

pub const RATE: f64 = 96_000.0;
const BLOCK: usize = 1920; // 20 ms
const NOISE_BLOCKS: usize = 250;

/// Low-pass taps from a pass and stop edge in Hz at `rate`.
pub fn lp(pass: f64, stop: f64, rate: f64) -> Vec<f32> {
    lowpass_taps(
        (0.5 * (pass + stop) / rate) as f32,
        ((stop - pass).max(1.0) / rate) as f32,
    )
}

/// The phase step of `y` against `prev`, in Hz.
#[inline]
fn disc(y: Complex32, prev: Complex32) -> f32 {
    let z = y * prev.conj();
    if z.re == 0.0 && z.im == 0.0 {
        0.0
    } else {
        z.im.atan2(z.re) * (RATE / (2.0 * PI)) as f32
    }
}

/// One sample of every output of the front end.
#[derive(Clone, Copy, Default)]
pub struct FrontOut {
    /// The wide channel's discriminator, Hz (clipped).
    pub wide: f32,
    /// The narrow (Bell 202) channel's discriminator, Hz.
    pub narrow: f32,
}

/// The FM front end.
pub struct FmFront {
    chan: ComplexFir,
    chan2: ComplexFir,
    prev: Complex32,
    prev2: Complex32,
    clip: f32,
    afc_max: f64,
    pub afc_on: bool,
    // level, carrier, AFC
    blk_sum: f64,
    blk_disc: f64,
    blk_n: usize,
    blocks: VecDeque<f64>,
    sorted: Vec<f64>,
    nf: f64,
    nf_known: bool,
    pub carrier: bool,
    pub last_carrier: Option<u64>,
    pub carrier_since: u64,
    pub snr_ema: Option<f64>,
    cfo_ema: f64,
    afc_hz: f64,
    afc_est: f64,
    afc_phase: f64,
    last_blk_cfo: f64,
    pub level_db: f32,
    /// Samples processed.
    pub n: u64,
}

impl FmFront {
    pub fn new() -> Self {
        FmFront {
            chan: ComplexFir::new(lp(12_000.0, 20_000.0, RATE)),
            chan2: ComplexFir::new(lp(4_500.0, 8_100.0, RATE)),
            prev: Complex32::new(1.0, 0.0),
            prev2: Complex32::new(1.0, 0.0),
            clip: 10_000.0,
            afc_max: 15_000.0,
            afc_on: true,
            blk_sum: 0.0,
            blk_disc: 0.0,
            blk_n: 0,
            blocks: VecDeque::with_capacity(NOISE_BLOCKS + 1),
            sorted: Vec::with_capacity(NOISE_BLOCKS),
            nf: 0.0,
            nf_known: false,
            carrier: false,
            last_carrier: None,
            carrier_since: 0,
            snr_ema: None,
            cfo_ema: 0.0,
            afc_hz: 0.0,
            afc_est: 0.0,
            afc_phase: 0.0,
            last_blk_cfo: 0.0,
            level_db: -120.0,
            n: 0,
        }
    }

    /// The carrier error the front end sees: what the AFC took out plus what is left.
    pub fn cfo_hz(&self) -> f64 {
        self.afc_hz + self.cfo_ema
    }
    pub fn noise_db(&self) -> Option<f64> {
        self.nf_known.then(|| 10.0 * self.nf.log10())
    }
    pub fn carrier_recent(&self, sec: f64) -> bool {
        self.carrier
            || self
                .last_carrier
                .is_some_and(|t| self.n.saturating_sub(t) < (sec * RATE) as u64)
    }

    fn block_end(&mut self) {
        let mean = self.blk_sum / BLOCK as f64;
        let db = (10.0 * (mean + 1e-20).log10()) as f32;
        self.level_db = if self.level_db <= -120.0 {
            db
        } else {
            self.level_db + 0.2 * (db - self.level_db)
        };
        self.blocks.push_back(mean);
        if self.blocks.len() > NOISE_BLOCKS {
            self.blocks.pop_front();
        }
        if self.blocks.len() >= 3 {
            self.sorted.clear();
            self.sorted.extend(self.blocks.iter().copied());
            self.sorted.sort_by(f64::total_cmp);
            self.nf = (self.sorted[self.sorted.len() / 10] * 1.05).max(1e-12);
            self.nf_known = true;
        }
        let was = self.carrier;
        self.carrier = self.nf_known && mean > 2.0 * self.nf;
        if self.carrier && !was {
            self.carrier_since = self.n.saturating_sub(BLOCK as u64);
        }
        if self.carrier {
            self.last_carrier = Some(self.n);
            let snr = 10.0 * ((mean - self.nf) / self.nf).log10();
            let cfo = self.blk_disc / BLOCK as f64;
            let first = self.snr_ema.is_none();
            if snr.is_finite() {
                self.snr_ema = Some(match self.snr_ema {
                    Some(e) => 0.9 * e + 0.1 * snr,
                    None => snr,
                });
            }
            self.cfo_ema = if first {
                cfo
            } else {
                0.9 * self.cfo_ema + 0.1 * cfo
            };
            if self.afc_on {
                // fast while far off (two blocks in a row agree), slowly once close, so FM clicks of a weak signal do not move it. Only an
                // error of more than 1.5 kHz is mixed out (released below 1 kHz): a small one does no harm to the demodulators
                let far = cfo.abs() > 1500.0
                    && self.last_blk_cfo.abs() > 1500.0
                    && cfo * self.last_blk_cfo > 0.0;
                self.afc_est = (self.afc_est
                    + if far { 0.6 } else { 0.03 } * (self.afc_hz + cfo - self.afc_est))
                    .clamp(-self.afc_max, self.afc_max);
                if self.afc_est.abs() > 1500.0 {
                    self.afc_hz = self.afc_est;
                } else if self.afc_est.abs() < 1000.0 {
                    self.afc_hz = 0.0;
                }
            } else {
                self.afc_hz = 0.0;
            }
            self.last_blk_cfo = cfo;
        }
        self.blk_sum = 0.0;
        self.blk_disc = 0.0;
        self.blk_n = 0;
    }

    /// One input sample.
    pub fn sample(&mut self, x: Complex32) -> FrontOut {
        let x = if x.re.abs() < 1e4 && x.im.abs() < 1e4 {
            x
        } else {
            Complex32::default()
        };
        let x = if self.afc_hz != 0.0 {
            self.afc_phase -= 2.0 * PI * self.afc_hz / RATE;
            if self.afc_phase > PI {
                self.afc_phase -= 2.0 * PI;
            } else if self.afc_phase < -PI {
                self.afc_phase += 2.0 * PI;
            }
            x * Complex32::new(self.afc_phase.cos() as f32, self.afc_phase.sin() as f32)
        } else {
            x
        };
        let y = self.chan.process_sample(x);
        let wide_clip = (14_000.0f64).max(self.afc_max + 2000.0) as f32;
        let d = disc(y, self.prev);
        self.prev = y;
        self.blk_disc += d.clamp(-wide_clip, wide_clip) as f64;
        self.blk_sum += y.norm_sqr() as f64;
        let y2 = self.chan2.process_sample(x);
        let d2 = disc(y2, self.prev2);
        self.prev2 = y2;
        self.n += 1;
        self.blk_n += 1;
        if self.blk_n == BLOCK {
            self.block_end();
        }
        FrontOut {
            wide: d.clamp(-self.clip, self.clip),
            narrow: d2.clamp(-self.clip, self.clip),
        }
    }
}

impl Default for FmFront {
    fn default() -> Self {
        Self::new()
    }
}

// ---------------------------------------------------------------- FSK slicer

/// Direct 2-FSK on the discriminator: threshold from tracked peaks, a clock loop, optionally the G3RUH descrambler (x^17 + x^12 + 1).
pub struct FskSlicer {
    step: f32,
    pub descramble: bool,
    inertia: f32,
    inertia_locked: f32,
    pub hi: f32,
    pub lo: f32,
    ph: f32,
    lev: bool,
    prev_lev: bool,
    sr: u32,
}

impl FskSlicer {
    pub fn new(baud: f64, descramble: bool, inertia: f32, inertia_locked: f32) -> Self {
        FskSlicer {
            step: (baud / RATE) as f32,
            descramble,
            inertia,
            inertia_locked,
            hi: 0.0,
            lo: 0.0,
            ph: -0.5,
            lev: false,
            prev_lev: false,
            sr: 0,
        }
    }
    pub fn reset(&mut self) {
        self.hi = 0.0;
        self.lo = 0.0;
        self.ph = -0.5;
        self.lev = false;
        self.prev_lev = false;
        self.sr = 0;
    }
    /// One sample; a bit when the clock ticks. `locked`: inside a frame (the clock loop slows down).
    #[inline]
    pub fn sample(&mut self, v: f32, locked: bool) -> Option<u8> {
        let v = if v.is_finite() { v } else { 0.0 };
        self.hi += if v > self.hi { 0.25 } else { 0.0015 } * (v - self.hi);
        self.lo += if v < self.lo { 0.25 } else { 0.0015 } * (v - self.lo);
        self.lev = v > 0.5 * (self.hi + self.lo);
        if self.lev != self.prev_lev {
            self.ph *= if locked {
                self.inertia_locked
            } else {
                self.inertia
            };
        }
        self.prev_lev = self.lev;
        self.ph += self.step;
        if self.ph < 0.5 {
            return None;
        }
        self.ph -= 1.0;
        let raw = u32::from(self.lev);
        let mut d = raw;
        if self.descramble {
            d = raw ^ ((self.sr >> 11) & 1) ^ ((self.sr >> 16) & 1);
            self.sr = ((self.sr << 1) | raw) & 0x1FFFF;
        }
        Some(d as u8)
    }
}

/// A G3RUH (or plain NRZI) slicer with its HDLC receiver.
pub struct HdlcSlicer {
    pub slicer: FskSlicer,
    pub hdlc: Hdlc,
}

impl HdlcSlicer {
    pub fn new(baud: f64, descramble: bool) -> Self {
        HdlcSlicer {
            slicer: FskSlicer::new(baud, descramble, 0.70, 0.80),
            hdlc: Hdlc::default(),
        }
    }
    pub fn reset(&mut self) {
        self.slicer.reset();
        self.hdlc.reset();
    }
    /// One sample; a completed HDLC frame: (bytes, FCS good).
    pub fn sample(&mut self, v: f32) -> Option<(Vec<u8>, bool)> {
        let locked = self.hdlc.flag_recent > 0;
        let b = self.slicer.sample(v, locked)?;
        match self.hdlc.bit(b as i32, true) {
            Event::Good(n) => Some((self.hdlc.buf[..n.min(self.hdlc.buf.len())].to_vec(), true)),
            Event::Bad(n) => Some((self.hdlc.buf[..n.min(self.hdlc.buf.len())].to_vec(), false)),
            Event::None => None,
        }
    }
}

// ---------------------------------------------------------------- audio FSK (U482C)

/// Audio FSK on the FM discriminator: the audio mixed down by the audio carrier, filtered, FM-discriminated again -> Hz.
pub struct AudioFsk {
    fc: f64,
    ph: f64,
    dc: f32,
    dc_block: bool,
    prev: Complex32,
    lp: ComplexFir,
}

impl AudioFsk {
    pub fn new(carrier: f64, baud: f64) -> Self {
        let pass = (carrier * 0.9).min(0.75 * baud + 600.0);
        let stop = (1.6 * carrier).min(pass + 0.75 * baud + 1500.0);
        AudioFsk {
            fc: carrier,
            ph: 0.0,
            dc: 0.0,
            dc_block: true,
            prev: Complex32::new(1.0, 0.0),
            lp: ComplexFir::new(lp(pass, stop, RATE)),
        }
    }
    pub fn reset(&mut self) {
        self.ph = 0.0;
        self.dc = 0.0;
        self.prev = Complex32::new(1.0, 0.0);
        self.lp.reset();
    }
    #[inline]
    pub fn sample(&mut self, x: f32) -> f32 {
        let mut v = x;
        // the carrier error the AFC leaves is a DC level on the discriminator; mixed down it would be a tone as strong as the FSK
        if self.dc_block {
            self.dc += (1.0 / (0.02 * RATE)) as f32 * (v - self.dc);
            v -= self.dc;
        }
        let m = Complex32::new(
            (v as f64 * self.ph.cos()) as f32,
            (-(v as f64) * self.ph.sin()) as f32,
        );
        self.ph += 2.0 * PI * self.fc / RATE;
        if self.ph > 2.0 * PI {
            self.ph -= 2.0 * PI;
        }
        let y = self.lp.process_sample(m);
        let d = disc(y, self.prev);
        self.prev = y;
        d
    }
}

/// An FSK path at one baud rate: low-pass, optional audio FSK in front, a plain slicer for the sync word framings and optionally a
/// G3RUH HDLC slicer.
pub struct FskPath {
    pub baud: u32,
    pub audio: Option<AudioFsk>,
    pub lp: RealFir,
    pub plain: FskSlicer,
    /// G3RUH (descrambled) and / or plain NRZI HDLC slicers.
    pub hdlc: Vec<HdlcSlicer>,
}

impl FskPath {
    /// `hdlc`: the HDLC slicers, `true` for a G3RUH descrambled one, `false` for plain NRZI.
    pub fn new(baud: u32, af_carrier: f64, hdlc: &[bool]) -> Self {
        let b = baud as f64;
        let pass = (0.58 * b).max(600.0);
        let stop = (pass + 400.0).max((1.25 * b).min(46_000.0));
        FskPath {
            baud,
            audio: (af_carrier > 0.0).then(|| AudioFsk::new(af_carrier, b)),
            lp: RealFir::new(lp(pass, stop, RATE)),
            plain: FskSlicer::new(b, false, 0.70, 0.85),
            hdlc: hdlc.iter().map(|&d| HdlcSlicer::new(b, d)).collect(),
        }
    }
    pub fn reset(&mut self) {
        if let Some(a) = &mut self.audio {
            a.reset();
        }
        self.lp.reset();
        self.plain.reset();
        for h in &mut self.hdlc {
            h.reset();
        }
    }
}

// ---------------------------------------------------------------- AFSK 1200

const AUDIO_RATE: f64 = 48_000.0;

/// Bell 202 1200 baud: correlate the 48 kHz audio with the mark and space tones over one bit; the stronger (weighted) tone is the level;
/// a clock loop picks the level once per bit; the levels go to the HDLC receiver (NRZI).
pub struct Afsk1200 {
    len: usize,
    gain: f32,
    inertia: f32,
    inertia_locked: f32,
    taps: [Vec<f32>; 4],
    hist: Vec<f32>,
    hpos: usize,
    ph: f32,
    prev_lev: bool,
    snap_bits: u32,
    pub hdlc: Hdlc,
}

impl Afsk1200 {
    pub fn new(len: usize, hann: bool, gain: f32, inertia: f32, inertia_locked: f32) -> Self {
        let mut taps: [Vec<f32>; 4] = Default::default();
        for t in 0..len {
            let k = (len - 1 - t) as f64;
            let w = if hann {
                0.5 - 0.5 * (2.0 * PI * (k + 0.5) / len as f64).cos()
            } else {
                1.0
            };
            for (i, f) in [1200.0, 2200.0].into_iter().enumerate() {
                taps[2 * i].push((w * (2.0 * PI * f * k / AUDIO_RATE).cos()) as f32);
                taps[2 * i + 1].push((w * (2.0 * PI * f * k / AUDIO_RATE).sin()) as f32);
            }
        }
        Afsk1200 {
            len,
            gain,
            inertia,
            inertia_locked,
            taps,
            hist: vec![0.0; 2 * len],
            hpos: 0,
            ph: -0.5,
            prev_lev: false,
            snap_bits: 0,
            hdlc: Hdlc::default(),
        }
    }
    pub fn reset(&mut self) {
        self.hist.fill(0.0);
        self.hpos = 0;
        self.ph = -0.5;
        self.prev_lev = false;
        self.snap_bits = 0;
        self.hdlc.reset();
    }
    /// One 48 kHz audio sample; a frame with a good FCS (without it).
    pub fn sample(&mut self, x: f32) -> Option<Vec<u8>> {
        let x = if x.is_finite() { x } else { 0.0 };
        self.hist[self.hpos] = x;
        self.hist[self.hpos + self.len] = x;
        self.hpos = (self.hpos + 1) % self.len;
        let p = &self.hist[self.hpos..self.hpos + self.len];
        let mut acc = [0f32; 4];
        for (t, &v) in p.iter().enumerate() {
            for (a, tp) in acc.iter_mut().zip(&self.taps) {
                *a += v * tp[t];
            }
        }
        let m = acc[0] * acc[0] + acc[1] * acc[1];
        let s = acc[2] * acc[2] + acc[3] * acc[3];
        let lev = m > self.gain * self.gain * s;
        if lev != self.prev_lev {
            if self.snap_bits > 0 {
                self.ph = 0.0;
                self.snap_bits -= 1;
            } else {
                self.ph *= if self.hdlc.flag_recent > 0 {
                    self.inertia_locked
                } else {
                    self.inertia
                };
            }
        }
        self.prev_lev = lev;
        self.ph += (1200.0 / AUDIO_RATE) as f32;
        let mut out = None;
        if self.ph >= 0.5 {
            self.ph -= 1.0;
            if let Event::Good(n) = self.hdlc.bit(lev as i32, true) {
                out = Some(self.hdlc.buf[..n.min(self.hdlc.buf.len())].to_vec());
            }
            if self.hdlc.resync_clock {
                self.hdlc.resync_clock = false;
                self.ph = 0.0;
                self.snap_bits = 96;
            }
        }
        out
    }
}
