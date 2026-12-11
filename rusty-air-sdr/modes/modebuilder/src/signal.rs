// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! The generator: a test signal made from a definition (the reverse of the receiver): frame bytes
//! -> bits -> FEC -> interleaver -> scrambler -> preamble and sync -> line code -> symbols -> OOK /
//! ASK / FSK / GFSK / GMSK / PSK at the sample rate, with noise, a frequency error and a clock
//! error. Port of core/src/modebuilder/gen.cpp.

use std::f64::consts::PI;

use rusty_air_sdr_core::Complex32;

use crate::def::{Definition, LenMode, Mod, PayloadKind, Polarity, Pulse};
use crate::frames::{fill_crc, set_bits};
use crate::stage;

/// xorshift32, as the C++ generator.
#[derive(Debug, Clone)]
pub struct Rng(pub u32);

impl Rng {
    pub fn new(seed: u32) -> Self {
        Rng(if seed == 0 { 1 } else { seed })
    }
    pub fn next_u32(&mut self) -> u32 {
        let mut s = self.0;
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        self.0 = s;
        s
    }
    pub fn uni(&mut self) -> f64 {
        f64::from(self.next_u32() >> 8) * (1.0 / 16_777_216.0)
    }
    pub fn gauss(&mut self) -> f64 {
        let u1 = self.uni().max(1e-12);
        let u2 = self.uni();
        (-2.0 * u1.ln()).sqrt() * (2.0 * PI * u2).cos()
    }
}

/// Options of [`generate`].
#[derive(Debug, Clone)]
pub struct GenOptions {
    /// Output rate; 0: the definition's sample rate.
    pub fs: f64,
    /// In the channel filter bandwidth; >= 200: no noise.
    pub snr_db: f64,
    /// Frequency error added to the definition's offset.
    pub cfo_hz: f64,
    /// Transmitter symbol clock error.
    pub clock_ppm: f64,
    /// Silence between frames (and before the first), symbols.
    pub gap_symbols: f64,
    /// Carrier phase at the start (radians).
    pub phase: f64,
    pub seed: u32,
}

impl Default for GenOptions {
    fn default() -> Self {
        GenOptions {
            fs: 0.0,
            snr_db: 30.0,
            cfo_hz: 0.0,
            clock_ppm: 0.0,
            gap_symbols: 60.0,
            phase: 0.7,
            seed: 1,
        }
    }
}

/// Raised cosine / root raised cosine impulse response, t in symbols.
pub fn rc_pulse(t: f64, beta: f64, root: bool) -> f64 {
    if !root {
        let s = if t.abs() < 1e-9 {
            1.0
        } else {
            (PI * t).sin() / (PI * t)
        };
        let den = 1.0 - 4.0 * beta * beta * t * t;
        if den.abs() < 1e-6 {
            return PI / 4.0 * s;
        }
        return s * (PI * beta * t).cos() / den;
    }
    if t.abs() < 1e-9 {
        return 1.0 - beta + 4.0 * beta / PI;
    }
    if (t.abs() - 1.0 / (4.0 * beta)).abs() < 1e-6 {
        return beta / 2f64.sqrt()
            * ((1.0 + 2.0 / PI) * (PI / (4.0 * beta)).sin()
                + (1.0 - 2.0 / PI) * (PI / (4.0 * beta)).cos());
    }
    let num = (PI * t * (1.0 - beta)).sin() + 4.0 * beta * t * (PI * t * (1.0 + beta)).cos();
    num / (PI * t * (1.0 - 16.0 * beta * beta * t * t))
}

/// erf, Abramowitz and Stegun 7.1.26 (|error| < 1.5e-7), enough for a pulse shape.
fn erf(x: f64) -> f64 {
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

/// The GFSK frequency pulse (a rectangle through a Gaussian filter), t in symbols, area 1.
fn gauss_pulse(t: f64, bt: f64) -> f64 {
    let k = PI * bt * (2.0 / 2f64.ln()).sqrt();
    0.5 * (erf(k * (t + 0.5)) - erf(k * (t - 0.5)))
}

/// The frame of a definition with a typed payload.
fn payload_frame(d: &Definition) -> Vec<u8> {
    let pl = d.payload_bytes();
    let cb = d.crc_bytes();
    let crc_end = if d.crc_position < 0 { cb } else { 0 };
    let need = d.payload_offset + pl.len() + crc_end;
    let mut l = d.fixed_bytes;
    let mut len_value = 0u64;
    let wmax = (1u64 << d.len_width_bits) - 1;
    if d.len_mode == LenMode::LengthField {
        let m = d.len_multiplier;
        let base = need.max((d.len_offset_bits + d.len_width_bits).div_ceil(8) as usize) as f64;
        let v = ((base - f64::from(d.len_adjust)) / m)
            .ceil()
            .clamp(0.0, wmax as f64);
        len_value = v as u64;
        l = ((v * m).round() as i64 + i64::from(d.len_adjust))
            .clamp(d.min_bytes as i64, d.max_bytes as i64) as usize;
    } else if d.len_mode == LenMode::EndFlag {
        l = need.clamp(d.min_bytes, d.max_bytes);
    }
    let mut b = vec![0u8; l.max(1)];
    let limit = b.len().saturating_sub(crc_end);
    for (i, &x) in pl.iter().enumerate() {
        if d.payload_offset + i < limit {
            b[d.payload_offset + i] = x;
        }
    }
    if d.len_mode == LenMode::LengthField {
        set_bits(
            &mut b,
            d.len_offset_bits as usize,
            d.len_width_bits as usize,
            len_value,
        );
    }
    fill_crc(d, &mut b);
    b
}

/// A frame with random contents, a valid length field and check value.
pub fn random_frame(d: &Definition, rng: &mut Rng) -> Vec<u8> {
    if d.payload_kind != PayloadKind::None && !d.payload_bytes().is_empty() {
        return payload_frame(d);
    }
    for _ in 0..64 {
        let mut l = d.fixed_bytes;
        let mut len_value = 0u64;
        if d.len_mode == LenMode::LengthField {
            let m = d.len_multiplier;
            let vmin = ((d.min_bytes as f64 - f64::from(d.len_adjust)) / m).ceil() as i64;
            let vmax0 = ((d.max_bytes as f64 - f64::from(d.len_adjust)) / m).floor() as i64;
            let vmax = vmax0.min(((1u64 << d.len_width_bits) - 1) as i64);
            let v = if vmin > vmax {
                vmin.max(0)
            } else {
                vmin + i64::from(rng.next_u32() % (vmax - vmin + 1) as u32)
            }
            .max(0);
            len_value = v as u64;
            l = ((v as f64 * m).round() as i64 + i64::from(d.len_adjust))
                .clamp(d.min_bytes as i64, d.max_bytes as i64) as usize;
            if l * 8 < (d.len_offset_bits + d.len_width_bits) as usize {
                continue;
            }
        } else if d.len_mode == LenMode::EndFlag {
            let span = (d.max_bytes.min(d.min_bytes + 32) - d.min_bytes + 1).max(1);
            l = d.min_bytes + rng.next_u32() as usize % span;
        }
        let mut b: Vec<u8> = (0..l.max(1)).map(|_| rng.next_u32() as u8).collect();
        if d.len_mode == LenMode::LengthField {
            set_bits(
                &mut b,
                d.len_offset_bits as usize,
                d.len_width_bits as usize,
                len_value,
            );
        }
        fill_crc(d, &mut b);
        if d.len_mode == LenMode::EndFlag {
            // the flag must not appear in the frame (after stuffing), nor straddle its end
            let mut bits = stage::bytes_to_bits(&b, d.lsb_first);
            if d.bit_stuffing {
                bits = stage::hdlc_stuff(&bits);
            }
            let fl = d.flag.to_bits();
            let mut all = bits.clone();
            all.extend(&fl);
            let clash = all
                .windows(fl.len())
                .take(all.len() - fl.len())
                .any(|w| w == fl);
            if clash {
                continue;
            }
        }
        return b;
    }
    let mut b = vec![0u8; d.longest_frame_bytes().max(1)];
    fill_crc(d, &mut b);
    b
}

/// On-air chips of one frame: preamble, sync word and the coded frame, line coded.
pub fn frame_chips(d: &Definition, frame: &[u8]) -> Vec<u8> {
    let mut all = d.preamble.to_bits();
    all.extend(d.sync.to_bits());
    all.extend(stage::frame_body(d, frame));
    // a short tail so the last symbols are not at the edge of the burst
    all.extend((0..8).map(|i| (i & 1) as u8));
    if d.line == crate::def::Line::B8b10 {
        while !all.len().is_multiple_of(8) {
            all.push(0);
        }
    }
    if d.line == crate::def::Line::B4b5 {
        while !all.len().is_multiple_of(4) {
            all.push(0);
        }
    }
    stage::line_encode(&all, d.line, d.nrzi_toggle_on)
}

/// Cyclic framing: one preamble, then a cycle of `cycle_symbols` symbols per frame.
fn cycle_chips(d: &Definition, frames: &[Vec<u8>]) -> Vec<u8> {
    let cyc_bits = (d.cycle_symbols as f64 * f64::from(d.bits_per_symbol())
        / stage::line_expansion(d.line))
    .round() as usize;
    let mut all = d.preamble.to_bits();
    let sw = d.sync.to_bits();
    for f in frames {
        let mut seg = sw.clone();
        seg.extend(stage::frame_body(d, f));
        let mut i = 0;
        while seg.len() < cyc_bits {
            seg.push((i & 1) as u8);
            i += 1;
        }
        all.extend(seg);
    }
    all.extend((0..8).map(|i| (i & 1) as u8));
    stage::line_encode(&all, d.line, d.nrzi_toggle_on)
}

/// The level of each bit value (natural, Gray or the symbol map).
pub fn level_values(d: &Definition) -> Vec<u32> {
    let m = d.levels();
    (0..m)
        .map(|l| {
            if !d.symbol_map.is_empty() {
                d.symbol_map[l as usize]
            } else if d.gray && m > 2 {
                l ^ (l >> 1)
            } else {
                l
            }
        })
        .collect()
}

/// The symbols (levels, -1 for silence) of a set of frames.
fn symbols(d: &Definition, frames: &[Vec<u8>], gap: usize) -> Vec<i32> {
    let m = d.levels() as i32;
    let bps = d.bits_per_symbol() as usize;
    let mut level_of = vec![0i32; m as usize];
    for (l, v) in level_values(d).into_iter().enumerate() {
        level_of[(v as usize) & (m as usize - 1)] = l as i32;
    }
    let mut sym = Vec::new();
    let emit = |mut ch: Vec<u8>, sym: &mut Vec<i32>| {
        sym.extend(std::iter::repeat_n(-1, gap));
        while !ch.len().is_multiple_of(bps) {
            ch.push(0);
        }
        let mut acc = 0;
        for c in ch.chunks(bps) {
            let v = c.iter().fold(0usize, |v, &b| (v << 1) | usize::from(b & 1));
            let mut l = level_of[v];
            if d.modulation == Mod::Psk && d.differential {
                acc = (acc + l) % m;
                l = acc;
            }
            if d.polarity == Polarity::Inverted {
                l = if d.modulation == Mod::Psk {
                    (m - l) % m
                } else {
                    m - 1 - l
                };
            }
            sym.push(l);
        }
    };
    if d.cycle_symbols > 0 {
        if !frames.is_empty() {
            emit(cycle_chips(d, frames), &mut sym);
        }
    } else {
        for f in frames {
            emit(frame_chips(d, f), &mut sym);
        }
    }
    sym.extend(std::iter::repeat_n(-1, gap));
    sym
}

/// Complex baseband of the frames.
pub fn generate(d: &Definition, frames: &[Vec<u8>], o: &GenOptions) -> Vec<Complex32> {
    let fs = if o.fs > 0.0 { o.fs } else { d.sample_rate };
    let m = d.levels() as i32;
    let gap = o.gap_symbols.round().max(1.0) as usize;
    let sym = symbols(d, frames, gap);
    let rs = d.symbol_rate * (1.0 + o.clock_ppm * 1e-6);
    if rs.is_nan() || fs.is_nan() || rs <= 0.0 || fs <= 0.0 {
        return Vec::new();
    }
    let sps = fs / rs;
    let n = (sym.len() as f64 * sps).ceil() as usize;
    let mut out = vec![Complex32::new(0.0, 0.0); n];
    let pulse = d.pulse_shape();
    let fsk = d.is_fsk();
    let dev = d.deviation();
    let span: i64 = if pulse == Pulse::Gaussian { 3 } else { 8 };
    let sym_at = |k: i64| -> i32 {
        if k < 0 || k >= sym.len() as i64 {
            -1
        } else {
            sym[k as usize]
        }
    };
    let value = |l: i32| -> (f64, f64) {
        match d.modulation {
            Mod::Ook => (if l != 0 { 1.0 } else { 0.0 }, 0.0),
            Mod::Ask => (0.25 + 0.75 * f64::from(l) / f64::from(m - 1), 0.0),
            _ => {
                let a = 2.0 * PI * f64::from(l) / f64::from(m);
                (a.cos(), a.sin())
            }
        }
    };
    let mut phase = 0.0f64;
    for (i, o) in out.iter_mut().enumerate() {
        let t = i as f64 / sps;
        let k0 = t.floor() as i64;
        let on = sym_at(k0) >= 0;
        let (mut re, mut im) = (0.0, 0.0);
        if fsk {
            let mut fnorm = 0.0;
            if pulse == Pulse::Gaussian {
                for k in k0 - span..=k0 + span {
                    let l = sym_at(k);
                    if l < 0 {
                        continue;
                    }
                    fnorm += (2.0 * f64::from(l) / f64::from(m - 1) - 1.0)
                        * gauss_pulse(t - k as f64 - 0.5, d.bt);
                }
            } else if on {
                fnorm = 2.0 * f64::from(sym_at(k0)) / f64::from(m - 1) - 1.0;
            }
            phase += 2.0 * PI * fnorm * dev / fs;
            if phase > PI {
                phase -= 2.0 * PI;
            } else if phase < -PI {
                phase += 2.0 * PI;
            }
            if on {
                re = phase.cos();
                im = phase.sin();
            }
        } else if matches!(pulse, Pulse::Rrc | Pulse::Rc) {
            for k in k0 - span..=k0 + span {
                let l = sym_at(k);
                if l < 0 {
                    continue;
                }
                let (a, b) = value(l);
                let h = rc_pulse(t - k as f64 - 0.5, d.rolloff, pulse == Pulse::Rrc);
                re += a * h;
                im += b * h;
            }
        } else if on {
            (re, im) = value(sym_at(k0));
        }
        *o = Complex32::new(re as f32, im as f32);
    }
    carrier_and_noise(&mut out, d, o, fs);
    out
}

/// Carrier offset, frequency error and phase, then noise (the SNR is in the channel bandwidth).
fn carrier_and_noise(out: &mut [Complex32], d: &Definition, o: &GenOptions, fs: f64) {
    let f0 = d.offset_hz + o.cfo_hz;
    let dph = 2.0 * PI * f0 / fs;
    let mut ph = o.phase;
    for x in out.iter_mut() {
        *x *= Complex32::new(ph.cos() as f32, ph.sin() as f32);
        ph += dph;
        if ph > PI {
            ph -= 2.0 * PI;
        } else if ph < -PI {
            ph += 2.0 * PI;
        }
    }
    if o.snr_db < 200.0 {
        let mut rng = Rng::new(o.seed);
        let var = 1.0 / 10f64.powf(o.snr_db / 10.0) * fs / d.bandwidth().max(1.0);
        let sd = (var / 2.0).sqrt();
        for x in out.iter_mut() {
            *x += Complex32::new((sd * rng.gauss()) as f32, (sd * rng.gauss()) as f32);
        }
    }
}
