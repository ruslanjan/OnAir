// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! e-Czas test signal (port of C++ core/src/eczas/eczas_gen.cpp): the 225 kHz carrier phase keyed at 50 bit/s with
//! +-36 degree ramps of 19 ms; one 96-bit frame per 3 s slot (time packets in every `time_slot_stride`-th slot, other
//! packets in the rest), carrier to noise in 100 Hz.

use crate::eczas::{EPOCH_UTC, FRAME_BYTES, ID, RAMP_RAD, civil, crc8, encode_time_frame};
use crate::util::NoiseSource;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

const BIT_SEC: f64 = 0.02;
const RAMP_SEC: f64 = 0.019;
const SLOT_LEN: f64 = 3.0;

#[derive(Clone, Debug)]
pub struct GenConfig {
    pub rate: f64,
    /// Carrier to noise in 100 Hz, dB; 99 and up: no noise.
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub amp: f64,
    /// UTC epoch seconds of the first sample (0: the computer clock now).
    pub start_utc: f64,
    /// The path delay: the frames arrive this much after UTC.
    pub delay_ms: f64,
    /// The receiving radio's sample clock error.
    pub clock_ppm: f64,
    /// 0..3; None: Poland's local time.
    pub tz_hours: Option<i32>,
    /// LS (4), LSS (2), TZC (1).
    pub flags: u8,
    pub tx_state: u8,
    /// Every this many slots carry the time packet.
    pub time_slot_stride: i32,
    /// The other slots carry other packets.
    pub other_slots: bool,
    pub carrier_only: bool,
    /// Slow amplitude fading, depth 0..1.
    pub am_depth: f64,
    pub seed: u64,
}

impl Default for GenConfig {
    fn default() -> Self {
        GenConfig {
            rate: crate::eczas::RATE,
            snr_db: 40.0,
            cfo_hz: 0.0,
            amp: 0.3,
            start_utc: 0.0,
            delay_ms: 0.0,
            clock_ppm: 0.0,
            tz_hours: None,
            flags: 0,
            tx_state: 0,
            time_slot_stride: 4,
            other_slots: true,
            carrier_only: false,
            am_depth: 0.0,
            seed: 1,
        }
    }
}

fn weekday(days: i64) -> i64 {
    ((days % 7) + 11) % 7
}

/// 01:00 UTC of the last Sunday of the month.
fn last_sunday_utc(year: i64, month: u32) -> i64 {
    let mut d = crate::eczas::unix_of(year, month, 31, 0, 0, 0).div_euclid(86400);
    while weekday(d) != 0 {
        d -= 1;
    }
    d * 86400 + 3600
}

/// Poland's offset from UTC at this time: +2 h from the last Sunday of March to the last Sunday of October, else +1 h.
pub fn poland_offset_hours(utc: i64) -> i32 {
    let (y, ..) = civil(utc);
    if utc >= last_sunday_utc(y, 3) && utc < last_sunday_utc(y, 10) {
        2
    } else {
        1
    }
}

/// The 96 bits of the frame in slot `slot` of the minute that starts at `minute_start`.
pub fn frame_for(minute_start: i64, slot: i32, c: &GenConfig) -> [u8; FRAME_BYTES] {
    if c.time_slot_stride > 0 && slot % c.time_slot_stride == 0 {
        let slot_start = minute_start + 3 * slot as i64;
        let tz = c
            .tz_hours
            .unwrap_or_else(|| poland_offset_hours(slot_start));
        return encode_time_frame(
            ((slot_start - EPOCH_UTC) / 3) as u32,
            tz,
            c.flags,
            c.tx_state,
        );
    }
    // another packet of the minute frame: header 0x40 + slot, random body, valid check byte
    let mut f = [0u8; FRAME_BYTES];
    f[0] = 0x55;
    f[1] = 0x55;
    f[2] = 0x40 + (slot as u8 & 0x1F);
    let mut x = (minute_start as u32).wrapping_mul(2_654_435_761)
        ^ (slot as u32).wrapping_mul(40503)
        ^ c.seed as u32;
    for b in f.iter_mut().take(8).skip(3) {
        x = x.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        *b = (x >> 24) as u8;
    }
    f[11] = crc8(&f[3..8]);
    f
}

pub struct EczasGen {
    c: GenConfig,
    noise: NoiseSource,
    sigma: f32,
    n: i64,
    ph: f64,
    slot_idx: i64,
    bits: [u8; 96],
}

impl EczasGen {
    pub fn new(mut c: GenConfig) -> EczasGen {
        if !(c.rate.is_finite() && c.rate > 100.0) {
            c.rate = crate::eczas::RATE;
        }
        if !(c.start_utc.is_finite() && c.start_utc > 0.0) {
            c.start_utc = std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map(|d| d.as_secs_f64())
                .unwrap_or(1.8e9);
        }
        let sigma = if c.snr_db < 99.0 {
            let n100 = c.amp * c.amp / 10f64.powf(c.snr_db / 10.0);
            (n100 * c.rate / 100.0 / 2.0).sqrt() as f32
        } else {
            0.0
        };
        EczasGen {
            noise: NoiseSource::new(c.seed),
            c,
            sigma: if sigma.is_finite() { sigma } else { 0.0 },
            n: 0,
            ph: 0.0,
            slot_idx: i64::MIN,
            bits: [0; 96],
        }
    }

    fn load_slot(&mut self, slot: i64) {
        self.slot_idx = slot;
        let t0 = slot * 3;
        let minute = t0 - t0.rem_euclid(60);
        let k = ((t0 - minute) / 3) as i32;
        let f = frame_for(minute, k, &self.c);
        for i in 0..96 {
            self.bits[i] = (f[i / 8] >> (7 - i % 8)) & 1;
        }
    }

    fn phase_at(&mut self, slot: i64, u: f64) -> f64 {
        if slot != self.slot_idx {
            self.load_slot(slot);
        }
        let ph0 = |st: u8| if st != 0 { RAMP_RAD } else { 0.0 };
        let j = (u / BIT_SEC).floor();
        if j < 0.0 {
            return ph0(1);
        }
        let j = j as usize;
        if j < 96 {
            let prev = if j == 0 { 1 } else { self.bits[j - 1] };
            let cur = self.bits[j];
            if prev == cur {
                return ph0(cur);
            }
            let r = ((u - j as f64 * BIT_SEC) / RAMP_SEC).min(1.0);
            return ph0(prev) + (ph0(cur) - ph0(prev)) * r;
        }
        // after the frame the keying stays until 2.5 s, then goes back to the state the next frame starts from, slowly
        let last = self.bits[95];
        if last == 1 || u < 2.5 {
            return ph0(last);
        }
        ph0(0) + (ph0(1) - ph0(0)) * ((u - 2.5) / 0.4).min(1.0)
    }
}

impl Generator for EczasGen {
    fn mode(&self) -> ModeId {
        ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        let dph = 2.0 * PI * self.c.cfo_hz / self.c.rate;
        for o in out.iter_mut() {
            let t = self.c.start_utc
                + self.n as f64 / (self.c.rate * (1.0 + self.c.clock_ppm * 1e-6))
                - self.c.delay_ms * 1e-3;
            let mut m = 0.0;
            if !self.c.carrier_only {
                let slot = (t / SLOT_LEN).floor() as i64;
                let u = t - slot as f64 * SLOT_LEN;
                let kslot = ((slot * 3).rem_euclid(60) / 3) as i32;
                m = if kslot % self.c.time_slot_stride.max(1) == 0 || self.c.other_slots {
                    self.phase_at(slot, u)
                } else {
                    RAMP_RAD
                };
            }
            let mut a = self.c.amp;
            if self.c.am_depth > 0.0 {
                a *= 1.0 - self.c.am_depth * (0.5 + 0.5 * (2.0 * PI * t / 7.3).sin());
            }
            let ang = self.ph + m;
            *o = Complex32::new((a * ang.cos()) as f32, (a * ang.sin()) as f32);
            self.ph += dph;
            if self.ph > PI {
                self.ph -= 2.0 * PI;
            } else if self.ph < -PI {
                self.ph += 2.0 * PI;
            }
            self.n += 1;
        }
        if self.sigma > 0.0 {
            self.noise.add(out, self.sigma);
        }
    }
}
