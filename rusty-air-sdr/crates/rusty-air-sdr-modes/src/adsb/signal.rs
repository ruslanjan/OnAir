// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! ADS-B test signal (after core/src/adsb/adsb_gen.cpp and adsb_encode.cpp): a few aircraft near Amsterdam
//! sending extended squitters (identification every 5 s, airborne position alternately even / odd and
//! velocity at 2 Hz each), with random jitter, as 1090 MHz pulse trains at 2 Msps.

use rusty_air_sdr_adsb::{altitude, bits, cpr, crc};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};

/// Small deterministic PRNG (xorshift64*).
#[derive(Debug, Clone)]
pub struct Rng(u64);
impl Rng {
    pub fn new(seed: u64) -> Self {
        Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
    }
    pub fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    pub fn uni(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }
    pub fn range(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.uni()
    }
}

/// One simulated aircraft.
#[derive(Debug, Clone)]
pub struct SimAircraft {
    pub icao: u32,
    pub callsign: &'static str,
    pub lat: f64,
    pub lon: f64,
    pub alt_ft: f64,
    pub gs_kt: f64,
    pub track_deg: f64,
    pub vrate_fpm: f64,
    /// Time (s) the state above is for.
    pub t: f64,
    next_odd: bool,
}

impl SimAircraft {
    /// Moves the aircraft to time `t` (straight line, flat earth over the short steps).
    pub fn advance(&mut self, t: f64) {
        let dt = t - self.t;
        if dt <= 0.0 {
            return;
        }
        let nm = self.gs_kt * dt / 3600.0;
        let a = self.track_deg.to_radians();
        self.lat += nm * a.cos() / 60.0;
        self.lon += nm * a.sin() / (60.0 * self.lat.to_radians().cos());
        self.alt_ft += self.vrate_fpm * dt / 60.0;
        self.t = t;
    }
}

/// The default aircraft.
pub fn fleet() -> Vec<SimAircraft> {
    let ac = |icao, callsign, lat, lon, alt_ft, gs_kt, track_deg, vrate_fpm| SimAircraft {
        icao,
        callsign,
        lat,
        lon,
        alt_ft,
        gs_kt,
        track_deg,
        vrate_fpm,
        t: 0.0,
        next_odd: false,
    };
    vec![
        ac(0x4CA1FA, "RYR12AB", 52.12, 4.33, 37000.0, 450.0, 95.0, 0.0),
        ac(
            0x484506, "KLM1023", 52.31, 4.76, 8000.0, 280.0, 240.0, 1800.0,
        ),
        ac(0x3C6589, "DLH4AB", 52.60, 5.10, 34000.0, 470.0, 280.0, 0.0),
        ac(
            0x400F2B, "BAW256", 51.95, 3.90, 24000.0, 410.0, 60.0, -1500.0,
        ),
        ac(0x4B1805, "SWR7TN", 52.45, 4.20, 39000.0, 490.0, 150.0, 0.0),
    ]
}

/// Puts the parity on a 112-bit DF17 frame whose first 88 bits are filled in.
fn finish(m: &mut [u8; 14]) {
    let p = crc::parity(m, 112);
    bits::set(m, 89, 24, p);
}

fn header(icao: u32) -> [u8; 14] {
    let mut m = [0u8; 14];
    bits::set(&mut m, 1, 5, 17);
    bits::set(&mut m, 6, 3, 5); // capability 5: airborne, level 2+
    bits::set(&mut m, 9, 24, icao & 0xFF_FFFF);
    m
}

/// DF17 identification (TC 4, category A3).
pub fn encode_ident(icao: u32, callsign: &str) -> [u8; 14] {
    let mut m = header(icao);
    bits::set(&mut m, 33, 5, 4);
    bits::set(&mut m, 38, 3, 3);
    let cs = callsign.as_bytes();
    for i in 0..8 {
        let c = cs.get(i).copied().unwrap_or(b' ');
        let v = altitude::char_to_6bit(c);
        bits::set(
            &mut m,
            41 + 6 * i as i32,
            6,
            if v < 0 { 32 } else { v as u32 },
        );
    }
    finish(&mut m);
    m
}

/// The 12-bit altitude field with Q = 1 (25 ft steps).
pub fn alt12(alt_ft: f64) -> u32 {
    let n = (((alt_ft + 1000.0) / 25.0).round().clamp(0.0, 2047.0)) as u32;
    ((n & 0x7E0) << 1) | ((n & 0x10) << 1) | 0x10 | (n & 0xF)
}

/// DF17 airborne position with barometric altitude (TC 11).
pub fn encode_position(icao: u32, lat: f64, lon: f64, alt_ft: f64, odd: bool) -> [u8; 14] {
    let mut m = header(icao);
    bits::set(&mut m, 33, 5, 11);
    bits::set(&mut m, 41, 12, alt12(alt_ft));
    bits::set(&mut m, 54, 1, odd as u32);
    let (la, lo) = cpr::encode_airborne(lat, lon, odd);
    bits::set(&mut m, 55, 17, la as u32);
    bits::set(&mut m, 72, 17, lo as u32);
    finish(&mut m);
    m
}

/// DF17 airborne velocity over ground (TC 19, subtype 1).
pub fn encode_velocity(icao: u32, gs_kt: f64, track_deg: f64, vrate_fpm: f64) -> [u8; 14] {
    let mut m = header(icao);
    bits::set(&mut m, 33, 5, 19);
    bits::set(&mut m, 38, 3, 1);
    bits::set(&mut m, 43, 3, 2); // NACv
    let a = track_deg.to_radians();
    let ve = gs_kt * a.sin();
    let vn = gs_kt * a.cos();
    bits::set(&mut m, 46, 1, (ve < 0.0) as u32);
    bits::set(&mut m, 47, 10, ((ve.abs().round() as u32) + 1).min(1023));
    bits::set(&mut m, 57, 1, (vn < 0.0) as u32);
    bits::set(&mut m, 58, 10, ((vn.abs().round() as u32) + 1).min(1023));
    bits::set(&mut m, 68, 1, 1); // vertical rate from the barometer
    bits::set(&mut m, 69, 1, (vrate_fpm < 0.0) as u32);
    bits::set(
        &mut m,
        70,
        9,
        (((vrate_fpm.abs() / 64.0).round() as u32) + 1).min(511),
    );
    finish(&mut m);
    m
}

/// Pulses (start, end in microseconds from the start of the preamble) of a frame.
fn pulses(frame: &[u8; 14], nbits: usize) -> Vec<(f64, f64)> {
    let mut iv: Vec<(f64, f64)> = vec![(0.0, 0.5), (1.0, 1.5), (3.5, 4.0), (4.5, 5.0)];
    for k in 0..nbits {
        let one = (frame[k >> 3] >> (7 - (k & 7))) & 1 != 0;
        let a = 8.0 + k as f64 + if one { 0.0 } else { 0.5 };
        match iv.last_mut() {
            Some(last) if (last.1 - a).abs() < 1e-9 => last.1 = a + 0.5,
            _ => iv.push((a, a + 0.5)),
        }
    }
    iv
}

struct Burst {
    /// Start of the preamble, microseconds of transmitter time.
    t0_us: f64,
    pulses: Vec<(f64, f64)>,
    amp: f32,
    phase: Complex32,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Kind {
    Ident,
    Position,
    Velocity,
}

struct Chan {
    ac: usize,
    kind: Kind,
    next: f64,
    period: f64,
    jitter: f64,
}

/// Options of the generator (the tests use them).
#[derive(Debug, Clone)]
pub struct GenOptions {
    pub seed: u64,
    /// Sample clock error of the receiver relative to the transmitters, parts per million.
    pub sro_ppm: f64,
    /// Carrier offset, Hz.
    pub freq_hz: f64,
    /// Pulse amplitude.
    pub amp: f32,
}

impl Default for GenOptions {
    fn default() -> Self {
        GenOptions {
            seed: 1,
            sro_ppm: 0.0,
            freq_hz: 0.0,
            amp: 0.5,
        }
    }
}

pub struct AdsbGen {
    opt: GenOptions,
    rng: Rng,
    pub fleet: Vec<SimAircraft>,
    chans: Vec<Chan>,
    bursts: Vec<Burst>,
    /// Output samples produced.
    pos: u64,
    /// Every frame sent: (time s, frame) — the tests compare with it.
    pub sent: Vec<(f64, [u8; 14])>,
    pub keep_sent: bool,
}

impl AdsbGen {
    pub fn new(opt: GenOptions) -> Self {
        let mut rng = Rng::new(opt.seed);
        let fleet = fleet();
        let mut chans = Vec::new();
        for i in 0..fleet.len() {
            for (kind, period, jitter) in [
                (Kind::Ident, 5.0, 0.2),
                (Kind::Position, 0.5, 0.1),
                (Kind::Velocity, 0.5, 0.1),
            ] {
                // the first identification comes early, so that a short listen shows callsigns
                let first = if kind == Kind::Ident {
                    rng.range(0.05, 1.0)
                } else {
                    rng.range(0.01, period)
                };
                chans.push(Chan {
                    ac: i,
                    kind,
                    next: first,
                    period,
                    jitter,
                });
            }
        }
        AdsbGen {
            opt,
            rng,
            fleet,
            chans,
            bursts: Vec::new(),
            pos: 0,
            sent: Vec::new(),
            keep_sent: false,
        }
    }

    fn fs(&self) -> f64 {
        2.0e6 * (1.0 + self.opt.sro_ppm * 1e-6)
    }

    /// Schedules every message that starts before `until_s` (transmitter time), in time order.
    fn schedule(&mut self, until_s: f64) {
        loop {
            let Some((ci, t)) = self
                .chans
                .iter()
                .enumerate()
                .map(|(i, c)| (i, c.next))
                .min_by(|a, b| a.1.total_cmp(&b.1))
            else {
                return;
            };
            if t >= until_s {
                return;
            }
            let (ac, kind) = (self.chans[ci].ac, self.chans[ci].kind);
            let a = &mut self.fleet[ac];
            a.advance(t);
            let frame = match kind {
                Kind::Ident => encode_ident(a.icao, a.callsign),
                Kind::Position => {
                    let odd = a.next_odd;
                    a.next_odd = !odd;
                    encode_position(a.icao, a.lat, a.lon, a.alt_ft, odd)
                }
                Kind::Velocity => encode_velocity(a.icao, a.gs_kt, a.track_deg, a.vrate_fpm),
            };
            let ph = self.rng.range(0.0, std::f64::consts::TAU);
            // each aircraft at its own level, within 6 dB
            let level = 1.0 - 0.1 * ac as f32;
            self.bursts.push(Burst {
                t0_us: t * 1e6,
                pulses: pulses(&frame, 112),
                amp: self.opt.amp * level,
                phase: Complex32::new(ph.cos() as f32, ph.sin() as f32),
            });
            if self.keep_sent {
                self.sent.push((t, frame));
            }
            let c = &mut self.chans[ci];
            c.next += c.period + self.rng.range(-c.jitter, c.jitter);
        }
    }
}

impl Generator for AdsbGen {
    fn mode(&self) -> ModeId {
        crate::adsb::ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        out.fill(Complex32::default());
        if out.is_empty() {
            return;
        }
        let fs = self.fs();
        let sps_us = fs * 1e-6; // samples per microsecond
        let n0 = self.pos;
        let n1 = n0 + out.len() as u64;
        self.schedule(n1 as f64 / fs + 1e-6);
        let half = 0.5 / sps_us; // half a sample, in microseconds
        for b in &self.bursts {
            for &(a, e) in &b.pulses {
                let (ta, te) = (b.t0_us + a, b.t0_us + e);
                // samples whose window [t - half, t + half] meets the pulse
                let first = ((ta - half) * sps_us).ceil().max(n0 as f64) as u64;
                let last = (((te + half) * sps_us).floor()).min(n1 as f64 - 1.0);
                if last < first as f64 {
                    continue;
                }
                for n in first..=(last as u64) {
                    let t = n as f64 / sps_us;
                    let ov = ((t + half).min(te) - (t - half).max(ta)).max(0.0) / (2.0 * half);
                    out[(n - n0) as usize] += b.phase * (b.amp * ov as f32);
                }
            }
        }
        if self.opt.freq_hz != 0.0 {
            for (i, v) in out.iter_mut().enumerate() {
                let t = (n0 + i as u64) as f64 / fs;
                let ph = (std::f64::consts::TAU * self.opt.freq_hz * t) % std::f64::consts::TAU;
                *v *= Complex32::new(ph.cos() as f32, ph.sin() as f32);
            }
        }
        // bursts that ended
        let end_us = n1 as f64 / sps_us;
        self.bursts.retain(|b| b.t0_us + 121.0 > end_us);
        self.pos = n1;
    }
}

/// One frame alone as 2 Msps samples (preamble at `start_us`), for the tests.
#[cfg(test)]
pub(crate) fn frame_signal(
    frame: &[u8; 14],
    nbits: usize,
    amp: f32,
    start_us: f64,
    len: usize,
) -> Vec<Complex32> {
    let mut out = vec![Complex32::default(); len];
    let sps_us = 2.0;
    let half = 0.25;
    for (a, e) in pulses(frame, nbits) {
        let (ta, te) = (start_us + a, start_us + e);
        for (n, v) in out.iter_mut().enumerate() {
            let t = n as f64 / sps_us;
            let ov = ((t + half).min(te) - (t - half).max(ta)).max(0.0) / (2.0 * half);
            *v += Complex32::new(amp * ov as f32, 0.0);
        }
    }
    out
}
