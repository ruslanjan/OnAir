// SPDX-License-Identifier: GPL-3.0-or-later
//! AIS test signal: GMSK bursts (ITU-R M.1371-5 annex 2: BT 0.4, 9600 bit/s,
//! modulation index 0.5) of a small simulated fleet on both AIS channels.
//!
//! Port of `core/src/ais/ais_gen.cpp` (the fleet is smaller). The modulator is
//! the textbook one: each line bit drives a Gaussian frequency pulse, the phase
//! is its integral, one bit turns the carrier by pi/2.

use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use rusty_air_sdr_proto::frame::{fcs_register, nrzi_encode, reverse_octets, stuff};
use std::f64::consts::PI;

const RATE: f64 = 96_000.0;
const BIT_RATE: f64 = 9600.0;
const CHAN_HZ: f64 = 25_000.0;
const BT: f64 = 0.4;
const LEAD_S: f64 = 0.15;
const GAP_S: f64 = 0.05;
const FLAG: [u8; 8] = [0, 1, 1, 1, 1, 1, 1, 0];

// ---- bit fields (the writing side; the reading side is rusty_air_sdr_proto)

pub(crate) fn put_u(b: &mut Vec<u8>, pos: usize, len: usize, v: u32) {
    if b.len() < pos + len {
        b.resize(pos + len, 0);
    }
    for i in 0..len {
        let sh = len - 1 - i;
        b[pos + i] = if sh < 32 { ((v >> sh) & 1) as u8 } else { 0 };
    }
}

pub(crate) fn put_s(b: &mut Vec<u8>, pos: usize, len: usize, v: i32) {
    let u = if len >= 32 {
        v as u32
    } else {
        (v as u32) & ((1u32 << len) - 1)
    };
    put_u(b, pos, len, u);
}

pub(crate) fn put_text(b: &mut Vec<u8>, pos: usize, len: usize, s: &str) {
    let chars: Vec<u8> = s.bytes().collect();
    let mut i = 0;
    while i + 6 <= len {
        let mut c = chars.get(i / 6).copied().unwrap_or(b'@');
        c = c.to_ascii_uppercase();
        let v = match c {
            64..=95 => (c - 64) as u32,
            32..=63 => c as u32,
            _ => 0,
        };
        put_u(b, pos + i, 6, v);
        i += 6;
    }
}

/// The line levels of one burst: 24 bits of training sequence, then NRZI of
/// flag, stuffed payload + FCS, flag and 8 bits of ramp-down.
pub(crate) fn burst_line_bits(payload: &[u8]) -> Vec<u8> {
    let mut fr = payload.to_vec();
    reverse_octets(&mut fr); // octets are sent LSB first
    let crc = !fcs_register(&fr);
    for i in 0..16 {
        fr.push(((crc >> i) & 1) as u8);
    }
    let mut d = FLAG.to_vec();
    let mut st = vec![0u8; fr.len() + fr.len() / 5 + 2];
    let n = stuff(&fr, &mut st).unwrap_or(0);
    d.extend_from_slice(&st[..n]);
    d.extend_from_slice(&FLAG);
    d.extend_from_slice(&[0; 8]);
    let mut line: Vec<u8> = (0..24).map(|i| (i & 1) as u8).collect();
    let mut rest = vec![0u8; d.len()];
    let m = nrzi_encode(&d, 1, &mut rest).unwrap_or(0);
    line.extend_from_slice(&rest[..m]);
    line
}

/// erf, Abramowitz and Stegun 7.1.26 (|error| < 1.5e-7).
fn erf(x: f64) -> f64 {
    let s = if x < 0.0 { -1.0 } else { 1.0 };
    let x = x.abs();
    let t = 1.0 / (1.0 + 0.327_591_1 * x);
    let y = 1.0
        - (((((1.061_405_429 * t - 1.453_152_027) * t) + 1.421_413_741) * t - 0.284_496_736) * t
            + 0.254_829_592)
            * t
            * (-x * x).exp();
    s * y
}

/// Frequency pulse of GMSK: a one bit rectangle through the Gaussian filter
/// (time in bits from the bit centre). Its integral is 1.
pub(crate) fn freq_pulse(x: f64) -> f64 {
    let a = PI * BT * (2.0 / 2f64.ln()).sqrt();
    0.5 * (erf(a * (x + 0.5)) - erf(a * (x - 0.5)))
}

// ---- the fleet

pub(crate) struct Ship {
    pub(crate) mmsi: u32,
    name: &'static str,
    call: &'static str,
    dest: &'static str,
    ship_type: u32,
    dims: [u32; 4],
    draught: f64,
    lat: f64,
    lon: f64,
    sog: f64,
    cog: f64,
    nav: u32,
}

pub(crate) fn fleet() -> Vec<Ship> {
    vec![
        Ship {
            mmsi: 244_123_456,
            name: "ZEELANDIA",
            call: "PBZL",
            dest: "AMSTERDAM",
            ship_type: 70,
            dims: [80, 20, 8, 8],
            draught: 5.4,
            lat: 52.37,
            lon: 4.90,
            sog: 12.3,
            cog: 245.0,
            nav: 0,
        },
        Ship {
            mmsi: 211_234_560,
            name: "ELBE TRADER",
            call: "DABC",
            dest: "HAMBURG",
            ship_type: 79,
            dims: [120, 30, 12, 10],
            draught: 8.2,
            lat: 53.54,
            lon: 9.97,
            sog: 8.1,
            cog: 300.0,
            nav: 0,
        },
        Ship {
            mmsi: 235_009_870,
            name: "SEA BREEZE",
            call: "MXYZ7",
            dest: "",
            ship_type: 37,
            dims: [8, 4, 2, 2],
            draught: 0.0,
            lat: 50.80,
            lon: -1.10,
            sog: 5.5,
            cog: 90.0,
            nav: 15,
        },
        Ship {
            mmsi: 366_999_001,
            name: "PACIFIC STAR",
            call: "WDC1234",
            dest: "OAKLAND",
            ship_type: 80,
            dims: [150, 40, 15, 15],
            draught: 10.5,
            lat: 37.80,
            lon: -122.40,
            sog: 0.0,
            cog: 0.0,
            nav: 1,
        },
    ]
}

/// Position of a ship after `t` seconds on its course.
fn position(s: &Ship, t: f64) -> (f64, f64) {
    let d = s.sog * 0.514_444 * t;
    let b = s.cog.to_radians();
    let lat = s.lat + d * b.cos() / 111_320.0;
    let lon = s.lon + d * b.sin() / (111_320.0 * s.lat.to_radians().cos());
    (lat, lon)
}

pub(crate) fn encode_position(typ: u32, s: &Ship, t: f64, radio: u32) -> Vec<u8> {
    let mut b = Vec::with_capacity(168);
    let (lat, lon) = position(s, t);
    let lon = (lon * 600_000.0).round() as i32;
    let lat = (lat * 600_000.0).round() as i32;
    let sec = (t as u64 % 60) as u32;
    put_u(&mut b, 0, 6, typ);
    put_u(&mut b, 8, 30, s.mmsi);
    if typ <= 3 {
        put_u(&mut b, 38, 4, s.nav);
        put_s(&mut b, 42, 8, if s.nav == 1 { -128 } else { 0 });
        put_u(&mut b, 50, 10, (s.sog * 10.0).round() as u32);
        put_u(&mut b, 60, 1, 1);
        put_s(&mut b, 61, 28, lon);
        put_s(&mut b, 89, 27, lat);
        put_u(&mut b, 116, 12, ((s.cog * 10.0).round() as u32) % 3600);
        put_u(&mut b, 128, 9, (s.cog.round() as u32) % 360);
        put_u(&mut b, 137, 6, sec);
        put_u(&mut b, 149, 19, radio);
    } else {
        // 18: class B position
        put_u(&mut b, 46, 10, (s.sog * 10.0).round() as u32);
        put_u(&mut b, 56, 1, 1);
        put_s(&mut b, 57, 28, lon);
        put_s(&mut b, 85, 27, lat);
        put_u(&mut b, 112, 12, ((s.cog * 10.0).round() as u32) % 3600);
        put_u(&mut b, 124, 9, (s.cog.round() as u32) % 360);
        put_u(&mut b, 133, 6, sec);
        put_u(&mut b, 141, 1, 1);
        put_u(&mut b, 143, 3, 0b111);
        put_u(&mut b, 148, 1, 1);
        put_u(&mut b, 149, 19, radio);
    }
    b.resize(168, 0);
    b
}

fn encode_static5(s: &Ship) -> Vec<u8> {
    let mut b = Vec::with_capacity(424);
    put_u(&mut b, 0, 6, 5);
    put_u(&mut b, 8, 30, s.mmsi);
    put_u(&mut b, 40, 30, 9_000_000 + s.mmsi % 999_999);
    put_text(&mut b, 70, 42, s.call);
    put_text(&mut b, 112, 120, s.name);
    put_u(&mut b, 232, 8, s.ship_type);
    put_u(&mut b, 240, 9, s.dims[0]);
    put_u(&mut b, 249, 9, s.dims[1]);
    put_u(&mut b, 258, 6, s.dims[2]);
    put_u(&mut b, 264, 6, s.dims[3]);
    put_u(&mut b, 270, 4, 1);
    put_u(&mut b, 274, 4, 6);
    put_u(&mut b, 278, 5, 15);
    put_u(&mut b, 283, 5, 14);
    put_u(&mut b, 288, 6, 30);
    put_u(&mut b, 294, 8, (s.draught * 10.0).round() as u32);
    put_text(&mut b, 302, 120, s.dest);
    b.resize(424, 0);
    b
}

fn encode24(s: &Ship, part: u32) -> Vec<u8> {
    let mut b = Vec::with_capacity(168);
    put_u(&mut b, 0, 6, 24);
    put_u(&mut b, 8, 30, s.mmsi);
    put_u(&mut b, 38, 2, part);
    if part == 0 {
        put_text(&mut b, 40, 120, s.name);
    } else {
        put_u(&mut b, 40, 8, s.ship_type);
        put_text(&mut b, 48, 18, "SRT");
        put_u(&mut b, 66, 4, 3);
        put_u(&mut b, 70, 20, 100_000 + s.mmsi % 800_000);
        put_text(&mut b, 90, 42, s.call);
        put_u(&mut b, 132, 9, s.dims[0]);
        put_u(&mut b, 141, 9, s.dims[1]);
        put_u(&mut b, 150, 6, s.dims[2]);
        put_u(&mut b, 156, 6, s.dims[3]);
    }
    b.resize(168, 0);
    b
}

/// Channel (0 = A at -25 kHz, 1 = B at +25 kHz) and payload bits of every burst of one cycle.
fn cycle_messages(fleet: &[Ship], t: f64, radio: &mut u32) -> Vec<(usize, Vec<u8>)> {
    let mut r = || {
        *radio = radio.wrapping_mul(1_103_515_245).wrapping_add(12_345);
        (*radio >> 8) & 0x7FFFF
    };
    vec![
        (0, encode_position(1, &fleet[0], t, r())),
        (1, encode_position(1, &fleet[1], t, r())),
        (0, encode_static5(&fleet[1])),
        (1, encode_position(18, &fleet[2], t, r())),
        (0, encode24(&fleet[2], 0)),
        (1, encode24(&fleet[2], 1)),
        (0, encode_position(3, &fleet[3], t, r())),
        (1, encode_static5(&fleet[0])),
    ]
}

/// Number of bursts in one generator cycle (for the tests).
#[cfg(test)]
pub(crate) const CYCLE_BURSTS: usize = 8;

/// The AIS test-signal generator.
pub struct AisGenerator {
    fleet: Vec<Ship>,
    amp: f32,
    bit_rate: f64,
    cfo_hz: f64,
    cycle: Vec<Complex32>,
    pos: usize,
    cycle_no: u64,
    radio: u32,
}

impl AisGenerator {
    pub fn new() -> Self {
        Self::with_offsets(0.0, 0.0)
    }

    /// A generator with a carrier offset (Hz) and a symbol-rate error (ppm).
    pub fn with_offsets(cfo_hz: f64, ppm: f64) -> Self {
        let mut g = AisGenerator {
            fleet: fleet(),
            amp: 0.5,
            bit_rate: BIT_RATE * (1.0 + ppm * 1e-6),
            cfo_hz,
            cycle: Vec::new(),
            pos: 0,
            cycle_no: 0,
            radio: 0x1234_5678,
        };
        g.render();
        g
    }

    /// Samples per cycle.
    #[cfg(test)]
    pub(crate) fn cycle_len(&self) -> usize {
        self.cycle.len()
    }

    fn render(&mut self) {
        let t = self.cycle_no as f64 * 2.0;
        let msgs = cycle_messages(&self.fleet, t, &mut self.radio);
        let mut out = vec![Complex32::default(); (LEAD_S * RATE) as usize];
        let du = self.bit_rate / RATE;
        for (k, (ch, payload)) in msgs.iter().enumerate() {
            let line = burst_line_bits(payload);
            let nbits = line.len() as f64;
            let fc = if *ch == 0 { -CHAN_HZ } else { CHAN_HZ } + self.cfo_hz;
            let w = 2.0 * PI * fc / RATE;
            let mut phi = (k as f64 * 1.7) % (2.0 * PI); // start phase
            let mut carrier = 0.0f64;
            let mut u = 0.0f64;
            while u <= nbits {
                // instantaneous frequency in bits: sum of the pulses of the bits near u
                let kc = u.floor() as i64;
                let mut f = 0.0;
                for kk in (kc - 3)..=(kc + 3) {
                    if kk < 0 || kk >= line.len() as i64 {
                        continue;
                    }
                    let a = if line[kk as usize] != 0 { 1.0 } else { -1.0 };
                    f += a * freq_pulse(u - kk as f64 - 0.5);
                }
                let env = if u < 4.0 {
                    0.5 * (1.0 - (PI * u / 4.0).cos())
                } else if u > nbits - 4.0 {
                    0.5 * (1.0 - (PI * (nbits - u) / 4.0).cos())
                } else {
                    1.0
                };
                let ang = carrier + phi;
                out.push(
                    Complex32::new((env * ang.cos()) as f32, (env * ang.sin()) as f32) * self.amp,
                );
                phi += PI / 2.0 * f * du;
                carrier += w;
                u += du;
            }
            out.extend(std::iter::repeat_n(
                Complex32::default(),
                (GAP_S * RATE) as usize,
            ));
        }
        self.cycle = out;
        self.pos = 0;
        self.cycle_no += 1;
    }
}

impl Default for AisGenerator {
    fn default() -> Self {
        Self::new()
    }
}

impl Generator for AisGenerator {
    fn mode(&self) -> ModeId {
        crate::ais::ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let mut i = 0;
        while i < out.len() {
            if self.pos >= self.cycle.len() {
                self.render();
                if self.cycle.is_empty() {
                    out[i..].fill(Complex32::default());
                    return;
                }
            }
            let n = (self.cycle.len() - self.pos).min(out.len() - i);
            out[i..i + n].copy_from_slice(&self.cycle[self.pos..self.pos + n]);
            self.pos += n;
            i += n;
        }
    }
}
