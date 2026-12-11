// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Mode A / C test signal: aircraft answering interrogations (squawk and altitude replies, SPI now and then) and sending Mode S
//! (DF17 identification and position, DF4 / DF5 replies), in Gaussian noise.
//!
//! SNR is the power of a pulse of the reference aircraft over the noise power in the whole sampled band.

use super::proto::{
    PULSE_US, SLOT_F2, SLOT_SPI, SLOT_US, bits_of_altitude, bits_of_squawk, slot_bit,
};
use super::rx::RATE;
use crate::common::Rng;
use rusty_air_sdr_core::{Complex32, Generator};
use std::f64::consts::PI;

#[derive(Clone, Debug)]
pub struct Options {
    pub aircraft: usize,
    pub seed: u64,
    pub snr_db: f64,
    pub cfo_hz: f64,
    /// Clock error of the transmitters, ppm.
    pub clock_ppm: f64,
    pub mode_s: bool,
    /// Mean replies per second per aircraft.
    pub reply_rate: f64,
    /// Levels spread over this many dB (0: all the same).
    pub level_spread_db: f64,
    /// The first aircraft squawks 7700; the second sends SPI.
    pub special: bool,
}

impl Default for Options {
    fn default() -> Self {
        Options {
            aircraft: 12,
            seed: 1,
            snr_db: 25.0,
            cfo_hz: 0.0,
            clock_ppm: 0.0,
            mode_s: true,
            reply_rate: 2.0,
            level_spread_db: 12.0,
            special: true,
        }
    }
}

/// One reply as sent: (time s, bits, Mode C, spi, icao).
pub type Sent = (f64, u16, bool, bool, u32);

struct Plane {
    icao: u32,
    callsign: String,
    squawk: u32,
    alt: f64,
    climb_fps: f64,
    amp: f64,
    cfo: f64,
    lat: f64,
    lon: f64,
    next_reply: f64,
    next_c: bool,
    next_pos: f64,
    next_ident: f64,
    next_surv: f64,
}

struct Tx {
    t: f64,
    /// Pulses (start, end), us from `t`.
    pulses: Vec<(f64, f64)>,
    amp: f64,
    cfo: f64,
    phase: f64,
}

pub struct ModeAcGen {
    o: Options,
    rng: Rng,
    planes: Vec<Plane>,
    queue: Vec<Tx>,
    horizon: f64,
    n: u64,
    sigma: f32,
    /// Replies sent (when `keep_log`).
    pub sent: Vec<Sent>,
    pub keep_log: bool,
    /// Mode S messages sent.
    pub mode_s_sent: u64,
}

const AMP0: f64 = 0.1;

fn ppm_pulses(bytes: &[u8], nbits: usize) -> Vec<(f64, f64)> {
    let mut p = vec![(0.0, 0.5), (1.0, 1.5), (3.5, 4.0), (4.5, 5.0)];
    for i in 0..nbits {
        let one = bytes[i / 8] & (0x80 >> (i % 8)) != 0;
        let s = 8.0 + i as f64 + if one { 0.0 } else { 0.5 };
        p.push((s, s + 0.5));
    }
    p
}

fn with_parity(mut b: [u8; 14], nbits: usize, xor: u32) -> [u8; 14] {
    let p = rusty_air_sdr_adsb::crc::parity(&b, nbits as i32) ^ xor;
    let n = nbits / 8;
    b[n - 3] = (p >> 16) as u8;
    b[n - 2] = (p >> 8) as u8;
    b[n - 1] = p as u8;
    b
}

/// AC13 with Q = 1 (25 ft steps).
fn ac13_q(alt: f64) -> u32 {
    let code = (((alt + 1000.0) / 25.0).round().clamp(0.0, 2047.0)) as u32;
    ((code & 0x7E0) << 2) | ((code & 0x10) << 1) | 0x10 | (code & 0xF)
}

impl ModeAcGen {
    pub fn new(o: Options) -> ModeAcGen {
        let mut rng = Rng::new(o.seed.wrapping_mul(0x9E37_79B9) ^ 0x0ACE);
        let mut planes = Vec::new();
        let n = o.aircraft.min(300);
        for i in 0..n {
            let icao = 0x400000 + rng.below(0x3FFFFF) as u32;
            let letters = [
                b'A' + rng.below(26) as u8,
                b'A' + rng.below(26) as u8,
                b'A' + rng.below(26) as u8,
            ];
            let callsign = format!(
                "{}{}",
                String::from_utf8_lossy(&letters),
                100 + rng.below(9000)
            );
            let mut squawk = (0..4).fold(0, |s, _| s * 10 + rng.below(8) as u32);
            if o.special && i == 0 {
                squawk = 7700;
            } else if [7500, 7600, 7700].contains(&squawk) {
                squawk = 2000;
            }
            let spread = o.level_spread_db.max(0.0);
            let amp = AMP0 * 10f64.powf(spread * (rng.uni() - 0.5) / 20.0);
            planes.push(Plane {
                icao,
                callsign,
                squawk,
                alt: rng.range(2000.0, 39000.0),
                climb_fps: if i % 3 == 0 {
                    rng.range(-25.0, 25.0)
                } else {
                    0.0
                },
                amp,
                cfo: o.cfo_hz + rng.range(-10e3, 10e3),
                lat: 54.6 + rng.range(-1.0, 1.0),
                lon: 25.3 + rng.range(-1.5, 1.5),
                next_reply: rng.uni() * 0.5,
                next_c: rng.uni() < 0.5,
                next_pos: rng.uni() * 0.5,
                next_ident: rng.uni() * 5.0,
                next_surv: rng.uni() * 2.0,
            });
        }
        let sigma = ((AMP0 * AMP0 / 10f64.powf(o.snr_db / 10.0) / 2.0).sqrt()) as f32;
        ModeAcGen {
            o,
            rng,
            planes,
            queue: Vec::new(),
            horizon: 0.0,
            n: 0,
            sigma,
            sent: Vec::new(),
            keep_log: false,
            mode_s_sent: 0,
        }
    }

    /// Transmitter time per receiver sample.
    fn dt(&self) -> f64 {
        (1.0 + self.o.clock_ppm * 1e-6) / RATE
    }

    fn schedule(&mut self, until: f64) {
        let lo = self.horizon;
        let o = self.o.clone();
        let mut new = Vec::new();
        let mut log = Vec::new();
        for (idx, p) in self.planes.iter_mut().enumerate() {
            while p.next_reply < until {
                let t = p.next_reply;
                if t >= lo {
                    let alt = p.alt + p.climb_fps * t;
                    let is_c = p.next_c;
                    let bits = if is_c {
                        bits_of_altitude(alt.round() as i32)
                    } else {
                        bits_of_squawk(p.squawk)
                    };
                    let spi = !is_c && o.special && idx == 1 && t % 60.0 < 18.0;
                    let mut pulses = vec![(0.0, PULSE_US)];
                    for s in 1..=13 {
                        if slot_bit(bits, s) {
                            pulses.push((s as f64 * SLOT_US, s as f64 * SLOT_US + PULSE_US));
                        }
                    }
                    pulses.push((
                        SLOT_F2 as f64 * SLOT_US,
                        SLOT_F2 as f64 * SLOT_US + PULSE_US,
                    ));
                    if spi {
                        pulses.push((
                            SLOT_SPI as f64 * SLOT_US,
                            SLOT_SPI as f64 * SLOT_US + PULSE_US,
                        ));
                    }
                    new.push(Tx {
                        t,
                        pulses,
                        amp: p.amp,
                        cfo: p.cfo,
                        phase: self.rng.uni() * 2.0 * PI,
                    });
                    log.push((t, bits, is_c, spi, p.icao));
                }
                let mean = 0.5 / o.reply_rate.max(0.05);
                p.next_reply += -mean * self.rng.uni().max(1e-9).ln();
                if self.rng.uni() < 0.5 {
                    p.next_c = !p.next_c;
                }
            }
            if !o.mode_s {
                continue;
            }
            let mut ms: Vec<(f64, [u8; 14], usize)> = Vec::new();
            while p.next_pos < until {
                let t = p.next_pos;
                let mut b = [0u8; 14];
                let set =
                    |b: &mut [u8; 14], f: i32, c: i32, v: u32| rusty_air_sdr_adsb::bits::set(b, f, c, v);
                set(&mut b, 1, 5, 17);
                set(&mut b, 6, 3, 5);
                set(&mut b, 9, 24, p.icao);
                set(&mut b, 33, 5, 11);
                let ac = ac13_q(p.alt + p.climb_fps * t);
                set(&mut b, 41, 12, ((ac & 0x1F80) >> 1) | (ac & 0x3F));
                let odd = (t * 2.0) as u64 % 2 == 1;
                let (la, lo2) = rusty_air_sdr_adsb::cpr::encode_airborne(p.lat, p.lon, odd);
                set(&mut b, 54, 1, odd as u32);
                set(&mut b, 55, 17, la as u32);
                set(&mut b, 72, 17, lo2 as u32);
                ms.push((t, with_parity(b, 112, 0), 112));
                p.next_pos += 0.5 + self.rng.uni() * 0.1;
            }
            while p.next_ident < until {
                let t = p.next_ident;
                let mut b = [0u8; 14];
                rusty_air_sdr_adsb::bits::set(&mut b, 1, 5, 17);
                rusty_air_sdr_adsb::bits::set(&mut b, 6, 3, 5);
                rusty_air_sdr_adsb::bits::set(&mut b, 9, 24, p.icao);
                rusty_air_sdr_adsb::bits::set(&mut b, 33, 5, 4);
                let cs: Vec<u8> = format!("{:<8}", p.callsign).bytes().collect();
                for (i, &c) in cs.iter().take(8).enumerate() {
                    let v = rusty_air_sdr_adsb::altitude::char_to_6bit(c).max(32) as u32;
                    rusty_air_sdr_adsb::bits::set(&mut b, 41 + 6 * i as i32, 6, v);
                }
                ms.push((t, with_parity(b, 112, 0), 112));
                p.next_ident += 5.0 + self.rng.uni();
            }
            while p.next_surv < until {
                let t = p.next_surv;
                let mut b = [0u8; 14];
                let df5 = self.rng.uni() < 0.5;
                rusty_air_sdr_adsb::bits::set(&mut b, 1, 5, if df5 { 5 } else { 4 });
                let v = if df5 {
                    rusty_air_sdr_adsb::altitude::encode_id13(p.squawk as i32)
                } else {
                    ac13_q(p.alt + p.climb_fps * t)
                };
                rusty_air_sdr_adsb::bits::set(&mut b, 20, 13, v);
                ms.push((t, with_parity(b, 56, p.icao), 56));
                p.next_surv += 1.0 + self.rng.uni();
            }
            for (t, b, nbits) in ms {
                if t >= lo {
                    new.push(Tx {
                        t,
                        pulses: ppm_pulses(&b, nbits),
                        amp: p.amp,
                        cfo: p.cfo,
                        phase: self.rng.uni() * 2.0 * PI,
                    });
                    self.mode_s_sent += 1;
                }
            }
        }
        if self.keep_log {
            self.sent.extend(log);
        }
        self.queue.extend(new);
        self.horizon = until;
    }

    fn render(&mut self, out: &mut [Complex32]) {
        let dt = self.dt();
        let t0 = self.n as f64 * dt;
        let t1 = t0 + out.len() as f64 * dt;
        for tx in &self.queue {
            for &(a, b) in &tx.pulses {
                let (pa, pb) = (tx.t + a * 1e-6, tx.t + b * 1e-6);
                if pb <= t0 || pa >= t1 {
                    continue;
                }
                // samples whose interval [k, k + 1) overlaps the pulse, weighted by the overlap
                let ka = ((pa - t0) / dt).floor().max(0.0) as usize;
                let kb = (((pb - t0) / dt).ceil() as usize).min(out.len());
                for k in ka..kb {
                    let s0 = t0 + k as f64 * dt;
                    let cover = ((pb.min(s0 + dt) - pa.max(s0)) / dt).clamp(0.0, 1.0);
                    let ph = tx.phase + 2.0 * PI * tx.cfo * (s0 - tx.t);
                    let v = tx.amp * cover;
                    out[k] += Complex32::new((v * ph.cos()) as f32, (v * ph.sin()) as f32);
                }
            }
        }
        // what has been sent completely is dropped
        self.queue.retain(|tx| tx.t + 130e-6 > t1);
    }
}

impl Generator for ModeAcGen {
    fn mode(&self) -> rusty_air_sdr_core::ModeId {
        super::ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        for c in out.chunks_mut(65536) {
            c.fill(Complex32::default());
            let until = (self.n + c.len() as u64) as f64 * self.dt() + 200e-6;
            if until > self.horizon {
                self.schedule(until + 0.05);
            }
            self.render(c);
            crate::common::add_noise(c, self.sigma, &mut self.rng);
            for v in c.iter_mut() {
                v.re = v.re.clamp(-0.95, 0.95);
                v.im = v.im.clamp(-0.95, 0.95);
            }
            self.n += c.len() as u64;
        }
    }
}
