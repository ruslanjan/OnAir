// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Flipper chat test signal: a conversation of two made-up Flippers, plain lines and lines encrypted with the password
//! "onair" (one long enough to need several packets), as CC1101 GFSK (BT 0.5, raised-cosine ramps), looping; every pass is
//! encrypted again with the next counters, as the Flippers would. The SNR is the carrier power over the noise in 100 kHz. Port
//! of core/src/esubghz/esubghz_gen.cpp (the transmitter is not ported).

use super::proto::{self, BAUD, CHUNK_GAP_SEC, DEVIATION_HZ, GAUSS_BT, Key, TX_PREAMBLE_OCTETS};
use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

pub const TEST_PASSWORD: &str = "onair";

/// (line, encrypted, gap after it in seconds)
pub fn script() -> Vec<(&'static str, bool, f64)> {
    vec![
        ("Flipper1 joined chat.", false, 0.6),
        ("Flipper1: hello from the test signal", false, 0.9),
        ("Flipper2: hi! plain text works", false, 0.9),
        (
            "Flipper1: this line is encrypted with AES-256-GCM",
            true,
            0.9,
        ),
        (
            "Flipper2: and this one is long enough to need more than one packet on the air, so the receiver joins them",
            true,
            1.2,
        ),
        ("Flipper2 left chat.", false, 1.5),
    ]
}

fn erf(x: f64) -> f64 {
    // Abramowitz and Stegun 7.1.26 is too coarse for a pulse shape; this series / continued fraction pair is good to 1e-12
    let t = x.abs();
    let r = if t < 2.5 {
        let mut sum = t;
        let mut term = t;
        let x2 = t * t;
        for n in 1..60 {
            term *= -x2 / n as f64;
            sum += term / (2 * n + 1) as f64;
        }
        2.0 / PI.sqrt() * sum
    } else {
        // erfc continued fraction
        let mut f = 0.0;
        for k in (1..60).rev() {
            f = k as f64 / 2.0 / (t + f);
        }
        1.0 - (-t * t).exp() / PI.sqrt() / (t + f)
    };
    if x < 0.0 { -r } else { r }
}

/// GFSK of whole octets at `rate`, `offset_hz` from 0, amplitude `amp`, appended to `out`.
pub fn modulate(
    octets: &[u8],
    rate: f64,
    offset_hz: f64,
    amp: f32,
    out: &mut Vec<Complex32>,
    phase: &mut f64,
) {
    let sps = rate / BAUD;
    let half = (2.0 * sps).ceil() as i64;
    let a = PI * GAUSS_BT * (2.0 / 2f64.ln()).sqrt();
    let g: Vec<f64> = (-half..=half)
        .map(|i| {
            let t = i as f64 / sps;
            0.5 * (erf(a * (t + 0.5)) - erf(a * (t - 0.5)))
        })
        .collect();
    let nb = octets.len() * 8;
    let ns = (nb as f64 * sps).ceil() as usize;
    let mut f = vec![0f64; ns];
    for b in 0..nb {
        let s = if (octets[b / 8] >> (7 - b % 8)) & 1 != 0 {
            1.0
        } else {
            -1.0
        };
        let c0 = ((b as f64 + 0.5) * sps).round() as i64;
        for i in -half..=half {
            let k = c0 + i;
            if k >= 0 && (k as usize) < ns {
                f[k as usize] += s * g[(i + half) as usize];
            }
        }
    }
    let ramp = (sps.round() as usize).max(2);
    let w = 2.0 * PI * DEVIATION_HZ / rate;
    let wo = 2.0 * PI * offset_hz / rate;
    for k in 0..ns + ramp {
        *phase += w * f[k.min(ns.saturating_sub(1))] + wo;
        *phase = phase.rem_euclid(2.0 * PI);
        let mut gain = amp;
        if k < ramp {
            gain *= (0.5 - 0.5 * (PI * k as f64 / ramp as f64).cos()) as f32;
        } else if k >= ns {
            gain *= (0.5 + 0.5 * (PI * (k - ns + 1) as f64 / ramp as f64).cos()) as f32;
        }
        out.push(Complex32::new(
            gain * phase.cos() as f32,
            gain * phase.sin() as f32,
        ));
    }
}

/// One message as packets 20 ms apart, with `lead` seconds of silence before.
pub fn message_iq(msg: &[u8], rate: f64, offset_hz: f64, amp: f32, lead: f64) -> Vec<Complex32> {
    let mut out = vec![Complex32::new(0.0, 0.0); (lead * rate) as usize];
    let mut ph = 0.0;
    for (i, c) in proto::split_message(msg).iter().enumerate() {
        if i > 0 {
            out.extend(std::iter::repeat_n(
                Complex32::new(0.0, 0.0),
                (CHUNK_GAP_SEC * rate) as usize,
            ));
        }
        modulate(
            &proto::packet_octets(c, TX_PREAMBLE_OCTETS),
            rate,
            offset_hz,
            amp,
            &mut out,
            &mut ph,
        );
    }
    out
}

/// One chat session's sender: a run id and the counter from 1.
pub struct Sender {
    pub run_id: u64,
    pub counter: u32,
}

impl Sender {
    pub fn encode(&mut self, key: Option<&Key>, line: &str, rng: &mut Rng) -> Vec<u8> {
        match key {
            None => proto::encode_plain(line),
            Some(k) => {
                let mut iv = [0u8; 12];
                iv.iter_mut().for_each(|b| *b = rng.next_u32() as u8);
                let m = proto::encode_encrypted(k, self.run_id, self.counter, &iv, line);
                self.counter += 1;
                m
            }
        }
    }
}

pub struct FlipperGen {
    id: ModeId,
    rate: f64,
    off: f64,
    key: Key,
    f1: Sender,
    f2: Sender,
    lp: Vec<Complex32>,
    pos: usize,
    sigma: f64,
    rng: Rng,
    iv_rng: Rng,
}

const AMP: f32 = 0.25;

impl FlipperGen {
    pub fn new(id: ModeId, rate: f64, snr_db: f64, cfo_hz: f64, seed: u64) -> Self {
        let rate = if rate.is_finite() && rate >= 4.0 * BAUD {
            rate
        } else {
            200e3
        };
        let sigma = if snr_db.is_finite() && snr_db < 99.0 {
            ((AMP * AMP) as f64 / 10f64.powf(snr_db / 10.0) * rate / 100e3 / 2.0).sqrt()
        } else {
            0.0
        };
        let mut g = FlipperGen {
            id,
            rate,
            off: cfo_hz,
            key: proto::key_from_password(TEST_PASSWORD),
            f1: Sender {
                run_id: 0x1111_1111_1111_1111,
                counter: 1,
            },
            f2: Sender {
                run_id: 0x2222_2222_2222_2222,
                counter: 1,
            },
            lp: Vec::new(),
            pos: 0,
            sigma,
            rng: Rng::new(seed),
            iv_rng: Rng::new(seed ^ 0xA5A5),
        };
        g.build();
        g
    }

    fn build(&mut self) {
        self.lp.clear();
        for (line, enc, gap) in script() {
            let who = if line.starts_with("Flipper2") {
                &mut self.f2
            } else {
                &mut self.f1
            };
            let m = who.encode(enc.then_some(&self.key), line, &mut self.iv_rng);
            let iq = message_iq(&m, self.rate, self.off, AMP, 0.01);
            self.lp.extend(iq);
            self.lp.extend(std::iter::repeat_n(
                Complex32::new(0.0, 0.0),
                (gap * self.rate) as usize,
            ));
        }
    }

    /// Seconds of one pass of the conversation.
    pub fn pass_sec(&self) -> f64 {
        self.lp.len() as f64 / self.rate
    }

    pub fn fill(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            let mut v = self.lp[self.pos];
            self.pos += 1;
            if self.pos >= self.lp.len() {
                self.pos = 0;
                self.build();
            }
            if self.sigma > 0.0 {
                v += self.rng.noise(self.sigma);
            }
            *o = v;
        }
    }
}

impl Generator for FlipperGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.fill(out);
    }
}
