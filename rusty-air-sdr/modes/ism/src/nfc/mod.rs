// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! NFC / RFID at 13.56 MHz: ISO/IEC 14443 Type A at 106 kbit/s (reader and tag), REQB / ATQB, ISO/IEC 15693 inventory, NDEF.
//! Receive only. Port of core/src/nfc without the transmitter (nfc_tx.cpp).

pub mod proto;
pub mod rx;

#[cfg(test)]
mod tests;

use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Generator, ModeId, Receiver};
use proto::{crc_a, crc_b, with_crc};
use rx::{ETU, SUB_A, SUB_V, bytes_to_bits, bytes_to_miller};
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("nfc_rfid_13_56_mhz");
pub const RATE: f64 = 4e6;
pub const MIN_RATE: f64 = 2e6;
pub const DEFAULT_HZ: f64 = 13.56e6;

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(rx::NfcReceiver::new(ID, RATE))
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(NfcGen::new(GenConfig::default()))
}

/// The UID of the Type A test tag.
pub const TEST_UID: [u8; 4] = [0x04, 0xA1, 0xB2, 0xC3];
/// The UID of the ISO 15693 test tag, most significant first.
pub const TEST_UID_V: [u8; 8] = [0xE0, 0x04, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06];

#[derive(Clone, Debug)]
pub struct GenConfig {
    pub fs: f64,
    pub amp: f64,
    /// Tag load-modulation depth (kept below the reader pause threshold).
    pub load_depth: f64,
    /// Carrier to noise in 100 kHz; >= 99: no noise.
    pub snr_db: f64,
    pub cfo_hz: f64,
    /// Exchanges played in turn: 0 Type A (REQA ... READ with NDEF), 1 ISO 15693 inventory, 2 REQB / ATQB.
    pub sessions: Vec<u8>,
    pub seed: u64,
}

impl Default for GenConfig {
    fn default() -> Self {
        GenConfig {
            fs: RATE,
            amp: 0.3,
            load_depth: 0.35,
            snr_db: 40.0,
            cfo_hz: 0.0,
            sessions: vec![0, 1, 2],
            seed: 1,
        }
    }
}

struct Render {
    fs: f64,
    amp: f64,
    depth: f64,
    field: Vec<f32>,
    sub: Vec<f32>,
}

impl Render {
    fn sp(&self) -> f64 {
        self.fs * ETU
    }
    fn idle(&mut self) {
        let n = (self.sp() * 20.0) as usize;
        self.field.extend(std::iter::repeat_n(self.amp as f32, n));
        self.sub.resize(self.field.len(), 0.0);
    }
    /// A Type A reader frame: 100 % ASK modified Miller.
    fn reader_a(&mut self, bytes: &[u8], bits: usize) {
        self.idle();
        let seq = bytes_to_miller(bytes, bits);
        let sp = self.sp();
        let base = self.field.len();
        let total = (seq.len() as f64 * sp).round() as usize;
        self.field
            .extend(std::iter::repeat_n(self.amp as f32, total));
        let pw = (sp * 0.3).max(2.0) as usize;
        for (k, &s) in seq.iter().enumerate() {
            let c = match s {
                1 => (k as f64 + 0.75) * sp, // X: pause in the second half
                2 => (k as f64 + 0.25) * sp, // Z: pause in the first half
                _ => continue,
            };
            let start = base + c.round() as usize;
            for i in start..(start + pw).min(self.field.len()) {
                self.field[i] = (self.amp * 0.02) as f32;
            }
        }
        self.sub.resize(self.field.len(), 0.0);
    }
    /// A tag answer: the subcarrier on the active Manchester halves, after a full-on start etu.
    fn tag(&mut self, bits: &[u8], sub_hz: f64, etu_samples: f64) {
        self.idle();
        let mut halves = vec![1u8, 1];
        for &b in bits {
            halves.push(b);
            halves.push(1 - b);
        }
        let half = etu_samples / 2.0;
        let total = (halves.len() as f64 * half).round() as usize;
        let mut ph = 0f64;
        for i in 0..total {
            let h = (i as f64 / half) as usize;
            let on = halves.get(h).is_some_and(|&v| v == 1);
            self.sub.push(if on {
                (self.depth * self.amp * ph.cos()) as f32
            } else {
                0.0
            });
            ph += 2.0 * PI * sub_hz / self.fs;
        }
        self.field.resize(self.sub.len(), self.amp as f32);
    }
    fn tag_a(&mut self, bytes: &[u8], bits: usize) {
        let b = bytes_to_bits(bytes, bits);
        let sp = self.sp();
        self.tag(&b, SUB_A, sp);
    }
}

/// One pass of the scripted exchanges, clean.
pub fn render(c: &GenConfig) -> Vec<Complex32> {
    let mut r = Render {
        fs: c.fs,
        amp: c.amp,
        depth: c.load_depth,
        field: Vec::new(),
        sub: Vec::new(),
    };
    for &s in &c.sessions {
        match s {
            0 => {
                let u = TEST_UID;
                let bcc = u.iter().fold(0, |a, &v| a ^ v);
                r.reader_a(&[0x26], 7); // REQA
                r.tag_a(&[0x04, 0x00], 16); // ATQA (4-byte UID)
                r.reader_a(&[0x93, 0x20], 16); // anticollision CL1
                r.tag_a(&[u[0], u[1], u[2], u[3], bcc], 40);
                let sel = with_crc(&[0x93, 0x70, u[0], u[1], u[2], u[3], bcc], crc_a);
                r.reader_a(&sel, sel.len() * 8);
                let sak = with_crc(&[0x00], crc_a);
                r.tag_a(&sak, 24);
                let rd = with_crc(&[0x30, 0x04], crc_a);
                r.reader_a(&rd, 32);
                // NDEF: TLV 0x03, record (SR, well-known "U"), URI id 0x03 ("http://") + "nfc.example", terminator
                let host = b"nfc.example";
                let mut ndef = vec![0x03, 0, 0xD1, 0x01, host.len() as u8 + 1, b'U', 0x03];
                ndef.extend_from_slice(host);
                ndef.push(0xFE);
                ndef[1] = (ndef.len() - 3) as u8;
                let ans = with_crc(&ndef, crc_a);
                r.tag_a(&ans, ans.len() * 8);
            }
            1 => {
                // reader inventory as 1-of-4 pulse position
                let inv = with_crc(&[0x26, 0x01, 0x00], crc_b);
                r.idle();
                let sp = r.sp();
                let pw = (sp * 0.3).max(2.0) as usize;
                // a start pause one symbol ahead of the data (the grid origin)
                let base = r.field.len();
                r.field
                    .extend(std::iter::repeat_n(r.amp as f32, (sp * 8.0) as usize));
                for i in base..base + pw {
                    r.field[i] = (r.amp * 0.02) as f32;
                }
                for &by in &inv {
                    for sh in [0, 2, 4, 6] {
                        let v = (by >> sh) & 3;
                        let base = r.field.len();
                        r.field
                            .extend(std::iter::repeat_n(r.amp as f32, (sp * 8.0) as usize));
                        let c = base + (sp + v as f64 * sp * 2.0) as usize;
                        for i in c..(c + pw).min(r.field.len()) {
                            r.field[i] = (r.amp * 0.02) as f32;
                        }
                    }
                }
                r.sub.resize(r.field.len(), 0.0);
                // tag inventory response: flags, DSFID, UID least significant byte first
                let mut resp = vec![0x00, 0x00];
                resp.extend(TEST_UID_V.iter().rev());
                let resp = with_crc(&resp, crc_b);
                let bits: Vec<u8> = resp
                    .iter()
                    .flat_map(|&b| (0..8).map(move |k| (b >> k) & 1))
                    .collect();
                r.tag(&bits, SUB_V, sp * 4.0);
            }
            _ => {
                // REQB and ATQB, through the Type A physical layer as in the C++
                let req = with_crc(&[0x05, 0x00, 0x00], crc_b);
                r.reader_a(&req, req.len() * 8);
                let atqb = with_crc(&[0x50, 0x11, 0x22, 0x33, 0x44, 0, 0, 0, 0, 0, 0, 0], crc_b);
                r.tag_a(&atqb, atqb.len() * 8);
            }
        }
    }
    r.idle();
    r.field
        .iter()
        .zip(&r.sub)
        .map(|(&f, &s)| Complex32::new(f + s, 0.0))
        .collect()
}

/// The test signal: the rendered exchanges in a loop, with a carrier offset and white noise.
pub struct NfcGen {
    buf: Vec<Complex32>,
    pos: usize,
    ph: f64,
    step: f64,
    sigma: f64,
    rng: Rng,
}

impl NfcGen {
    pub fn new(c: GenConfig) -> NfcGen {
        let mut buf = render(&c);
        if buf.is_empty() {
            buf = vec![Complex32::new(c.amp as f32, 0.0); 1000];
        }
        let sigma = if c.snr_db < 99.0 {
            (c.amp * c.amp * c.fs / (2.0 * 1e5 * 10f64.powf(c.snr_db / 10.0))).sqrt()
        } else {
            0.0
        };
        NfcGen {
            buf,
            pos: 0,
            ph: 0.0,
            step: 2.0 * PI * c.cfo_hz / c.fs,
            sigma,
            rng: Rng::new(c.seed),
        }
    }

    /// Samples in one pass of the exchanges.
    pub fn period(&self) -> usize {
        self.buf.len()
    }
}

impl Generator for NfcGen {
    fn mode(&self) -> ModeId {
        ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            let mut v = self.buf[self.pos];
            self.pos = (self.pos + 1) % self.buf.len();
            if self.step != 0.0 {
                v *= Complex32::new(self.ph.cos() as f32, self.ph.sin() as f32);
                self.ph = (self.ph + self.step) % (2.0 * PI);
            }
            if self.sigma > 0.0 {
                v += self.rng.noise(self.sigma);
            }
            *o = v;
        }
    }
}
