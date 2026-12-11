// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! EN 12253 / EN 12795 DSRC tolling downlink: ASK at 500 kbit/s, FM0. HDLC flags, bit stuffing and the FCS are checked;
//! identifying structure only: the link identifier and any content are never shown or kept.

use super::{Dec, Facts, Sink};
use rusty_air_sdr_core::Complex32;

/// CRC-16/X.25 as HDLC sends it.
pub fn dsrc_fcs(p: &[u8]) -> u16 {
    let mut c = 0xFFFFu16;
    for &b in p {
        c ^= b as u16;
        for _ in 0..8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0x8408
            } else {
                c >> 1
            };
        }
    }
    !c
}

/// The shape of a frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DsrcFrame {
    pub bytes: usize,
    pub lid_bytes: usize,
    pub broadcast: bool,
    pub control: u8,
}

/// A frame between flags including its FCS; `None` when the FCS fails.
pub fn dsrc_frame(p: &[u8]) -> Option<DsrcFrame> {
    let n = p.len();
    if n < 4 || dsrc_fcs(&p[..n - 2]) != (p[n - 2] as u16 | ((p[n - 1] as u16) << 8)) {
        return None;
    }
    let mut i = 0;
    while i < n - 2 && p[i] & 1 == 0 {
        i += 1; // the link identifier ends with a byte whose lowest bit is set
    }
    Some(DsrcFrame {
        bytes: n - 2,
        lid_bytes: i + 1,
        broadcast: n >= 6 && p[..4] == [0xFF; 4],
        control: if i + 1 < n - 2 { p[i + 1] } else { 0 },
    })
}

pub struct Dsrc {
    spb: f64,
    avg: f32,
    last: u8,
    since: f64,
    shift: u8,
    in_frame: bool,
    have: bool,
    ones: u32,
    bits: Vec<u8>,
    frames: u64,
    broadcast: u64,
}

impl Dsrc {
    pub fn new(fs: f64) -> Dsrc {
        Dsrc {
            spb: (fs / 500e3).max(2.0),
            avg: 0.0,
            last: 0,
            since: 0.0,
            shift: 0,
            in_frame: false,
            have: false,
            ones: 0,
            bits: Vec::new(),
            frames: 0,
            broadcast: 0,
        }
    }
    fn edge(&mut self, ib: f64, s: &mut Sink) {
        if !(0.3..=1.25).contains(&ib) {
            self.have = false;
            self.in_frame = false;
            return;
        }
        if ib > 0.75 {
            self.bit(1, s); // a full bit between boundaries
            self.have = false;
            return;
        }
        if self.have {
            self.bit(0, s); // a half bit: two make a zero
            self.have = false;
        } else {
            self.have = true;
        }
    }
    fn bit(&mut self, b: u8, s: &mut Sink) {
        self.shift = (self.shift >> 1) | (b << 7);
        if self.shift == 0x7E {
            if self.in_frame && self.bits.len() >= 32 {
                self.close(s);
            }
            self.in_frame = true;
            self.bits.clear();
            self.ones = 0;
            s.energy();
            return;
        }
        if !self.in_frame {
            return;
        }
        if b != 0 {
            self.ones += 1;
            self.bits.push(1);
            if self.bits.len() > 8 * 400 {
                self.in_frame = false;
            }
        } else {
            if self.ones == 5 {
                self.ones = 0; // a stuffed zero
                return;
            }
            self.ones = 0;
            self.bits.push(0);
        }
    }
    fn close(&mut self, s: &mut Sink) {
        let mut have = self.bits.len();
        if have >= 7 {
            have -= 7; // the flag's own first seven bits came in with the data
        }
        let nb = have / 8;
        if !(4..=300).contains(&nb) {
            s.bad();
            return;
        }
        let mut f = vec![0u8; nb];
        for i in 0..nb * 8 {
            f[i / 8] |= self.bits[i] << (i % 8);
        }
        let Some(d) = dsrc_frame(&f) else {
            s.bad();
            return;
        };
        self.frames += 1;
        if d.broadcast {
            self.broadcast += 1;
        }
        s.good(0.0, 0.0);
        s.row(
            if d.broadcast {
                "Beacon broadcast"
            } else {
                "Private link"
            },
            "-",
            &format!(
                "{} bytes, control {:02X} ({} link identifier, value not shown)",
                d.bytes,
                d.control,
                if d.broadcast { "broadcast" } else { "private" }
            ),
            0.0,
            None,
        );
    }
}

impl Dec for Dsrc {
    fn feed(&mut self, x: &[Complex32], s: &mut Sink) {
        for v in x {
            let e = v.norm();
            self.avg += (e - self.avg) * if e > 2.0 * self.avg { 0.05 } else { 0.002 }; // quick attack: a beacon starts from silence
            let lvl = (e > self.avg) as u8;
            self.since += 1.0;
            if lvl != self.last {
                self.last = lvl;
                let t = self.since / self.spb;
                self.since = 0.0;
                self.edge(t, s);
            }
        }
    }
    fn reset(&mut self) {
        let (f, b, spb) = (self.frames, self.broadcast, self.spb);
        *self = Dsrc::new(spb * 500e3);
        self.frames = f;
        self.broadcast = b;
    }
    fn fill(&self, t: &mut Facts) {
        t.headline = if self.frames > 0 {
            format!("{} frames ({} broadcast)", self.frames, self.broadcast)
        } else {
            "listening for roadside beacons".into()
        };
        t.fact("content", "not decoded and not stored: frame shape only");
    }
}

// ---------------------------------------------------------------- test signal

fn fm0(half: &mut Vec<u8>, bit: u8, cur: &mut u8) {
    *cur ^= 1;
    half.push(*cur);
    if bit == 0 {
        *cur ^= 1;
    }
    half.push(*cur);
}

/// FM0 ASK at 500 kbit/s of HDLC frames (the FCS is appended), with a run-in of ones; levels 1 and 1 - `depth`.
pub fn dsrc_scene(fs: f64, frames: &[Vec<u8>], cfo: f64, depth: f32) -> Vec<Complex32> {
    let mut half = Vec::new();
    let mut cur = 0u8;
    for _ in 0..64 {
        fm0(&mut half, 1, &mut cur);
    }
    let send =
        |b: u8, half: &mut Vec<u8>, cur: &mut u8| (0..8).for_each(|i| fm0(half, (b >> i) & 1, cur));
    for fr in frames {
        let mut f = fr.clone();
        let c = dsrc_fcs(&f);
        f.extend([c as u8, (c >> 8) as u8]);
        send(0x7E, &mut half, &mut cur);
        let mut ones = 0;
        for b in f {
            for i in 0..8 {
                let v = (b >> i) & 1;
                fm0(&mut half, v, &mut cur);
                if v != 0 {
                    ones += 1;
                    if ones == 5 {
                        fm0(&mut half, 0, &mut cur);
                        ones = 0;
                    }
                } else {
                    ones = 0;
                }
            }
        }
        send(0x7E, &mut half, &mut cur);
        for _ in 0..40 {
            fm0(&mut half, 1, &mut cur);
        }
    }
    let sph = fs / 1e6;
    let mut x = vec![Complex32::default(); (fs * 0.0005) as usize];
    let mut p = 0.0f64;
    let d = 2.0 * std::f64::consts::PI * cfo / fs;
    let mut t = x.len() as f64;
    for l in half {
        t += sph;
        while (x.len() as f64) < t {
            x.push(Complex32::from_polar(
                if l != 0 { 1.0 } else { 1.0 - depth },
                p as f32,
            ));
            p += d;
        }
    }
    x.resize(x.len() + (fs * 0.0005) as usize, Complex32::default());
    x
}

/// The test frames: a broadcast beacon and a private frame that needs stuffing.
pub fn dsrc_test_frames() -> Vec<Vec<u8>> {
    vec![
        vec![
            0xFF, 0xFF, 0xFF, 0xFF, 0x03, 0x50, 0x12, 0x34, 0x56, 0xF8, 0xF8, 0xF8, 0x01,
        ],
        vec![0x10, 0x22, 0x31, 0x03, 0xAB, 0xCD, 0x7E, 0xFE, 0xFF, 0xFF],
    ]
}
