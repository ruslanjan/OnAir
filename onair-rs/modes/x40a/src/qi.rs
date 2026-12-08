// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Qi wireless charging, receiver-to-transmitter packets (port of `core/src/x40/x40_qi.cpp`): the phone modulates the load of
//! the power signal by a few percent at 2 kbit/s in differential bi-phase. A byte is start 0, 8 data bits LSB first, odd
//! parity, stop 1; a packet is a preamble of ones, a header (it gives the length), the message and an XOR checksum. The
//! baseline-profile messages are named; other headers are shown as hex. Receive only.

use crate::common::*;
use onair_core::{Generator, ModeId, Receiver};
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("qi");
pub const RATE: f64 = 64_000.0;

const WORK: f64 = 16_000.0;
const CUT: f64 = 5_000.0;
const BIT: f64 = 500e-6;

fn msg_bytes(h: u32) -> usize {
    (if h < 0x20 {
        1
    } else if h < 0x80 {
        2 + (h - 0x20) / 16
    } else if h < 0xE0 {
        8 + (h - 0x80) / 8
    } else {
        20 + (h - 0xE0) / 4
    }) as usize
}

#[derive(Default)]
pub struct QiDec {
    dec: Decimator,
    sl: AskSlicer,
    n: u64,
    rate: f64,
    est: f64,
    last: f64,
    have: bool,
    half: bool,
    st: u8,
    ones: u32,
    need: usize,
    bits: Vec<u8>,
    bytes: Vec<u8>,
    ok: u64,
    bad: u64,
    last_text: String,
}

impl QiDec {
    fn edge(&mut self, t: f64, out: &mut Sink) {
        if !self.have {
            self.have = true;
            self.last = t;
            return;
        }
        let dt = t - self.last;
        self.last = t;
        let r = dt / self.est;
        if (0.75..=1.4).contains(&r) {
            self.est += 0.05 * (dt - self.est);
            self.half = false;
            self.bit(0, out);
        } else if (0.3..0.75).contains(&r) {
            if self.half {
                self.est += 0.05 * (dt * 2.0 - self.est);
                self.half = false;
                self.bit(1, out);
            } else {
                self.half = true;
            }
        } else {
            self.half = false;
            self.reset_packet();
            self.est = BIT;
            return;
        }
        self.est = self.est.clamp(BIT * 0.88, BIT * 1.12);
    }

    fn reset_packet(&mut self) {
        self.st = 0;
        self.ones = 0;
        self.bits.clear();
        self.bytes.clear();
        self.need = 0;
    }

    fn fail(&mut self, out: &mut Sink) {
        self.bad += 1;
        out.bad();
        self.reset_packet();
    }

    fn bit(&mut self, b: u8, out: &mut Sink) {
        if self.st == 0 {
            if b != 0 {
                self.ones = (self.ones + 1).min(40);
            } else if self.ones >= 4 {
                self.st = 1;
                self.bits.clear();
            } else {
                self.ones = 0;
            }
            return;
        }
        if self.st == 3 {
            if b != 0 {
                self.fail(out);
                return;
            }
            self.st = 1;
            self.bits.clear();
            return;
        }
        self.bits.push(b);
        if self.bits.len() < 10 {
            return;
        }
        let mut v = 0u32;
        let mut par = 0u8;
        for i in 0..8 {
            v |= (self.bits[i] as u32) << i;
            par ^= self.bits[i];
        }
        let (p, stop) = (self.bits[8], self.bits[9]);
        self.bits.clear();
        if (p ^ par) == 0 || stop == 0 {
            self.fail(out);
            return;
        }
        self.bytes.push(v as u8);
        if self.bytes.len() == 1 {
            self.need = 1 + msg_bytes(v) + 1;
        }
        if self.bytes.len() == self.need {
            let x = self.bytes[..self.bytes.len() - 1]
                .iter()
                .fold(0u8, |a, b| a ^ b);
            if Some(&x) == self.bytes.last() {
                self.packet(out);
            } else {
                self.fail(out);
            }
            self.reset_packet();
            return;
        }
        self.st = 3;
    }

    fn packet(&mut self, out: &mut Sink) {
        self.ok += 1;
        let (c, s) = (self.sl.carrier(), self.sl.swing());
        out.good(
            if c > 0.0 && s > 0.0 {
                20.0 * (s / c).max(1e-6).log10()
            } else {
                -99.0
            },
            0.0,
        );
        let h = self.bytes[0];
        let d = &self.bytes[1..self.bytes.len() - 1];
        let hex = || {
            d.iter()
                .map(|b| format!("{b:02X}"))
                .collect::<Vec<_>>()
                .join(" ")
        };
        let d0 = d.first().copied().unwrap_or(0);
        let (id, text) = match h {
            0x01 => (
                "Signal strength".to_string(),
                format!("signal strength {d0} of 255: how well the coils are coupled"),
            ),
            0x02 => {
                const E: [&str; 9] = [
                    "unknown",
                    "charge complete",
                    "internal fault",
                    "over temperature",
                    "over voltage",
                    "over current",
                    "battery failure",
                    "reconfigure",
                    "no response",
                ];
                (
                    "End power transfer".into(),
                    format!(
                        "the phone asks to stop: {} (code {d0})",
                        E.get(d0 as usize).copied().unwrap_or("reserved")
                    ),
                )
            }
            0x03 => (
                "Control error".into(),
                format!(
                    "control error {} (negative: less power, positive: more)",
                    d0 as i8
                ),
            ),
            0x04 => (
                "Received power".into(),
                format!("received power value {d0} (the phone's measure of what it receives)"),
            ),
            0x05 => (
                "Charge status".into(),
                if d0 <= 100 {
                    format!("battery charge {d0} %")
                } else {
                    format!("charge status {d0} (not a percentage)")
                },
            ),
            0x06 => (
                "Power control hold-off".into(),
                format!("the phone asks the charger to wait {d0} ms before changing power"),
            ),
            0x51 => (
                "Configuration".into(),
                format!(
                    "configuration: {} (power class {}, maximum power value {})",
                    hex(),
                    d0 >> 6,
                    d0 & 0x3F
                ),
            ),
            0x71 => (
                "Identification".into(),
                if d.len() >= 7 {
                    format!(
                        "Qi version {}.{}, manufacturer code {:04X}, device ID {:02X}{:02X}{:02X}{:02X}{}",
                        d[0] >> 4,
                        d[0] & 0xF,
                        (d[1] as u32) << 8 | d[2] as u32,
                        d[3] & 0x7F,
                        d[4],
                        d[5],
                        d[6],
                        if d[3] & 0x80 != 0 {
                            " (extended identification follows)"
                        } else {
                            ""
                        }
                    )
                } else {
                    hex()
                },
            ),
            _ => (
                format!("Header {h:02X}"),
                format!("{} message bytes: {}", d.len(), hex()),
            ),
        };
        self.last_text = id.clone();
        out.row("Packet", id, text, to_db(c * c));
    }
}

impl Decoder for QiDec {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK).floor() as usize).max(1);
        if !self.dec.configure(fs, d, CUT) {
            return false;
        }
        self.rate = self.dec.out_rate();
        self.sl.configure(self.rate, 0.15, 0.22, 5.0);
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.sl.reset();
        self.n = 0;
        self.est = BIT;
        self.last = 0.0;
        self.have = false;
        self.half = false;
        self.reset_packet();
        self.ok = 0;
        self.bad = 0;
        self.last_text.clear();
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            let Some(a) = self.dec.push(s) else { continue };
            self.n += 1;
            if let Some((t, _)) = self.sl.push(a.norm()) {
                self.edge(t, out);
            }
            // the stop bit of the last byte ends in a half interval followed by silence
            if self.half && self.n as f64 / self.rate - self.last > 0.8 * self.est {
                self.half = false;
                self.bit(1, out);
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        if !self.sl.seen() {
            t.headline = "waiting for data".into();
            return;
        }
        t.headline = if self.ok > 0 {
            format!("{} packets, last: {}", self.ok, self.last_text)
        } else {
            "power signal found, no packet yet".into()
        };
        let (c, s) = (self.sl.carrier(), self.sl.swing());
        t.fact(
            "power signal level",
            format!("{:.1} dB (relative)", to_db(c * c)),
        );
        t.fact(
            "load modulation",
            if c > 0.0 && s > 0.0 {
                format!("{:.1} % of the amplitude", 100.0 * s / c)
            } else {
                "none seen".into()
            },
        );
        t.fact(
            "packets",
            format!("{} good, {} failed parity or checksum", self.ok, self.bad),
        );
        t.fact("bit rate", format!("{:.0} bit/s", 1.0 / self.est));
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(ID, Kind::Decoder, RATE, Box::<QiDec>::default()))
}

/// Header and message bytes -> bits of a packet (preamble ones, then per byte start 0, 8 bits LSB first, odd parity, stop 1; XOR checksum).
pub fn qi_packet(hm: &[u8], preamble: usize) -> Vec<u8> {
    let mut b = vec![1u8; preamble];
    let mut x = 0u8;
    let byte = |b: &mut Vec<u8>, v: u8| {
        b.push(0);
        let mut par = 0;
        for i in 0..8 {
            let bit = (v >> i) & 1;
            b.push(bit);
            par ^= bit;
        }
        b.push(par ^ 1);
        b.push(1);
    };
    for &v in hm {
        byte(&mut b, v);
        x ^= v;
    }
    byte(&mut b, x);
    b
}

#[derive(Clone, Copy)]
pub struct QiSig {
    pub depth: f64,
    pub clock_ppm: f64,
    pub wander_hz: f64,
    pub wander_depth: f64,
    pub gap_sec: f64,
}

impl Default for QiSig {
    fn default() -> Self {
        QiSig {
            depth: 0.05,
            clock_ppm: 0.0,
            wander_hz: 0.0,
            wander_depth: 0.0,
            gap_sec: 0.03,
        }
    }
}

/// Packets back to back in a power signal of amplitude 1, differential bi-phase, one-pole 12 kHz edges.
pub fn qi_signal(q: QiSig, pk: &[Vec<u8>], fs: f64) -> Vec<C32> {
    let (lead, tail) = (0.05, 0.6);
    let bit = BIT * (1.0 + q.clock_ppm * 1e-6);
    let mut half = Vec::new();
    let mut lvl = 0u8;
    for p in pk {
        for &b in p {
            lvl ^= 1;
            half.push(lvl);
            if b != 0 {
                lvl ^= 1;
            }
            half.push(lvl);
        }
        for _ in 0..(q.gap_sec / bit * 2.0) as usize {
            half.push(lvl);
        }
    }
    let total = lead + half.len() as f64 * bit / 2.0 + tail;
    let a = (1.0 - (-2.0 * PI * 12000.0 / fs).exp()) as f32;
    let mut y = 0f32;
    (0..(total * fs) as usize)
        .map(|i| {
            let t = i as f64 / fs - lead;
            let mut l = 0u8;
            if t >= 0.0 {
                l = half.get((t / (bit / 2.0)) as usize).copied().unwrap_or(0);
            }
            y += a * (l as f32 - y);
            let w = q.wander_depth * (2.0 * PI * q.wander_hz * i as f64 / fs).sin();
            C32::new(((1.0 - q.depth * y as f64) * (1.0 + w)) as f32, 0.0)
        })
        .collect()
}

pub fn packets() -> Vec<Vec<u8>> {
    vec![
        qi_packet(&[0x01, 0xA0], 12),
        qi_packet(&[0x02, 0x01], 12),
        qi_packet(&[0x03, 0xF6], 12),
        qi_packet(&[0x04, 0x50], 12),
        qi_packet(&[0x05, 0x64], 12),
        qi_packet(&[0x06, 0x0A], 12),
        qi_packet(&[0x51, 0x0C, 0x00, 0x00, 0x00, 0x00], 12),
        qi_packet(&[0x71, 0x11, 0x00, 0x1D, 0x12, 0x34, 0x56, 0x78], 12),
        qi_packet(&[0x04, 0x12], 8),
    ]
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(LoopGen::new(
        ID,
        qi_signal(QiSig::default(), &packets(), RATE),
        0.0005,
        5,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    fn find(o: &onair_core::RxOutput, id: &str, frag: &str) -> bool {
        o.decodes
            .iter()
            .any(|d| d.summary.starts_with(&format!("Packet {id}:")) && d.summary.contains(frag))
    }
    fn mix(x: &mut [C32], hz: f64) {
        let mut ph = 0.6f64;
        for v in x.iter_mut() {
            ph += 2.0 * PI * hz / RATE;
            *v *= C32::new(ph.cos() as f32, ph.sin() as f32);
        }
    }
    /// noise sigma per real/imag part for a carrier-to-noise ratio in 10 kHz
    fn sigma(cnr: f64) -> f64 {
        (10f64.powf(-cnr / 10.0) * RATE / 10e3 / 2.0).sqrt()
    }

    #[test]
    fn all_messages() {
        let o = run(
            receiver().as_mut(),
            &qi_signal(QiSig::default(), &packets(), RATE),
            4096,
        );
        assert_eq!(o.decodes.len(), 9, "{:?}", o.decodes);
        assert!(find(&o, "Signal strength", "160"));
        assert!(find(&o, "End power transfer", "charge complete"));
        assert!(find(&o, "Control error", "-10"));
        assert!(find(&o, "Received power", "80"));
        assert!(find(&o, "Charge status", "100 %"));
        assert!(find(&o, "Power control hold-off", "10 ms"));
        assert!(find(
            &o,
            "Configuration",
            "power class 0, maximum power value 12"
        ));
        assert!(find(&o, "Identification", "version 1.1"));
        assert!(find(&o, "Identification", "manufacturer code 001D"));
        assert!(find(&o, "Identification", "12345678"));
    }

    #[test]
    fn impairments() {
        let n = |q: QiSig, x: Option<Vec<C32>>| {
            let x = x.unwrap_or_else(|| qi_signal(q, &packets(), RATE));
            run(receiver().as_mut(), &x, 4096).decodes.len()
        };
        let d = QiSig::default();
        for ppm in [40000.0, -40000.0] {
            assert_eq!(
                n(
                    QiSig {
                        clock_ppm: ppm,
                        ..d
                    },
                    None
                ),
                9,
                "clock {ppm}"
            );
        }
        for depth in [0.10, 0.03] {
            assert_eq!(n(QiSig { depth, ..d }, None), 9, "depth {depth}");
        }
        for off in [3000.0, -3000.0] {
            let mut x = qi_signal(d, &packets(), RATE);
            mix(&mut x, off);
            assert_eq!(n(d, Some(x)), 9, "offset {off}");
        }
        assert_eq!(
            n(
                QiSig {
                    wander_hz: 0.5,
                    wander_depth: 0.04,
                    ..d
                },
                None
            ),
            9,
            "wander"
        );
        // a wrong checksum and a wrong parity: nothing
        let mut p = qi_packet(&[0x04, 0x30], 12);
        let k = p.len() - 3;
        p[k] ^= 1;
        let mut p2 = qi_packet(&[0x04, 0x31], 12);
        p2[12 + 9] ^= 1;
        assert_eq!(n(d, Some(qi_signal(d, &[p, p2], RATE))), 0);
    }

    #[test]
    fn noise_blocks_robust() {
        // 55 dB carrier to noise in 10 kHz (the load modulation is 5 %, so about 29 dB for the modulation): all 9, no extra
        for s in 1..=3 {
            let mut x = qi_signal(QiSig::default(), &packets(), RATE);
            add_noise(&mut x, sigma(55.0), s);
            mix(&mut x, 1000.0);
            assert_eq!(
                run(receiver().as_mut(), &x, 4096).decodes.len(),
                9,
                "seed {s}"
            );
        }
        let x = qi_signal(QiSig::default(), &packets(), RATE);
        let want = events_of(&run(receiver().as_mut(), &x, 4096));
        for b in [1, 37] {
            assert_eq!(
                events_of(&run(receiver().as_mut(), &x, b)),
                want,
                "block {b}"
            );
        }
        for k in 0..4 {
            let mut x = vec![C32::new((k % 2) as f32, 0.0); (RATE * 60.0) as usize];
            add_noise(&mut x, sigma(45.0), 200 + k);
            assert!(
                run(receiver().as_mut(), &x, 4096).decodes.is_empty(),
                "false packets, run {k}"
            );
        }
        robustness(receiver(), RATE);
    }

    fn events_of(o: &onair_core::RxOutput) -> Vec<String> {
        o.decodes.iter().map(|d| d.summary.clone()).collect()
    }
}
