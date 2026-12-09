// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Dec for Ermes {
    fn feed(&mut self, x: &[Complex32], s: &mut Sink) {
        let scale = (RATE / (2.0 * PI)) as f32;
        for &v in x {
            let v = self.lp.process_sample(v);
            let mut f = (v * self.prev.conj()).arg() * scale;
            if !f.is_finite() {
                f = 0.0;
            }
            self.prev = v;
            let k = (self.n % SPS as u64) as usize;
            self.integ += f - self.buf[k];
            self.buf[k] = f;
            self.n += 1;
            for i in (1..5).rev() {
                self.hist[i] = self.hist[i - 1];
            }
            self.hist[0] = self.integ / SPS as f32;
            if self.act.is_some() {
                self.wait -= 1;
                if self.wait <= 0 {
                    self.wait = SPS as i32;
                    self.tracked(s);
                }
            } else {
                let h = self.hist[2];
                self.symbol((self.n % SPS as u64) as usize, h, s);
            }
        }
    }
    fn reset(&mut self) {
        let keep = (
            self.batches,
            self.addresses,
            self.messages,
            self.repaired,
            self.syncs,
            std::mem::take(&mut self.net),
        );
        *self = Ermes::new();
        (
            self.batches,
            self.addresses,
            self.messages,
            self.repaired,
            self.syncs,
            self.net,
        ) = keep;
    }
    fn fill(&self, t: &mut Facts) {
        t.headline = if self.batches > 0 {
            format!(
                "{} batches, {} addresses, {} messages",
                self.batches, self.addresses, self.messages
            )
        } else {
            "listening for ERMES batches".into()
        };
        t.fact(
            "network",
            if self.net.is_empty() {
                "-".to_owned()
            } else {
                self.net.clone()
            },
        );
        t.fact("codewords repaired", self.repaired.to_string());
        t.fact(
            "channels",
            "169.425 to 169.800 MHz, 25 kHz steps; tune one channel",
        );
    }
}

/// The codewords of one batch.
pub fn ermes_batch(s: &ErmesSystem, addrs: &[u32], msgs: &[ErmesMsg]) -> Vec<u32> {
    let mut w = vec![PREAMBLE, SYNC];
    let si0 = (s.country << 11) | (s.oper << 8) | (s.area << 2) | (s.eti << 1) | s.bai;
    let si1 = (s.fsi << 13) | (s.cycle << 7) | (s.subseq << 4) | s.batch;
    let ssi = (s.ssit << 14) | s.ssif;
    w.extend([ermes_encode(si0), ermes_encode(si1), ermes_encode(ssi)]);
    w.extend(addrs.iter().map(|&a| ermes_encode(a)));
    let j = 9 - (4 + addrs.len()) % 9;
    w.extend(std::iter::repeat_n(APT, j));
    let mut m = vec![DELIM];
    for g in msgs {
        m.push(ermes_encode(g.addr >> 4));
        m.push(ermes_encode(
            ((g.addr & 0xF) << 14) | (1 << 9) | (g.cat << 3),
        ));
        m.extend(g.data.iter().map(|&d| ermes_encode(d)));
        m.push(DELIM);
    }
    let total = if s.batch == 15 { 190 } else { 154 };
    while w.len() + m.len() < total {
        m.push(DELIM);
    }
    while w.len() + m.len() > total {
        m.pop();
    }
    for b in m.chunks_exact(9) {
        let mut tx = [0u32; 9];
        let mut k = 0;
        for col in 0..30 {
            for row in b {
                if (row >> (29 - col)) & 1 != 0 {
                    tx[k / 30] |= 1 << (29 - k % 30);
                }
                k += 1;
            }
        }
        w.extend(tx);
    }
    w
}

/// 7 bit text in 18 bit words, padded with EOM.
pub fn ermes_alpha(t: &str) -> Vec<u32> {
    let mut b = Vec::new();
    let put = |v: u8, b: &mut Vec<u8>| {
        for i in (0..7).rev() {
            b.push((v >> i) & 1);
        }
    };
    for c in t.bytes() {
        put(c, &mut b);
    }
    while b.len() % 18 != 0 {
        put(0x11, &mut b);
    }
    b.chunks_exact(18)
        .map(|c| c.iter().fold(0u32, |v, &x| (v << 1) | x as u32))
        .collect()
}

/// Numeric digits in 18 bit words.
pub fn ermes_digits(t: &str) -> Vec<u32> {
    let mut b = Vec::new();
    for c in t.bytes() {
        let v = c.wrapping_sub(b'0');
        for i in (0..4).rev() {
            b.push((v >> i) & 1);
        }
    }
    while b.len() % 18 != 0 {
        let n = b.len() % 4;
        b.push(if n == 1 || n == 0 { 1 } else { 0 });
    }
    b.chunks_exact(18)
        .map(|c| c.iter().fold(0u32, |v, &x| (v << 1) | x as u32))
        .collect()
}

/// Appends codewords as 4-level FM (a 3 kHz one-pole shaping filter).
pub fn ermes_fm(x: &mut Vec<Complex32>, w: &[u32], fs: f64, phase: &mut f64, ppm: f64) {
    let sps = fs / BAUD * (1.0 + ppm * 1e-6);
    let (mut acc, mut wi, mut bi) = (0.0, 0usize, 28i32);
    let mut lp = 0.0f32;
    let a = (1.0 - (-2.0 * PI * 3000.0 / fs).exp()) as f32;
    while wi < w.len() {
        let cur = ((w[wi] >> bi) & 3) as usize;
        lp += a * (LEVEL[cur] - lp);
        *phase += 2.0 * PI * lp as f64 / fs;
        x.push(Complex32::new(phase.cos() as f32, phase.sin() as f32));
        acc += 1.0;
        if acc >= sps {
            acc -= sps;
            bi -= 2;
            if bi < 0 {
                bi = 28;
                wi += 1;
            }
        }
    }
}

/// The test scene: one batch with three addresses and two messages.
pub fn test_system() -> ErmesSystem {
    ErmesSystem {
        country: 40,
        oper: 2,
        area: 5,
        cycle: 12,
        subseq: 3,
        batch: 4,
        ssit: 0,
        ssif: (3 << 11) | (18 << 6) | (21 << 1),
        ..ErmesSystem::default()
    }
}

pub fn test_scene(fs: f64, ppm: f64) -> Vec<Complex32> {
    let msgs = [
        ErmesMsg {
            addr: 0x2ABCD5,
            cat: 2,
            data: ermes_alpha("HELLO WORLD"),
        },
        ErmesMsg {
            addr: 0x123454,
            cat: 1,
            data: ermes_digits("1234567890"),
        },
    ];
    let mut x = vec![Complex32::default(); (fs * 0.05) as usize];
    let mut p = 0.0;
    ermes_fm(
        &mut x,
        &ermes_batch(&test_system(), &[1000, 200, 30], &msgs),
        fs,
        &mut p,
        ppm,
    );
    x.resize(x.len() + (fs * 0.1) as usize, Complex32::default());
    x
}
