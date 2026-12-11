// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! PSK31 protocol pieces (port of core/src/psk/psk_varicode.cpp): the varicode (G3PLX), the QPSK convolutional code
//! (K = 5, polynomials 0x17 and 0x19), its soft Viterbi decoder and the QPSK phase mapping. Sources (read and
//! re-implemented by the C++, credited there): P. Martinez G3PLX, "PSK31: A New Radio-Teletype Mode", RadCom 1998;
//! fldigi (W1HKJ et al., GPL-3) src/psk/pskvaricode.cxx (the table), src/psk/psk.cxx (the QPSK mapping).

const VARICODE: [&str; 128] = [
    "1010101011",
    "1011011011",
    "1011101101",
    "1101110111",
    "1011101011",
    "1101011111",
    "1011101111",
    "1011111101",
    "1011111111",
    "11101111",
    "11101",
    "1101101111",
    "1011011101",
    "11111",
    "1101110101",
    "1110101011",
    "1011110111",
    "1011110101",
    "1110101101",
    "1110101111",
    "1101011011",
    "1101101011",
    "1101101101",
    "1101010111",
    "1101111011",
    "1101111101",
    "1110110111",
    "1101010101",
    "1101011101",
    "1110111011",
    "1011111011",
    "1101111111",
    "1",
    "111111111",
    "101011111",
    "111110101",
    "111011011",
    "1011010101",
    "1010111011",
    "101111111",
    "11111011",
    "11110111",
    "101101111",
    "111011111",
    "1110101",
    "110101",
    "1010111",
    "110101111",
    "10110111",
    "10111101",
    "11101101",
    "11111111",
    "101110111",
    "101011011",
    "101101011",
    "110101101",
    "110101011",
    "110110111",
    "11110101",
    "110111101",
    "111101101",
    "1010101",
    "111010111",
    "1010101111",
    "1010111101",
    "1111101",
    "11101011",
    "10101101",
    "10110101",
    "1110111",
    "11011011",
    "11111101",
    "101010101",
    "1111111",
    "111111101",
    "101111101",
    "11010111",
    "10111011",
    "11011101",
    "10101011",
    "11010101",
    "111011101",
    "10101111",
    "1101111",
    "1101101",
    "101010111",
    "110110101",
    "101011101",
    "101110101",
    "101111011",
    "1010101101",
    "111110111",
    "111101111",
    "111111011",
    "1010111111",
    "101101101",
    "1011011111",
    "1011",
    "1011111",
    "101111",
    "101101",
    "11",
    "111101",
    "1011011",
    "101011",
    "1101",
    "111101011",
    "10111111",
    "11011",
    "111011",
    "1111",
    "111",
    "111111",
    "110111111",
    "10101",
    "10111",
    "101",
    "110111",
    "1111011",
    "1101011",
    "11011111",
    "1011101",
    "111010101",
    "1010110111",
    "110111011",
    "1010110101",
    "1011010111",
    "1110110101",
];

/// The varicode of an ASCII character (empty above 127).
pub fn varicode(c: u8) -> &'static str {
    VARICODE.get(c as usize).copied().unwrap_or("")
}

/// Text -> the bits sent: each character's code and two zeros (characters above 127 are skipped).
pub fn varicode_bits(text: &str) -> Vec<u8> {
    let mut b = Vec::new();
    for ch in text.bytes().filter(|&c| c < 128) {
        b.extend(varicode(ch).bytes().map(|c| (c == b'1') as u8));
        b.extend([0, 0]);
    }
    b
}

fn lookup(code: u32, len: u32) -> Option<u8> {
    VARICODE
        .iter()
        .position(|c| {
            c.len() as u32 == len
                && c.bytes().fold(0u32, |v, b| (v << 1) | (b == b'1') as u32) == code
        })
        .map(|i| i as u8)
}

/// What a bit completed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sym {
    None,
    Char(u8),
    Bad,
}

/// Bit by bit: a character comes out after the two zeros that end it.
#[derive(Debug, Clone, Default)]
pub struct VaricodeRx {
    sh: u32,
    n: u32,
}

impl VaricodeRx {
    pub fn reset(&mut self) {
        *self = VaricodeRx::default();
    }
    pub fn bit(&mut self, b: u8) -> Sym {
        self.sh = (self.sh << 1) | (b & 1) as u32;
        self.n = (self.n + 1).min(24);
        if self.sh & 3 != 0 {
            return Sym::None;
        }
        let code = self.sh >> 2;
        let len = self.n.saturating_sub(2);
        self.sh = 0;
        self.n = 0;
        if code == 0 || len == 0 {
            return Sym::None;
        }
        if len > 12 {
            return Sym::Bad;
        }
        // leading zeros of the shift register are idle bits before the code
        let l = 32 - code.leading_zeros();
        match lookup(code, l) {
            Some(c) => Sym::Char(c),
            None => Sym::Bad,
        }
    }
}

fn parity(v: u32) -> u32 {
    v.count_ones() & 1
}

/// QPSK encoder: one bit in, a 2-bit symbol out (bit 0 = parity(reg & 0x17), bit 1 = parity(reg & 0x19)).
#[derive(Debug, Clone, Default)]
pub struct ConvEncoder {
    sh: u32,
}

impl ConvEncoder {
    pub fn encode(&mut self, bit: u8) -> u32 {
        self.sh = ((self.sh << 1) | (bit & 1) as u32) & 0x1F;
        parity(self.sh & 0x17) | (parity(self.sh & 0x19) << 1)
    }
}

pub const VIT_DEPTH: usize = 40;

/// Soft decision Viterbi decoder for that code: each symbol's two soft values (> 0 means 1), a bit out after 40 symbols.
#[derive(Debug, Clone)]
pub struct Viterbi {
    metric: [f32; 16],
    hist: [u16; VIT_DEPTH],
    pos: usize,
    filled: usize,
    fit: f32,
}

impl Default for Viterbi {
    fn default() -> Self {
        Viterbi {
            metric: [0.0; 16],
            hist: [0; VIT_DEPTH],
            pos: 0,
            filled: 0,
            fit: 0.0,
        }
    }
}

impl Viterbi {
    pub fn reset(&mut self) {
        *self = Viterbi::default();
    }
    /// The two soft values of a symbol (> 0 means 1), for a mapping where the bits can be told apart.
    pub fn decode(&mut self, s0: f32, s1: f32) -> Option<u8> {
        self.decode_sym([-s0 - s1, s0 - s1, s1 - s0, s0 + s1])
    }
    /// How well the best path fitted the last symbol: its `m`, at most the largest of the four.
    pub fn fit(&self) -> f32 {
        self.fit
    }
    /// One symbol: how much the received symbol looks like each of the four (bit 0 and bit 1 of the index are the
    /// two coded bits). A bit comes out after 40 symbols.
    pub fn decode_sym(&mut self, m: [f32; 4]) -> Option<u8> {
        let m = m.map(|v| if v.is_finite() { v } else { 0.0 });
        let mut nm = [0f32; 16];
        let mut dec = 0u16;
        for ns in 0..16usize {
            let b = ns & 1;
            let mut best = f32::NEG_INFINITY;
            let mut bx = 0;
            for x in 0..2usize {
                let ps = (ns >> 1) | (x << 3);
                let reg = (((ps << 1) | b) & 0x1F) as u32;
                let e0 = parity(reg & 0x17);
                let e1 = parity(reg & 0x19);
                let v = self.metric[ps] + m[(e0 | (e1 << 1)) as usize];
                if v > best {
                    best = v;
                    bx = x;
                }
            }
            nm[ns] = best;
            if bx == 1 {
                dec |= 1 << ns;
            }
        }
        let (mut top, mut bs) = (f32::NEG_INFINITY, 0usize);
        for s in 0..16 {
            if nm[s] > top {
                top = nm[s];
                bs = s;
            }
        }
        for s in 0..16 {
            self.metric[s] = nm[s] - top;
        }
        self.fit = top;
        self.hist[self.pos] = dec;
        self.pos = (self.pos + 1) % VIT_DEPTH;
        if self.filled < VIT_DEPTH {
            self.filled += 1;
            if self.filled < VIT_DEPTH {
                return None;
            }
        }
        let mut s = bs;
        let mut out = 0;
        for k in 1..=VIT_DEPTH {
            let d = self.hist[(self.pos + 2 * VIT_DEPTH - k) % VIT_DEPTH];
            out = (s & 1) as u8;
            s = (s >> 1) | ((((d >> s) & 1) as usize) << 3);
        }
        Some(out)
    }
}

/// QPSK phase change (quarter turns counter-clockwise, on the upper sideband) of a symbol, and back: 0 -> half a
/// turn, 1 -> three quarters, 2 -> none, 3 -> one quarter. This is what fldigi sends on the upper sideband (its
/// table read with the sign of its mixer) and what the QPSK31 / 63 / 125 samples of the Signal Identification Wiki
/// hold. Until December 2026 quarter and three quarters were swapped here, in the generator too, so the receiver
/// agreed with itself and printed nothing right from a real upper sideband signal.
pub fn qpsk_turns(sym: u32) -> u32 {
    (sym + 2) & 3
}
pub fn qpsk_symbol(turns: u32) -> u32 {
    (turns + 2) & 3
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn varicode_round_trip() {
        let mut rx = VaricodeRx::default();
        let mut s = String::new();
        let mut bits = vec![0u8; 6];
        bits.extend(varicode_bits("CQ de LY2ABC 599\n"));
        for b in bits {
            if let Sym::Char(c) = rx.bit(b) {
                s.push(c as char);
            }
        }
        assert_eq!(s, "CQ de LY2ABC 599\n");
    }

    /// The sideband sense of QPSK, as the recordings of real programs have it (docs/PSK_SENSITIVITY.md): the
    /// generator and the receiver agree with each other either way, so only this holds it.
    #[test]
    fn qpsk_sense_is_the_upper_sideband_one() {
        assert_eq!([0, 1, 2, 3].map(qpsk_turns), [2, 3, 0, 1]);
        for s in 0..4 {
            assert_eq!(qpsk_symbol(qpsk_turns(s)), s);
        }
    }

    #[test]
    fn viterbi_round_trip() {
        let mut enc = ConvEncoder::default();
        let mut vit = Viterbi::default();
        let bits: Vec<u8> = (0..200).map(|i| ((i * 7 + i / 3) % 3 == 0) as u8).collect();
        let mut out = Vec::new();
        for &b in bits.iter().chain([0u8; 45].iter()) {
            let s = enc.encode(b);
            let s0 = if s & 1 == 1 { 1.0 } else { -1.0 };
            let s1 = if s & 2 == 2 { 1.0 } else { -1.0 };
            if let Some(o) = vit.decode(s0, s1) {
                out.push(o);
            }
        }
        // the decoder's output lags the input by the traceback depth less one
        assert_eq!(&out[..200 - VIT_DEPTH], &bits[..200 - VIT_DEPTH]);
    }
}
