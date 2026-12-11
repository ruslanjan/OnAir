// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Iterative decoding of a signalling block that the plain decoder lost. The differential modulation is a code of its
//! own (each symbol's phase is the sum of all steps before it), so the convolutional code and the modulation are two
//! codes in series with the block interleaver between them. The two decoders are run in turn, each telling the other
//! what it found out about the coded bits: the channel decoder (`siso23`, a BCJR pass over the 16 states of the mother
//! code) gives soft values of the coded bits to the symbol detector (`coherent`), which then reads the phases with
//! that knowledge and gives better soft bits back. A few rounds win about 2 dB over one pass.

use super::coherent::{Coherent, NONE, SlotSyms, max_star};
use super::demod::GUARD;
use super::phy::{ChanSpec, SLOT_BITS, crc16, descramble};

/// The four mother code bits (bit 3 first) of input `u` in state `s`.
fn outputs(u: usize, s: usize) -> usize {
    let d = |k: usize| (s >> k) & 1;
    let o = [
        u ^ d(0) ^ d(3),
        u ^ d(1) ^ d(2) ^ d(3),
        u ^ d(0) ^ d(1) ^ d(3),
        u ^ d(0) ^ d(2) ^ d(3),
    ];
    (o[0] << 3) | (o[1] << 2) | (o[2] << 1) | o[3]
}

fn punct23(j: usize) -> usize {
    const P: [usize; 3] = [1, 2, 5];
    8 * (j / 3) + P[j % 3] - 1
}

/// Soft-in soft-out decoder of the rate 2/3 code (it ends in state 0): the decided type 2 bits and, for every coded
/// bit, what the code says about it without the bit's own input value.
pub(super) fn siso23(llr3: &[f32]) -> (Vec<u8>, Vec<f32>) {
    let n3 = llr3.len();
    let n = n3 * 2 / 3;
    let mut m = vec![0f32; n * 4];
    for (j, &l) in llr3.iter().enumerate() {
        let q = punct23(j);
        if q < m.len() {
            m[q] = if l.is_finite() {
                l.clamp(-50.0, 50.0)
            } else {
                0.0
            };
        }
    }
    // the metric of each of the 16 output patterns at each step
    let mut bm = vec![[0f32; 16]; n];
    for i in 0..n {
        for (o, v) in bm[i].iter_mut().enumerate() {
            let mut a = 0.0;
            for k in 0..4 {
                let l = 0.5 * m[4 * i + k];
                a += if (o >> (3 - k)) & 1 != 0 { l } else { -l };
            }
            *v = a;
        }
    }
    let mut out = [[0usize; 2]; 16];
    for (s, row) in out.iter_mut().enumerate() {
        for (u, v) in row.iter_mut().enumerate() {
            *v = outputs(u, s);
        }
    }
    let mut alpha = vec![[NONE; 16]; n + 1];
    let mut beta = vec![[NONE; 16]; n + 1];
    alpha[0][0] = 0.0;
    beta[n][0] = 0.0;
    for i in 0..n {
        let mut cur = [NONE; 16];
        for s in 0..16 {
            if alpha[i][s] <= NONE {
                continue;
            }
            for u in 0..2 {
                let ns = ((s << 1) | u) & 15;
                cur[ns] = max_star(cur[ns], alpha[i][s] + bm[i][out[s][u]]);
            }
        }
        alpha[i + 1] = cur;
    }
    for i in (0..n).rev() {
        let mut cur = [NONE; 16];
        for (s, c) in cur.iter_mut().enumerate() {
            for u in 0..2 {
                let ns = ((s << 1) | u) & 15;
                if beta[i + 1][ns] > NONE {
                    *c = max_star(*c, beta[i + 1][ns] + bm[i][out[s][u]]);
                }
            }
        }
        beta[i] = cur;
    }
    // the input bit of every step, and the coded bits that are sent (of every 8 mother code bits the first, the
    // second and the fifth)
    let mut t2 = vec![0u8; n];
    let mut ext = vec![0f32; n3];
    for i in 0..n {
        let sent: &[usize] = if i % 2 == 0 { &[0, 1] } else { &[0] };
        let mut bit = [[NONE; 2]; 2];
        let mut inp = [NONE; 2];
        for s in 0..16 {
            if alpha[i][s] <= NONE {
                continue;
            }
            for u in 0..2 {
                let ns = ((s << 1) | u) & 15;
                if beta[i + 1][ns] <= NONE {
                    continue;
                }
                let o = out[s][u];
                let v = alpha[i][s] + bm[i][o] + beta[i + 1][ns];
                inp[u] = max_star(inp[u], v);
                for (b, &k) in bit.iter_mut().zip(sent) {
                    let c = (o >> (3 - k)) & 1;
                    b[c] = max_star(b[c], v);
                }
            }
        }
        t2[i] = u8::from(inp[1] > inp[0]);
        for (b, &k) in bit.iter().zip(sent) {
            let j = 3 * (i / 2) + i % 2 * 2 + k;
            if j < n3 {
                ext[j] = (b[1] - b[0] - m[4 * i + k]).clamp(-50.0, 50.0);
            }
        }
    }
    (t2, ext)
}

/// The type 1 bits of the block whose coded bits are the `pieces` (first bit, length) of the slot, when a round of the
/// iteration ends with a good CRC.
pub(super) fn decode(
    coh: &mut Coherent,
    syms: &SlotSyms,
    pieces: &[(usize, usize)],
    c: ChanSpec,
    scr: u32,
    rounds: usize,
) -> Option<Vec<u8>> {
    let first = (1 + GUARD) as usize;
    let mut prior = [0f32; SLOT_BITS];
    let mut soft = [0f32; SLOT_BITS];
    let mut a: Vec<f32> = Vec::with_capacity(c.k);
    let mut last: Vec<u8> = Vec::new();
    for round in 0..rounds {
        coh.soft_bits(syms, (round > 0).then_some(&prior[..]), first, &mut soft);
        a.clear();
        for &(at, len) in pieces {
            a.extend_from_slice(&soft[at..at + len]);
        }
        if a.len() != c.k {
            return None;
        }
        descramble(&mut a, scr);
        // deinterleave
        let b: Vec<f32> = (1..=c.k).map(|i| a[(c.a * i) % c.k]).collect();
        let (t2, ext) = siso23(&b);
        if t2.len() < c.type1 + 20 {
            return None;
        }
        let got = t2[c.type1..c.type1 + 16]
            .iter()
            .fold(0u16, |a, &b| (a << 1) | u16::from(b));
        if crc16(&t2[..c.type1]) == got {
            return Some(t2[..c.type1].to_vec());
        }
        // the same wrong bits as a round ago: more rounds give them again
        if t2 == last {
            return None;
        }
        last = t2;
        // back through the interleaver and the scrambler
        for i in 1..=c.k {
            a[(c.a * i) % c.k] = ext[i - 1];
        }
        descramble(&mut a, scr);
        let mut k = 0;
        for &(at, len) in pieces {
            prior[at..at + len].copy_from_slice(&a[k..k + len]);
            k += len;
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::Rng;
    use crate::tetra::phy::{
        NB_BKN1, NB_BKN2, SCH_F, decode_channel, dibit_phase, encode_channel, normal_burst,
        rcpc_encode23, scrambler_init, viterbi23,
    };
    use rusty_air_sdr_core::Complex32;

    #[test]
    fn siso_decodes_like_viterbi() {
        let mut rng = Rng::new(4);
        let mut t2: Vec<u8> = (0..284).map(|_| rng.bit()).collect();
        t2.extend_from_slice(&[0, 0, 0, 0]);
        let t3 = rcpc_encode23(&t2);
        let llr: Vec<f32> = t3
            .iter()
            .map(|&b| (if b != 0 { 2.0 } else { -2.0 }) + 0.8 * rng.gauss())
            .collect();
        let (bits, ext) = siso23(&llr);
        assert_eq!(bits, t2);
        assert_eq!(bits, viterbi23(&llr));
        // the code agrees with nearly every coded bit, also those that came in wrong
        let agree = ext
            .iter()
            .zip(&t3)
            .filter(|&(e, &b)| (*e > 0.0) == (b != 0))
            .count();
        assert!(agree * 100 >= ext.len() * 99, "{agree} of {}", ext.len());
    }

    /// One slot with a signalling block at symbol rate, the phase reference perfect, noise of the given power.
    fn slot(rng: &mut Rng, noise: f32, scr: u32) -> (Vec<u8>, SlotSyms) {
        let t1: Vec<u8> = (0..268).map(|_| rng.bit()).collect();
        let c = encode_channel(&t1, SCH_F, scr);
        let bb: Vec<u8> = (0..30).map(|_| rng.bit()).collect();
        let bits = normal_burst(&c[..216], &bb, &c[216..], false);
        let (mut ph, mut z) = (0i32, Vec::new());
        for i in 0..SLOT_BITS / 2 + 2 * GUARD as usize + 1 {
            let k = i as i64 - GUARD;
            ph += if (1..=255).contains(&k) {
                dibit_phase(bits[2 * k as usize - 2], bits[2 * k as usize - 1])
            } else {
                dibit_phase(rng.bit(), rng.bit())
            };
            let a = ph as f32 * std::f32::consts::PI / 4.0;
            let s = (noise / 2.0).sqrt();
            z.push(
                Complex32::new(a.cos() + s * rng.gauss(), a.sin() + s * rng.gauss())
                    * (2.0 / noise),
            );
        }
        let known = vec![-1i8; z.len()];
        (t1, SlotSyms { z, known, snr: 0.0 })
    }

    /// At 2.5 dB in 25 kHz (3.9 dB per symbol) one pass loses nearly every block and the iteration gets most.
    #[test]
    fn iteration_wins() {
        let scr = scrambler_init(901, 16, 5);
        let mut rng = Rng::new(8);
        let mut coh = Coherent::default();
        let pieces = [(NB_BKN1, 216), (NB_BKN2, 216)];
        let (mut one, mut many) = (0, 0);
        for _ in 0..60 {
            let (t1, syms) = slot(&mut rng, 10f32.powf(-0.39), scr);
            let mut soft = [0f32; SLOT_BITS];
            coh.soft_bits(&syms, None, (1 + GUARD) as usize, &mut soft);
            let mut l = soft[NB_BKN1..NB_BKN1 + 216].to_vec();
            l.extend_from_slice(&soft[NB_BKN2..NB_BKN2 + 216]);
            one += usize::from(decode_channel(&l, SCH_F, scr).as_deref() == Some(&t1[..]));
            let got = decode(&mut coh, &syms, &pieces, SCH_F, scr, 8);
            assert!(got.is_none() || got.as_deref() == Some(&t1[..]));
            many += usize::from(got.is_some());
        }
        assert!(
            one <= 12 && many >= 42,
            "one pass {one}, iteration {many} of 60"
        );
    }
}
