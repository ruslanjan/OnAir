// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The soft Viterbi decoder of this crate for the K = 7 r = 1/2 code: 16-bit metrics in lanes that the compiler
//! vectorises. The other CCSDS pieces are the ones of the wxsat crate.

use super::{POLY_A, POLY_B, parity};
use std::sync::LazyLock;

struct Branch {
    a: [i8; 128],
    b: [i8; 128],
    se_a: [i16; 32],
    se_b: [i16; 32],
    so_a: [i16; 32],
    so_b: [i16; 32],
}
static BRANCH: LazyLock<Branch> = LazyLock::new(|| {
    let mut br = Branch {
        a: [0; 128],
        b: [0; 128],
        se_a: [0; 32],
        se_b: [0; 32],
        so_a: [0; 32],
        so_b: [0; 32],
    };
    for r in 0..128u32 {
        br.a[r as usize] = if parity(r & POLY_A) == 1 { 1 } else { -1 };
        br.b[r as usize] = if parity(r & POLY_B) == 1 { 1 } else { -1 };
    }
    for j in 0..32 {
        br.se_a[j] = br.a[2 * j] as i16;
        br.se_b[j] = br.b[2 * j] as i16;
        br.so_a[j] = br.a[2 * j + 1] as i16;
        br.so_b[j] = br.b[2 * j + 1] as i16;
    }
    br
});

const TB: usize = 96;
const EMIT: usize = 64;

/// Soft-decision Viterbi for the K = 7 code (no inverted output: the caller negates b for CCSDS),
/// continuous, traceback 96. Soft values > 0 are a 1.
#[derive(Clone, Debug)]
pub struct Viterbi {
    m: [i16; 64],
    dec: Vec<u64>,
    out: Vec<u8>,
    tb: Vec<u8>,
}

impl Default for Viterbi {
    fn default() -> Self {
        Self::new()
    }
}

impl Viterbi {
    pub fn new() -> Self {
        Viterbi {
            m: [0; 64],
            dec: Vec::with_capacity(TB + EMIT + 1),
            out: Vec::new(),
            tb: Vec::with_capacity(TB + EMIT + 1),
        }
    }
    pub fn reset(&mut self) {
        self.m = [0; 64];
        self.dec.clear();
        self.out.clear();
    }
    pub fn push(&mut self, a: i32, b: i32) {
        // both polynomials hold the oldest bit, so the branch from state j | 32 is the negated branch from j
        let br = &*BRANCH;
        // 16-bit metrics (the soft values are clamped to +-127), the even and the odd new states in lanes of
        // plain arithmetic (vectorised), interleaved after
        let a = a.clamp(-127, 127) as i16;
        let b = b.clamp(-127, 127) as i16;
        let (lo, hi) = self.m.split_at(32);
        let mut ne = [0i16; 32];
        let mut no = [0i16; 32];
        let mut de = [0u16; 32];
        let mut dodd = [0u16; 32];
        for j in 0..32 {
            let be = br.se_a[j] * a + br.se_b[j] * b;
            let bo = br.so_a[j] * a + br.so_b[j] * b;
            let (m0e, m1e) = (lo[j] + be, hi[j] - be);
            let (m0o, m1o) = (lo[j] + bo, hi[j] - bo);
            ne[j] = m0e.max(m1e);
            no[j] = m0o.max(m1o);
            de[j] = (m1e > m0e) as u16;
            dodd[j] = (m1o > m0o) as u16;
        }
        // keep the metrics near zero (their spread stays within a few thousand)
        let norm = if ne[0].abs() > 8192 { ne[0] } else { 0 };
        let mut nm = [0i16; 64];
        let mut d = 0u64;
        for j in 0..32 {
            nm[2 * j] = ne[j] - norm;
            nm[2 * j + 1] = no[j] - norm;
            d |= (de[j] as u64) << (2 * j) | (dodd[j] as u64) << (2 * j + 1);
        }
        self.m = nm;
        self.dec.push(d);
        if self.dec.len() >= TB + EMIT {
            self.traceback(EMIT);
        }
    }
    pub(super) fn traceback(&mut self, emit: usize) {
        let mut s = 0usize;
        for i in 1..64 {
            if self.m[i] > self.m[s] {
                s = i;
            }
        }
        let n = self.dec.len();
        self.tb.clear();
        self.tb.resize(n, 0);
        for t in (0..n).rev() {
            self.tb[t] = (s & 1) as u8;
            s = (s >> 1) | (((self.dec[t] >> s) & 1) as usize) << 5;
        }
        let k = emit.min(n);
        self.out.extend_from_slice(&self.tb[..k]);
        self.dec.drain(..k);
    }
    /// Decide everything pushed so far.
    pub fn flush(&mut self) {
        let n = self.dec.len();
        if n > 0 {
            self.traceback(n);
        }
    }
    /// Decided bits, oldest first.
    pub fn out(&mut self) -> &mut Vec<u8> {
        &mut self.out
    }
}
