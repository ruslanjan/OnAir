// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Link parameters from SatDump (GPL-3.0, Copyright Aang23 and contributors).

use super::*;

/// The 64 code bits of a sync word (NRZ-M inside the code when `nrzm`).
pub(super) fn encoded_sync(sync: u32, nrzm: bool) -> u64 {
    let mut e = ConvEncoder::new(false);
    let mut v = 0u64;
    let mut prev = 0u8;
    for i in (0..32).rev() {
        let mut bit = (sync >> i & 1) as u8;
        if nrzm {
            prev ^= bit;
            bit = prev;
        }
        let (a, b) = e.push(bit);
        v = v << 2 | (a as u64) << 1 | b as u64;
    }
    v
}

impl BurstDeframer {
    pub(super) fn new(sync: u32, frame_bits: usize, tol: u32) -> Self {
        BurstDeframer {
            sync,
            bits: frame_bits.max(33),
            tol,
            frame: vec![0; frame_bits.max(33).div_ceil(8)],
            ..Default::default()
        }
    }
    pub(super) fn push(&mut self, b: u8) -> Option<&[u8]> {
        if self.left > 0 {
            let v = (b ^ self.inv) & 1;
            self.frame[self.have >> 3] |= v << (7 - (self.have & 7));
            self.have += 1;
            self.left -= 1;
            if self.left == 0 {
                self.sr = 0;
                return Some(&self.frame);
            }
            return None;
        }
        self.sr = (self.sr << 1) | (b & 1) as u32;
        let e0 = (self.sr ^ self.sync).count_ones();
        let e1 = 32 - e0;
        if e0 <= self.tol || e1 <= self.tol {
            self.inv = (e0 > self.tol) as u8;
            self.frame.fill(0);
            self.frame[..4].copy_from_slice(&self.sync.to_be_bytes());
            self.have = 32;
            self.left = self.bits - 32;
        }
        None
    }
}

impl Lucky7Burst {
    pub(super) fn new(dec_rate: f64, sym: f64) -> Self {
        let sps = (dec_rate / sym).clamp(1.0, 1000.0);
        let n = (LUCKY7_BITS as f64 * sps).ceil() as usize + 2;
        Lucky7Burst {
            n,
            buf: vec![0.0; 2 * n],
            edge: (0..=LUCKY7_BITS)
                .map(|i| (i as f64 * sps).round() as usize)
                .collect(),
            ..Default::default()
        }
    }
    pub(super) fn push(&mut self, v: f32) -> Option<[u8; 39]> {
        let n = self.n;
        self.buf[self.pos] = v;
        self.buf[self.pos + n] = v;
        self.pos = (self.pos + 1) % n;
        if self.have < n {
            self.have += 1;
        }
        if self.skip > 0 {
            self.skip -= 1;
            return None;
        }
        if self.have < n {
            return None;
        }
        let x = &self.buf[self.pos..self.pos + n];
        const SYNC: [f32; 16] = [
            -1., -1., 1., -1., 1., 1., -1., 1., 1., 1., -1., 1., -1., 1., -1., -1.,
        ];
        let (mut corr, mut mag) = (0f32, 0f32);
        for i in 0..16 {
            let mut sum = 0f32;
            for &xk in &x[self.edge[i]..self.edge[i + 1]] {
                sum += xk;
                mag += xk.abs();
            }
            corr += SYNC[i] * sum;
        }
        if mag < 1e-9 || corr.abs() < 0.72 * mag {
            return None;
        }
        let mut sym = [0f32; LUCKY7_BITS];
        let mut mean = 0f32;
        for (i, s) in sym.iter_mut().enumerate() {
            let (a, b) = (self.edge[i], self.edge[i + 1]);
            let sum: f32 = x[a..b].iter().sum();
            *s = sum / (b - a).max(1) as f32;
            mean += *s;
        }
        mean /= LUCKY7_BITS as f32;
        let inv = (corr < 0.0) as u8;
        let mut by = [0u8; 39];
        for (i, &s) in sym.iter().enumerate() {
            by[i >> 3] = (by[i >> 3] << 1) | (((s - mean > 0.0) as u8) ^ inv);
        }
        if lucky7_frame(&mut by) {
            self.skip = n - 1;
            return Some(by);
        }
        None
    }
}
