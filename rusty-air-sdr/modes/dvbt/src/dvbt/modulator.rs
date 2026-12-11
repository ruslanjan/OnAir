// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-T modulator for the test signal, port of `core/src/dvbt/dvbt_gen.cpp`: transport packets in, baseband IQ at the
//! OFDM rate (64/7 MHz for 8 MHz channels) out.

use super::core::*;
use crate::fft::Fft;
use rusty_air_sdr_core::Complex32;
use std::collections::VecDeque;

/// A source of 188-byte transport packets.
pub type PacketSource = Box<dyn FnMut() -> [u8; 188] + Send>;

fn null_packet() -> [u8; 188] {
    let mut p = [0xFFu8; 188];
    p[0] = 0x47;
    p[1] = 0x1F;
    p[2] = 0xFF;
    p[3] = 0x10;
    p
}

pub struct DvbtModulator {
    p: Params,
    n: usize,
    g: usize,
    k: usize,
    sym: usize,
    frame: usize,
    src: PacketSource,
    src_lp: Option<PacketSource>,
    ci: ConvInterleaver,
    ci_lp: ConvInterleaver,
    enc: InnerEncoder,
    enc_lp: InnerEncoder,
    coded: Vec<u8>,
    coded_lp: Vec<u8>,
    words: VecDeque<u8>,
    block: Vec<Complex32>,
    tps_val: Vec<f32>,
    pts: Vec<Complex32>,
    fft: Fft,
    roles: Vec<u8>,
}

impl DvbtModulator {
    pub fn new(p: Params, src: PacketSource) -> Self {
        let n = fft_n(p.mode);
        DvbtModulator {
            p,
            n,
            g: guard_samples(p.mode, p.guard),
            k: carriers_k(p.mode),
            sym: 0,
            frame: 0,
            src,
            src_lp: None,
            ci: ConvInterleaver::new(false),
            ci_lp: ConvInterleaver::new(false),
            enc: InnerEncoder::new(p.cr_hp),
            enc_lp: InnerEncoder::new(if p.cr_lp > 4 { 0 } else { p.cr_lp }),
            coded: Vec::new(),
            coded_lp: Vec::new(),
            words: VecDeque::new(),
            block: Vec::new(),
            tps_val: vec![1.0; tps_carriers(p.mode).len()],
            pts: constellation(p.modulation, p.hier),
            fft: Fft::new(n),
            roles: Vec::new(),
        }
    }

    pub fn params(&self) -> &Params {
        &self.p
    }

    /// Hierarchical: the low-priority stream (default: null packets).
    pub fn set_lp_source(&mut self, src: PacketSource) {
        self.src_lp = Some(src);
    }

    /// Samples per symbol (with the guard interval).
    pub fn symbol_len(&self) -> usize {
        self.n + self.g
    }

    fn code_group(
        src: &mut dyn FnMut() -> [u8; 188],
        ci: &mut ConvInterleaver,
        enc: &mut InnerEncoder,
        q: &mut Vec<u8>,
    ) {
        let disp = dispersal();
        let mut il = [0u8; 8 * 204];
        for i in 0..8 {
            let mut ts = src();
            ts[0] = if i == 0 { 0xB8 } else { 0x47 };
            for k in 1..188 {
                ts[k] ^= disp[i][k];
            }
            let _ = RS.encode(&ts, &mut il[i * 204..(i + 1) * 204]);
        }
        ci.process(&mut il);
        let bits: Vec<u8> = il
            .iter()
            .flat_map(|&b| (0..8).map(move |j| (b >> (7 - j)) & 1))
            .collect();
        enc.encode(&bits, q);
    }

    fn refill(&mut self) {
        let m = bits_per_cell(self.p.modulation);
        let mut words = Vec::new();
        if self.p.hier != 0 {
            let u = m - 2;
            if self.coded.len() < 252 {
                Self::code_group(&mut self.src, &mut self.ci, &mut self.enc, &mut self.coded);
            }
            if self.coded_lp.len() < 126 * u {
                let mut nullsrc = null_packet;
                let lp: &mut dyn FnMut() -> [u8; 188] = match &mut self.src_lp {
                    Some(s) => s.as_mut(),
                    None => &mut nullsrc,
                };
                Self::code_group(lp, &mut self.ci_lp, &mut self.enc_lp, &mut self.coded_lp);
            }
            let blocks =
                bit_interleave_hier(&self.coded, &self.coded_lp, self.p.modulation, &mut words);
            self.coded.drain(..blocks * 252);
            self.coded_lp.drain(..blocks * 126 * u);
        } else {
            Self::code_group(&mut self.src, &mut self.ci, &mut self.enc, &mut self.coded);
            let blk = 126 * m;
            let usable = self.coded.len() / blk * blk;
            bit_interleave(&self.coded[..usable], self.p.modulation, &mut words);
            self.coded.drain(..usable);
        }
        self.words.extend(words);
    }

    /// One OFDM symbol with its guard interval (appended to `out`).
    pub fn next_symbol(&mut self, out: &mut Vec<Complex32>) {
        let nd = data_carriers(self.p.mode);
        let b = interleaver_symbols(&self.p);
        if b == 1 || self.sym.is_multiple_of(b) {
            let nb = nd * b;
            while self.words.len() < nb {
                self.refill();
            }
            let cells: Vec<Complex32> = self
                .words
                .drain(..nb)
                .map(|w| self.pts[w as usize % self.pts.len()])
                .collect();
            let h = symbol_permutation(if b == 1 { self.p.mode } else { MODE_8K });
            self.block.clear();
            self.block.resize(nb, Complex32::new(0.0, 0.0));
            if interleaver_odd(&self.p, self.frame, self.sym) {
                for q in 0..nb {
                    self.block[q] = cells[h[q] as usize];
                }
            } else {
                for q in 0..nb {
                    self.block[h[q] as usize] = cells[q];
                }
            }
        }
        let off = (self.sym % b) * nd;
        carrier_roles(self.p.mode, self.sym, &mut self.roles);
        let tps = tps_bits(&self.p, self.frame);
        let w = prbs_w();
        let mut x = vec![Complex32::new(0.0, 0.0); self.n];
        let kc = (self.k - 1) / 2;
        let mut di = 0;
        let tpsk = tps_carriers(self.p.mode);
        for (i, &c) in tpsk.iter().enumerate() {
            if self.sym == 0 {
                self.tps_val[i] = if w[c as usize] != 0 { -1.0 } else { 1.0 };
            } else if tps[self.sym] != 0 {
                self.tps_val[i] = -self.tps_val[i];
            }
        }
        let mut ti = 0;
        for k in 0..self.k {
            let v = match self.roles[k] {
                ROLE_DATA => {
                    let v = self.block[off + di];
                    di += 1;
                    v
                }
                ROLE_TPS => {
                    let v = Complex32::new(self.tps_val[ti], 0.0);
                    ti += 1;
                    v
                }
                _ => Complex32::new(pilot_value(k), 0.0),
            };
            let bin = (k + self.n - kc) % self.n;
            x[bin] = v;
        }
        self.fft.inverse(&mut x);
        let scale = 1.0 / (self.k as f32 * 1.04).sqrt();
        out.extend(x[self.n - self.g..].iter().map(|v| v * scale));
        out.extend(x.iter().map(|v| v * scale));
        self.sym += 1;
        if self.sym == SYMBOLS_PER_FRAME {
            self.sym = 0;
            self.frame = (self.frame + 1) % 4;
        }
    }
}
