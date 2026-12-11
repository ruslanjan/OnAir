// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-SH OFDM (SH-A) signal generator, port of `core/src/dvbsh/dvbsh_gen.cpp`: transport stream in, baseband IQ at the
//! native OFDM rate out. The full EN 302 583 chain: EFRAMEs, turbo code, bit-wise interleaver, SH frames with padding,
//! the time interleaver, bit demultiplexing, symbol interleaver, QPSK / 16-QAM mapping (hierarchical with an LP
//! stream), pilots and the DVB-SH TPS.

use crate::fec::{
    CU_BITS, IU_BITS, PACKETS, SH_FRAME_CU, SH_FRAME_IU, TC_INPUT, TiConfig, TimeInterleaver,
    build_eframe, codewords_per_sh_frame, data_cu, encode_codeword, prbs_bits, ti_delays,
};
use crate::fft::Fft;
use crate::ofdm::*;
use rusty_air_sdr_core::Complex32;
use std::collections::VecDeque;

/// A source of 188-byte transport packets.
pub type PacketSource = Box<dyn FnMut() -> [u8; 188] + Send>;

struct Chain {
    pat: usize,
    src: PacketSource,
    ti: TimeInterleaver<u8>,
    bits: VecDeque<u8>,
    codewords: u64,
}

impl Chain {
    /// One SH frame of 13056 IU: NCW code words, the padding (the PRBS restarted every SH frame), through the time
    /// interleaver.
    fn fill_sh_frame(&mut self) {
        let ncw = codewords_per_sh_frame(self.pat);
        let mut sh = Vec::with_capacity(SH_FRAME_IU * IU_BITS);
        let mut ef = vec![0u8; TC_INPUT];
        let mut cw = Vec::new();
        for c in 0..ncw {
            let mut pk = [[0u8; 188]; PACKETS];
            for p in pk.iter_mut() {
                *p = (self.src)();
            }
            build_eframe(&pk, c as u32, &mut ef);
            encode_codeword(&ef, self.pat, &mut cw);
            sh.extend_from_slice(&cw);
            self.codewords += 1;
        }
        let pad = (SH_FRAME_CU - data_cu(self.pat)) * CU_BITS;
        let at = sh.len();
        sh.resize(at + pad, 0);
        prbs_bits(&mut sh[at..]);
        sh.resize(SH_FRAME_IU * IU_BITS, 0);
        let mut iu = [0u8; IU_BITS];
        for i in 0..SH_FRAME_IU {
            self.ti
                .process(&sh[i * IU_BITS..(i + 1) * IU_BITS], &mut iu);
            self.bits.extend(iu.iter());
        }
    }

    fn take(&mut self, n: usize, dst: &mut Vec<u8>) {
        while self.bits.len() < n {
            self.fill_sh_frame();
        }
        dst.clear();
        dst.extend(self.bits.drain(..n));
    }
}

/// The SH-A modulator.
pub struct OfdmGenerator {
    p: Params,
    n: usize,
    g: usize,
    k: usize,
    sym: usize,
    frames: u64,
    hp: Chain,
    lp: Option<Chain>,
    tps_val: Vec<f32>,
    fft: Fft,
    pts: Vec<Complex32>,
}

impl OfdmGenerator {
    /// `lp` is used with hierarchical 16-QAM only.
    pub fn new(p: Params, hp: PacketSource, lp: Option<PacketSource>) -> Self {
        let mut p = p;
        p.mode &= 3;
        p.guard &= 3;
        p.modulation = p.modulation.min(1);
        if p.modulation != QAM16 {
            p.hier = 0;
        }
        p.hier = p.hier.min(3);
        p.pat_hp = p.pat_hp.min(11);
        p.pat_lp = p.pat_lp.min(11);
        let l = match ti_delays(&p.ti, SH_FRAME_CU) {
            Some(l) => l,
            None => {
                p.ti = TiConfig::default();
                ti_delays(&p.ti, SH_FRAME_CU).unwrap_or_default()
            }
        };
        let chain = |pat: usize, src: PacketSource| {
            let mut ti = TimeInterleaver::default();
            ti.configure(&l, false);
            Chain {
                pat,
                src,
                ti,
                bits: VecDeque::new(),
                codewords: 0,
            }
        };
        let hp = chain(p.pat_hp, hp);
        let lp = if p.hier != 0 {
            let src: PacketSource = match lp {
                Some(s) => s,
                None => Box::new(|| {
                    let mut b = [0xFFu8; 188];
                    b[0] = 0x47;
                    b[1] = 0x1F;
                    b[2] = 0xFF;
                    b[3] = 0x10;
                    b
                }),
            };
            Some(chain(p.pat_lp, src))
        } else {
            None
        };
        let n = fft_n(p.mode);
        OfdmGenerator {
            p,
            n,
            g: guard_samples(p.mode, p.guard),
            k: carriers_k(p.mode),
            sym: 0,
            frames: 0,
            hp,
            lp,
            tps_val: vec![1.0; tps_carriers(p.mode).len()],
            fft: Fft::new(n),
            pts: constellation(p.modulation, p.hier),
        }
    }

    pub fn params(&self) -> &Params {
        &self.p
    }
    pub fn sample_rate(&self) -> f64 {
        sample_rate(self.p.bw_mhz)
    }
    pub fn symbol_len(&self) -> usize {
        self.n + self.g
    }
    pub fn codewords_sent(&self) -> u64 {
        self.hp.codewords
    }

    /// One OFDM symbol with its guard interval (N + G samples, unit mean power).
    pub fn next_symbol(&mut self, out: &mut Vec<Complex32>) {
        let nd = data_carriers(self.p.mode);
        let v = stream_bits_per_cell(&self.p);
        let mut xb = Vec::new();
        let mut xl = Vec::new();
        self.hp.take(nd * v, &mut xb);
        if let Some(lp) = self.lp.as_mut() {
            lp.take(nd * 2, &mut xl);
        }
        // bit demultiplexing (5.7.1.2) into v-bit words, y0 the MSB
        let hier = self.lp.is_some();
        let words: Vec<u8> = (0..nd)
            .map(|q| {
                if hier {
                    xb[2 * q] << 3 | xb[2 * q + 1] << 2 | xl[2 * q] << 1 | xl[2 * q + 1]
                } else if v == 4 {
                    xb[4 * q] << 3 | xb[4 * q + 2] << 2 | xb[4 * q + 1] << 1 | xb[4 * q + 3]
                } else {
                    xb[2 * q] << 1 | xb[2 * q + 1]
                }
            })
            .collect();
        // symbol interleaver (5.7.2)
        let h = symbol_permutation(self.p.mode);
        let mut y = vec![0u8; nd];
        if self.sym % 2 == 1 {
            for q in 0..nd {
                y[q] = words[h[q] as usize];
            }
        } else {
            for q in 0..nd {
                y[h[q] as usize] = words[q];
            }
        }
        let mut roles = Vec::new();
        carrier_roles(self.p.mode, self.sym, &mut roles);
        let w = prbs_w();
        let n = self.n;
        let mut x = vec![Complex32::new(0.0, 0.0); n];
        let kc = (self.k - 1) / 2;
        let bin = |k: usize| (k + n - kc) % n;
        let mut di = 0;
        for k in 0..self.k {
            match roles[k] {
                0 => {
                    x[bin(k)] = self.pts[(y[di] as usize) & (self.pts.len() - 1)];
                    di += 1;
                }
                1 | 2 => {
                    x[bin(k)] = Complex32::new(if w[k] != 0 { -4.0 / 3.0 } else { 4.0 / 3.0 }, 0.0)
                }
                _ => {}
            }
        }
        let fi = (self.frames % 4) as usize;
        let sf = ((self.frames / 4) as usize) % super_frames_per_sh_frame(&self.p);
        let tps = tps_bits(&self.p, fi, sf);
        for (i, &tk) in tps_carriers(self.p.mode).iter().enumerate() {
            if self.sym == 0 {
                self.tps_val[i] = if w[tk as usize] != 0 { -1.0 } else { 1.0 };
            } else if tps[self.sym] != 0 {
                self.tps_val[i] = -self.tps_val[i];
            }
            x[bin(tk as usize)] = Complex32::new(self.tps_val[i], 0.0);
        }
        self.fft.inverse(&mut x);
        let scale = 1.0 / (self.k as f32 * 1.04).sqrt();
        out.clear();
        out.extend(x[n - self.g..].iter().map(|v| v * scale));
        out.extend(x.iter().map(|v| v * scale));
        self.sym += 1;
        if self.sym == 68 {
            self.sym = 0;
            self.frames += 1;
        }
    }
}
