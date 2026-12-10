// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The frame decoder: soft symbols, deinterleaving, Hamming codes and the CRC.

use super::*;

/// The frame header.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Header {
    pub len: usize,
    pub cr: u32,
    pub crc: bool,
    pub ok: bool,
}

/// Soft information of one demodulated symbol: its strongest bins with their log-likelihoods, and the level of the other bins.
#[derive(Clone, Copy, Debug, Default)]
pub struct SoftSym {
    pub bin: [u16; SoftSym::M],
    pub m: [f32; SoftSym::M],
    pub floor_m: f32,
    pub n: usize,
}

impl SoftSym {
    pub const M: usize = 4;
}

/// Turns data symbol bins back into bytes: push each bin in order; after 8 the header is known, after `needed()` the payload.
#[derive(Clone, Debug, Default)]
pub struct FrameDecoder {
    pub(super) sf: u32,
    pub(super) n: usize,
    pub(super) need: usize,
    pub(super) corrected: u32,
    pub(super) ldro: bool,
    pub(super) fixed: bool,
    pub(super) hdr: Header,
    pub(super) bins: Vec<u16>,
    pub(super) soft: Vec<SoftSym>,
    pub(super) nib: Vec<u8>,
    /// Header nibbles in front of the payload: 5, or 0 with an implicit header.
    pub(super) hn: usize,
    pub(super) implicit: bool,
}

/// What `finish` returns.
#[derive(Clone, Debug, Default)]
pub struct Finished {
    pub payload: Vec<u8>,
    pub crc_ok: bool,
    pub corrected: u32,
    pub soft_fixed: bool,
}

pub(super) fn enc_table() -> &'static [[u8; 16]; 9] {
    static T: std::sync::LazyLock<[[u8; 16]; 9]> = std::sync::LazyLock::new(|| {
        let mut t = [[0u8; 16]; 9];
        for (cr, row) in t.iter_mut().enumerate().skip(5) {
            for (v, e) in row.iter_mut().enumerate() {
                *e = hamming_encode(v as u8, cr as u32);
            }
        }
        t
    });
    &T
}

impl FrameDecoder {
    pub fn start(&mut self, sf: u32, ldro: bool) {
        self.sf = sf.clamp(5, 12);
        self.ldro = ldro && self.sf >= 7;
        self.n = 0;
        self.need = 8;
        self.corrected = 0;
        self.fixed = false;
        self.hdr = Header::default();
        self.bins.clear();
        self.soft.clear();
        self.nib.clear();
        self.hn = 5;
        self.implicit = false;
    }

    /// Implicit header: no header nibbles; the length, coding rate and CRC flag are known beforehand.
    pub fn start_implicit(&mut self, sf: u32, ldro: bool, len: usize, cr: u32, crc: bool) {
        self.start(sf, ldro);
        self.implicit = true;
        self.hn = 0;
        self.hdr = Header {
            len,
            cr,
            crc,
            ok: len > 0 && (5..=8).contains(&cr),
        };
        if self.hdr.ok {
            self.need = data_symbols_with(self.sf, cr, self.ldro, crc, len, true);
        }
    }

    pub fn pushed(&self) -> usize {
        self.n
    }
    pub fn header(&self) -> Header {
        self.hdr
    }
    pub fn needed(&self) -> usize {
        self.need
    }
    pub fn done(&self) -> bool {
        self.hdr.ok && self.n >= self.need
    }

    /// One interleaver block of `cw_len` symbols at `at`: hard decisions, or (soft list present) maximum-likelihood codewords.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn block_into(
        &self,
        sft: Option<&[SoftSym]>,
        at: usize,
        cw_len: u32,
        sf_app: u32,
        reduced: bool,
        nib: &mut Vec<u8>,
        corr: &mut u32,
    ) {
        let n = 1u32 << self.sf;
        let sfa = sf_app as usize;
        let mask = (1u32 << sf_app) - 1;
        let map = |bin: u16| -> u32 {
            let x = (bin as u32 + n - 1) % n;
            if reduced {
                gray(((x + 2) >> 2) & mask)
            } else {
                gray(x)
            }
        };
        let row = |i: usize, j: usize| (i as i32 - j as i32 - 1).rem_euclid(sfa as i32) as usize;
        match sft {
            Some(s) if s.len() >= at + cw_len as usize => {
                let mut l = [[0f32; 8]; 12];
                for i in 0..cw_len as usize {
                    let q = &s[at + i];
                    let mut b1 = [q.floor_m; 12];
                    let mut b0 = [q.floor_m; 12];
                    for c in 0..q.n {
                        let v = map(q.bin[c]);
                        for j in 0..sfa {
                            let t = if (v >> (sfa - 1 - j)) & 1 != 0 {
                                &mut b1[j]
                            } else {
                                &mut b0[j]
                            };
                            if q.m[c] > *t {
                                *t = q.m[c];
                            }
                        }
                    }
                    for j in 0..sfa {
                        l[row(i, j)][cw_len as usize - 1 - i] = (b1[j] - b0[j]).clamp(-1e4, 1e4);
                    }
                }
                let enc = enc_table();
                for lr in l.iter().take(sfa) {
                    let (mut best, mut bs) = (0usize, f32::NEG_INFINITY);
                    let mut hard = 0u32;
                    for (b, &x) in lr.iter().enumerate().take(cw_len as usize) {
                        if x > 0.0 {
                            hard |= 1 << b;
                        }
                    }
                    for v in 0..16 {
                        let e = enc[cw_len as usize][v] as u32;
                        let mut sc = 0f32;
                        for (b, &x) in lr.iter().enumerate().take(cw_len as usize) {
                            if (e >> b) & 1 != 0 {
                                sc += x;
                            }
                        }
                        if sc > bs {
                            bs = sc;
                            best = v;
                        }
                    }
                    if enc[cw_len as usize][best] as u32 != hard {
                        *corr += 1;
                    }
                    nib.push(best as u8);
                }
            }
            _ => {
                let mut cw = [0u8; 12];
                for i in 0..cw_len as usize {
                    let v = map(self.bins[at + i]);
                    for j in 0..sfa {
                        cw[row(i, j)] |=
                            (((v >> (sfa - 1 - j)) & 1) as u8) << (cw_len as usize - 1 - i);
                    }
                }
                for &c in cw.iter().take(sfa) {
                    let (v, e) = hamming_decode(c, cw_len);
                    nib.push(v);
                    if e != 0 {
                        *corr += 1;
                    }
                }
            }
        }
    }

    pub fn push(&mut self, bin: u16) {
        self.bins.push(bin);
        self.n += 1;
        if self.n == 8 && self.implicit {
            let soft = std::mem::take(&mut self.soft);
            let mut nib = Vec::new();
            let mut corr = 0;
            let sfr = if soft.is_empty() {
                None
            } else {
                Some(&soft[..])
            };
            self.block_into(
                sfr,
                0,
                8,
                header_sf_app(self.sf),
                self.sf >= 7,
                &mut nib,
                &mut corr,
            );
            self.soft = soft;
            self.nib = nib;
            self.corrected = corr;
        } else if self.n == 8 {
            let soft = std::mem::take(&mut self.soft);
            let mut nib = Vec::new();
            let mut corr = 0;
            let sfr = if soft.is_empty() {
                None
            } else {
                Some(&soft[..])
            };
            self.block_into(
                sfr,
                0,
                8,
                header_sf_app(self.sf),
                self.sf >= 7,
                &mut nib,
                &mut corr,
            );
            self.soft = soft;
            self.nib = nib;
            self.corrected = corr;
            let (n0, n1, n2, n3, n4) = (
                self.nib[0],
                self.nib[1],
                self.nib[2],
                self.nib[3],
                self.nib[4],
            );
            self.hdr.len = (n0 as usize) << 4 | n1 as usize;
            self.hdr.crc = n2 & 1 != 0;
            self.hdr.cr = (n2 >> 1) as u32 + 4;
            self.hdr.ok = n3 <= 1
                && header_checksum(n0, n1, n2) == ((n3 & 1) << 4 | n4)
                && (5..=8).contains(&self.hdr.cr)
                && self.hdr.len > 0;
            if self.hdr.ok {
                self.need =
                    data_symbols(self.sf, self.hdr.cr, self.ldro, self.hdr.crc, self.hdr.len);
            }
        }
    }

    pub fn push_soft(&mut self, s: SoftSym) {
        self.soft.push(s);
        self.push(s.bin[0]);
    }

    pub(super) fn assemble(&self, nib: &[u8]) -> Option<(Vec<u8>, bool)> {
        let len = self.hdr.len;
        let hn = self.hn;
        if nib.len() < hn + 2 * len + if self.hdr.crc { 4 } else { 0 } {
            return None;
        }
        let payload: Vec<u8> = (0..len)
            .map(|i| (nib[hn + 2 * i] | nib[hn + 1 + 2 * i] << 4) ^ whitening(i))
            .collect();
        let mut ok = false;
        if self.hdr.crc {
            let c = hn + 2 * len;
            let got = nib[c] as u16
                | (nib[c + 1] as u16) << 4
                | (nib[c + 2] as u16) << 8
                | (nib[c + 3] as u16) << 12;
            ok = got == payload_crc(&payload);
        }
        Some((payload, ok))
    }

    pub(super) fn decode_blocks(&self, sft: Option<&[SoftSym]>) -> (Vec<u8>, u32) {
        let sf_app = if self.ldro { self.sf - 2 } else { self.sf };
        let hdr_n = (header_sf_app(self.sf) as usize).min(self.nib.len());
        let mut nib = self.nib[..hdr_n].to_vec();
        let mut corr = self.corrected;
        let cr = self.hdr.cr as usize;
        let mut at = 8;
        while at + cr <= self.n {
            self.block_into(sft, at, cr as u32, sf_app, self.ldro, &mut nib, &mut corr);
            at += cr;
        }
        (nib, corr)
    }

    /// After `done()`: the payload, whether its CRC was right, and the corrections. `None` before.
    pub fn finish(&mut self) -> Option<Finished> {
        if !self.done() {
            return None;
        }
        let sft = if self.soft.is_empty() {
            None
        } else {
            Some(&self.soft[..])
        };
        let (nib, corr) = self.decode_blocks(sft);
        let (payload, crc_ok) = self.assemble(&nib)?;
        let mut f = Finished {
            payload,
            crc_ok,
            corrected: corr,
            soft_fixed: false,
        };
        if self.hdr.crc && !crc_ok && sft.is_some() {
            // List decoding on the CRC: the K least certain symbols are put to their runner-up bin in every combination; the
            // cheapest combination whose CRC is right wins.
            const K: usize = 6;
            let mut marg: Vec<(f32, usize)> = (8..self.n)
                .filter(|&s| self.soft[s].n >= 2)
                .map(|s| (self.soft[s].m[0] - self.soft[s].m[1], s))
                .collect();
            marg.sort_by(|a, b| a.0.total_cmp(&b.0));
            let kk = K.min(marg.len());
            let mut work = self.soft.clone();
            let mut best_cost = f32::INFINITY;
            let mut best: Option<(Vec<u8>, u32)> = None;
            for mask in 1usize..(1 << kk) {
                let mut cost = 0f32;
                for (t, &(mg, s)) in marg.iter().enumerate().take(kk) {
                    work[s] = self.soft[s];
                    if mask >> t & 1 != 0 {
                        let w = &mut work[s];
                        w.bin[0] = self.soft[s].bin[1];
                        w.m[0] = 0.0;
                        w.n = 1;
                        w.floor_m = -1e9;
                        cost += mg;
                    }
                }
                if cost >= best_cost {
                    continue;
                }
                let (nb, cc) = self.decode_blocks(Some(&work));
                if let Some((pay, true)) = self.assemble(&nb) {
                    best_cost = cost;
                    best = Some((pay, cc));
                }
            }
            if let Some((pay, cc)) = best {
                f.payload = pay;
                f.crc_ok = true;
                f.corrected = cc;
                f.soft_fixed = true;
                self.fixed = true;
            }
        }
        Some(f)
    }
}
