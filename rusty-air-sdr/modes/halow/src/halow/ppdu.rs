// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Wi-Fi HaLow PPDU builder for the test signal: STF, LTF1, SIG, further LTFs (or D-STF / D-LTF / SIG-B of the long preamble) and
//! the data field at any MCS, on the tone grid of the width. Port of core/src/halow/halow_ppdu.cpp.

use super::phy::*;
use rusty_air_sdr_core::Complex32;

#[derive(Clone, Debug)]
pub struct PpduSpec {
    pub w: usize,
    /// None: S1G_1M at 1 MHz, S1G_SHORT otherwise.
    pub pre: Option<u8>,
    pub mcs: u32,
    /// > 1, stbc, ldpc, agg: preamble and SIG as announced, the data field is filler.
    pub nss: usize,
    pub stbc: bool,
    pub ldpc: bool,
    pub sgi: bool,
    pub agg: bool,
    pub beamformed: bool,
    pub ndp: bool,
    pub ul: bool,
    pub id: u32,
    pub seed: u8,
    /// Beamformed: phase slope (radians per tone) after the omni preamble.
    pub beam_tilt: f64,
    pub psdu: Vec<u8>,
}

impl Default for PpduSpec {
    fn default() -> Self {
        PpduSpec {
            w: W1,
            pre: None,
            mcs: 0,
            nss: 1,
            stbc: false,
            ldpc: false,
            sgi: false,
            agg: false,
            beamformed: false,
            ndp: false,
            ul: false,
            id: 0,
            seed: 0x5D,
            beam_tilt: 0.0,
            psdu: Vec::new(),
        }
    }
}

fn pre_of(s: &PpduSpec) -> u8 {
    s.pre.unwrap_or(if s.w == W1 { PRE_1M } else { PRE_SHORT })
}
fn decodable(s: &PpduSpec) -> bool {
    s.nss == 1 && !s.stbc && !s.ldpc && !s.ndp && !s.agg && data_bits_per_sym(s.w, s.mcs, 1) > 0
}
fn n_data_syms(s: &PpduSpec) -> usize {
    if s.ndp {
        0
    } else if s.agg {
        s.psdu.len().min(511)
    } else {
        data_symbols(s.w, s.mcs, s.psdu.len(), s.nss, s.stbc)
    }
}
fn streams_of(s: &PpduSpec) -> usize {
    if s.stbc { s.nss * 2 } else { s.nss }
}

pub fn ppdu_samples(s: &PpduSpec) -> usize {
    let wi = info(s.w);
    let n = nfft(s.w);
    let full = n + n / 4;
    let ltf = if s.w == W1 {
        wi.ltf_syms * full
    } else {
        n / 2 + 2 * n
    };
    wi.stf_samples
        + ltf
        + (wi.sig_syms + extra_syms(pre_of(s), streams_of(s) - 1)) * full
        + n_data_syms(s) * sym_len(s.w, s.sgi)
}

fn add_symbol(out: &mut Vec<Complex32>, x: &mut [Complex32], g: f32, gi: usize) {
    let n = x.len();
    fft_plan(n, true).process(x);
    out.extend(x[n - gi..].iter().map(|v| v * g));
    out.extend(x.iter().map(|v| v * g));
}

fn tilt(x: &mut [Complex32], rad: f64) {
    if rad == 0.0 {
        return;
    }
    let n = x.len();
    for (i, v) in x.iter_mut().enumerate() {
        let k = if i < n / 2 {
            i as f64
        } else {
            i as f64 - n as f64
        };
        *v *= Complex32::new((rad * k).cos() as f32, (rad * k).sin() as f32);
    }
}

/// Symbol spectrum: data tones per copy of the layout, pilots +1 +1 +1 -1 times the polarity; quad: QBPSK.
fn fill_symbol(
    x: &mut [Complex32],
    lays: &[Layout],
    tones: &[Complex32],
    pol_idx: usize,
    quad: bool,
) {
    let n = x.len();
    x.iter_mut().for_each(|v| *v = Complex32::default());
    let pol = pilot_polarity(pol_idx);
    for l in lays {
        for (i, &k) in l.data_k.iter().enumerate() {
            if k != 0 && i < tones.len() {
                let t = tones[i];
                x[bin(k, n)] = if quad { Complex32::new(-t.im, t.re) } else { t };
            }
        }
        for (i, &k) in l.pilot_k.iter().enumerate() {
            x[bin(k, n)] = Complex32::new(((if i % 4 == 3 { -1 } else { 1 }) * pol) as f32, 0.0);
        }
    }
}

fn sig_to_symbols(
    info_bits: &[u8],
    ncbps: usize,
    ncol: usize,
    nrow: usize,
    rep: bool,
) -> Vec<Vec<u8>> {
    let coded = conv_encode(info_bits);
    let blk = if rep { ncbps / 2 } else { ncbps };
    let mut syms = Vec::new();
    let mut at = 0;
    while at < coded.len() {
        let mut raw: Vec<u8> = (0..blk)
            .map(|i| coded.get(at + i).copied().unwrap_or(0))
            .collect();
        if rep {
            raw.extend_from_within(..);
        }
        let mut il = vec![0u8; ncbps];
        for k in 0..ncbps {
            il[interleave(ncol, nrow, k)] = raw[k];
        }
        syms.push(il);
        at += blk;
    }
    syms
}

fn encode_data(scrambled: &[u8], nes: usize, m: Mcs) -> Vec<u8> {
    if nes <= 1 {
        return puncture(&conv_encode(scrambled), m.num, m.den);
    }
    let mut st = vec![Vec::new(); nes];
    for (i, &b) in scrambled.iter().enumerate() {
        st[i % nes].push(b);
    }
    let co: Vec<Vec<u8>> = st
        .iter_mut()
        .map(|s| {
            s.extend([0; 6]);
            puncture(&conv_encode(s), m.num, m.den)
        })
        .collect();
    let s = (m.nbpscs / 2).max(1);
    let mut out = Vec::new();
    let mut at = 0;
    while at < co[0].len() {
        for c in &co {
            for i in 0..s {
                if let Some(&b) = c.get(at + i) {
                    out.push(b);
                }
            }
        }
        at += s;
    }
    out
}

/// The PPDU samples on the grid of its width.
pub fn build_ppdu(s: &PpduSpec) -> Vec<Complex32> {
    let w = s.w.min(W16);
    let n = nfft(w);
    let gi = n / 4;
    let pre = pre_of(s);
    let wi = info(w);
    let mut out = Vec::with_capacity(ppdu_samples(s));
    let mut x = vec![Complex32::default(); n];
    let stf = stf_time(w);
    out.extend((0..wi.stf_samples).map(|i| stf[i % n]));
    let l = ltf_time(w);
    if w == W1 {
        for _ in 0..wi.ltf_syms {
            out.extend_from_slice(&l[n - gi..]);
            out.extend_from_slice(&l);
        }
    } else {
        out.extend_from_slice(&l[n / 2..]);
        out.extend_from_slice(&l);
        out.extend_from_slice(&l);
    }
    let sg = Sig {
        w,
        pre,
        mcs: s.mcs,
        len: if s.agg { n_data_syms(s) } else { s.psdu.len() },
        agg: s.agg,
        nsts: streams_of(s) - 1,
        stbc: s.stbc,
        ldpc: s.ldpc,
        sgi: s.sgi,
        id: s.id,
        ul: s.ul,
        ndp: s.ndp,
        beamformed: s.beamformed,
        ..Sig::default()
    };
    let sig_syms = sig_to_symbols(
        &sig_bits(&sg),
        wi.sig_ncbps,
        wi.sig_ncol,
        wi.sig_nrow,
        w == W1,
    );
    let g = sym_scale(w);
    let mut sym_idx = 0;
    let mut tones = Vec::new();
    for (j, sb) in sig_syms.iter().enumerate() {
        tones.clear();
        tones.extend(
            sb.iter()
                .map(|&b| Complex32::new(if b != 0 { 1.0 } else { -1.0 }, 0.0)),
        );
        fill_symbol(&mut x, &wi.sig, &tones, sym_idx, pre == PRE_LONG && j == 1);
        sym_idx += 1;
        add_symbol(&mut out, &mut x, g, gi);
    }
    let nltf = ltf_count(sg.nsts);
    let lsp = ltf_spectrum(w);
    if pre == PRE_LONG {
        stf_spectrum(w, &mut x);
        tilt(&mut x, s.beam_tilt);
        let gs = stf_scale(w);
        fft_plan(n, true).process(&mut x);
        out.extend((0..n + gi).map(|i| x[(i + n - gi) % n] * gs));
        for _ in 0..nltf {
            let mut sp: Vec<Complex32> = lsp.iter().map(|&v| Complex32::new(v, 0.0)).collect();
            tilt(&mut sp, s.beam_tilt);
            add_symbol(&mut out, &mut sp, g, gi);
        }
        let pb = scrambler_seq(0x2B, wi.nsd);
        tones.clear();
        tones.extend(
            pb.iter()
                .map(|&b| Complex32::new(if b != 0 { 1.0 } else { -1.0 }, 0.0)),
        );
        fill_symbol(
            &mut x,
            std::slice::from_ref(&wi.data),
            &tones,
            sym_idx,
            false,
        );
        sym_idx += 1;
        tilt(&mut x, s.beam_tilt);
        add_symbol(&mut out, &mut x, g, gi);
    } else {
        for _ in 1..nltf {
            out.extend_from_slice(&l[n - gi..]);
            out.extend_from_slice(&l);
        }
    }
    let nsym = n_data_syms(s);
    if nsym == 0 {
        return out;
    }
    let m = mcs_info(s.mcs);
    let nb = m.nbpscs;
    let sgi_gi = if s.sgi { n / 8 } else { gi };
    let ncbps = wi.nsd * nb;
    let mut sym_bits: Vec<Vec<u8>> = Vec::new();
    if decodable(s) {
        let nd = data_bits_per_sym(w, s.mcs, 1);
        let nes = encoders(w, s.mcs, 1);
        let mut bits = vec![0u8; nsym * nd];
        for (i, &byte) in s.psdu.iter().enumerate() {
            for b in 0..8 {
                bits[8 + i * 8 + b] = byte >> b & 1;
            }
        }
        let seed = if s.seed != 0 { s.seed } else { 0x5D };
        let coded = if nes == 1 {
            let sc = scrambler_seq(seed, bits.len());
            bits.iter_mut().zip(&sc).for_each(|(b, c)| *b ^= c);
            let t = 8 + s.psdu.len() * 8;
            bits[t..t + 6].iter_mut().for_each(|b| *b = 0);
            encode_data(&bits, 1, m)
        } else {
            bits.truncate(nsym * nd - 6 * nes);
            let sc = scrambler_seq(seed, bits.len());
            bits.iter_mut().zip(&sc).for_each(|(b, c)| *b ^= c);
            encode_data(&bits, nes, m)
        };
        let blk = if m.rep { ncbps / 2 } else { ncbps };
        let mut at = 0;
        while at + blk <= coded.len() && sym_bits.len() < nsym {
            let mut raw = coded[at..at + blk].to_vec();
            if m.rep {
                raw.extend_from_within(..);
            }
            let mut il = vec![0u8; ncbps];
            for k in 0..ncbps {
                il[interleave_j(wi.ncol, wi.nrow * nb, ncbps, nb, k)] = raw[k];
            }
            sym_bits.push(il);
            at += blk;
        }
    }
    let fill = scrambler_seq(0x35, ncbps * 3);
    for j in 0..nsym {
        tones.clear();
        if let Some(sb) = sym_bits.get(j) {
            tones.extend((0..wi.nsd).map(|t| map_qam(&sb[t * nb..], nb)));
        } else {
            tones.extend((0..wi.nsd).map(|t| {
                let b2 = [
                    fill[(t * 2 + j) % fill.len()],
                    fill[(t * 2 + 1 + 3 * j) % fill.len()],
                ];
                map_qam(&b2, 2)
            }));
        }
        fill_symbol(
            &mut x,
            std::slice::from_ref(&wi.data),
            &tones,
            sym_idx,
            false,
        );
        sym_idx += 1;
        tilt(&mut x, s.beam_tilt);
        add_symbol(&mut out, &mut x, g, sgi_gi);
    }
    out
}
