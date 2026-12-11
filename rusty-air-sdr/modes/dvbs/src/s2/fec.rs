// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-S2 FEC frame coding: BBFRAME bytes <-> XFECFRAME symbols (BB scrambling, BCH, LDPC, bit interleaver,
//! mapping; and the reverse with the max-log demapper and the layered min-sum decoder).

use super::bch::Bch;
use super::ldpc::{LdpcWork, ldpc_for};
use super::phy::{self, Dims};
use rusty_air_sdr_core::Complex32;
use std::sync::{Arc, Mutex, OnceLock};

/// The BCH code of a frame size and t (built once).
pub fn bch_for(short: bool, t: usize) -> Option<Arc<Bch>> {
    static CACHE: OnceLock<Mutex<Vec<(bool, usize, Arc<Bch>)>>> = OnceLock::new();
    let c = CACHE.get_or_init(|| Mutex::new(Vec::new()));
    if let Ok(g) = c.lock()
        && let Some(e) = g.iter().find(|e| e.0 == short && e.1 == t)
    {
        return Some(e.2.clone());
    }
    let b = Arc::new(Bch::new(short, t)?);
    if let Ok(mut g) = c.lock() {
        g.push((short, t, b.clone()));
    }
    Some(b)
}

/// A BBFRAME (`kbch / 8` bytes: the 10 header bytes, the data field and padding, not yet scrambled) to the symbols of
/// its XFECFRAME (before PL framing).
pub fn encode_frame(bb: &[u8], d: &Dims, out: &mut Vec<Complex32>) -> bool {
    out.clear();
    let (Some(ldpc), Some(bch)) = (ldpc_for(d.short, d.rate), bch_for(d.short, d.t)) else {
        return false;
    };
    let nb = d.kbch / 8;
    let mut bytes = vec![0u8; nb];
    let m = bb.len().min(nb);
    bytes[..m].copy_from_slice(&bb[..m]);
    phy::bb_scramble_bytes(&mut bytes);
    let mut bits = vec![0u8; d.nldpc];
    for i in 0..d.kbch {
        bits[i] = (bytes[i / 8] >> (7 - (i % 8))) & 1;
    }
    if !bch.encode(&mut bits[..d.kldpc], d.kbch) {
        return false;
    }
    ldpc.encode(&mut bits);
    let mut il = Vec::new();
    phy::bit_interleave(&bits, d.modulation, d.rate, &mut il);
    phy::map_bits(&il, d.modulation, d.rate, out);
    true
}

/// Result of decoding one frame.
#[derive(Clone, Debug, Default)]
pub struct FrameDecode {
    /// The descrambled BBFRAME (`kbch / 8` bytes) when LDPC and BCH succeeded.
    pub bb: Option<Vec<u8>>,
    pub iterations: usize,
    pub bch_corrected: i32,
    /// Bit errors of the hard decisions before LDPC (counted against the corrected word), when it decoded.
    pub raw_errors: usize,
}

/// Work buffers of a decoder thread.
#[derive(Default)]
pub struct DecodeWork {
    llr: Vec<f32>,
    de: Vec<f32>,
    hard: Vec<u8>,
    ldpc: LdpcWork,
}

/// Decodes the data symbols of one XFECFRAME. `sigma2`: noise variance per real dimension.
pub fn decode_frame(
    sym: &[Complex32],
    d: &Dims,
    sigma2: f32,
    max_iter: usize,
    w: &mut DecodeWork,
) -> FrameDecode {
    let mut r = FrameDecode::default();
    if sym.len() < d.xfec_symbols {
        return r;
    }
    let (Some(ldpc), Some(bch)) = (ldpc_for(d.short, d.rate), bch_for(d.short, d.t)) else {
        return r;
    };
    phy::demap(
        &sym[..d.xfec_symbols],
        d.modulation,
        d.rate,
        sigma2,
        &mut w.llr,
    );
    phy::bit_deinterleave_llr(&w.llr, d.modulation, d.rate, &mut w.de);
    let alpha = phy::ldpc_alpha(d.modulation, d.rate, d.short);
    let it = ldpc.decode(&w.de, max_iter, alpha, &mut w.hard, &mut w.ldpc);
    let Some(it) = it else {
        r.iterations = max_iter;
        return r;
    };
    r.iterations = it;
    r.raw_errors =
        w.de.iter()
            .zip(&w.hard)
            .filter(|(l, h)| (**l < 0.0) != (**h == 1))
            .count();
    let fixed = bch.decode(&mut w.hard[..d.kldpc]);
    if fixed < 0 {
        return r;
    }
    r.bch_corrected = fixed;
    let mut bytes = vec![0u8; d.kbch / 8];
    for (i, b) in bytes.iter_mut().enumerate() {
        let mut v = 0u8;
        for k in 0..8 {
            v = (v << 1) | (w.hard[8 * i + k] & 1);
        }
        *b = v;
    }
    phy::bb_scramble_bytes(&mut bytes);
    r.bb = Some(bytes);
    r
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trip_all_modcods() {
        let mut w = DecodeWork::default();
        for mc in 1..=28u8 {
            for short in [false, true] {
                let (m, r) = phy::modcod_split(mc).unwrap();
                let Some(d) = Dims::new(m, r, short) else {
                    continue;
                };
                let bb: Vec<u8> = (0..d.kbch / 8)
                    .map(|i| (i * 31 + mc as usize) as u8)
                    .collect();
                let mut s = Vec::new();
                assert!(encode_frame(&bb, &d, &mut s));
                assert_eq!(s.len(), d.xfec_symbols);
                let res = decode_frame(&s, &d, 0.01, 30, &mut w);
                assert_eq!(res.bb.as_deref(), Some(&bb[..]), "{}", d.name());
            }
        }
    }

    /// FEC alone on an AWGN channel: frames decoded per MODCOD at a given Es/N0.
    #[test]
    #[ignore]
    fn awgn_fec_only() {
        let mut w = DecodeWork::default();
        let mut noise = crate::signal::Noise::new(5);
        for (m, r, short, es) in [
            (0, 0, false, -1.65f64),
            (0, 0, true, -1.4),
            (0, 0, true, -0.6),
            (0, 2, false, 0.4),
            (0, 4, false, 2.93),
            (1, 4, false, 6.2),
        ] {
            let d = Dims::new(m, r, short).unwrap();
            let var = 10f64.powf(-es / 10.0) as f32;
            let mut ok = 0;
            for f in 0..30 {
                let bb: Vec<u8> = (0..d.kbch / 8).map(|i| (i * 31 + f) as u8).collect();
                let mut s = Vec::new();
                encode_frame(&bb, &d, &mut s);
                for x in &mut s {
                    *x += noise.complex(var);
                }
                if decode_frame(&s, &d, var / 2.0, 40, &mut w).bb.as_deref() == Some(&bb[..]) {
                    ok += 1;
                }
            }
            println!("FEC {} {es} dB: {ok}/30", d.name());
        }
        // speed at a comfortable Es/N0
        let d = Dims::new(0, 5, false).unwrap();
        let var = 10f64.powf(-12.0 / 10.0) as f32;
        let bb: Vec<u8> = (0..d.kbch / 8).map(|i| (i * 31) as u8).collect();
        let mut s = Vec::new();
        encode_frame(&bb, &d, &mut s);
        for x in &mut s {
            *x += noise.complex(var);
        }
        let t = std::time::Instant::now();
        let mut it = 0;
        for _ in 0..100 {
            let r = decode_frame(&s, &d, var / 2.0, 40, &mut w);
            assert!(r.bb.is_some());
            it += r.iterations;
        }
        println!(
            "FEC speed QPSK 2/3 at 12 dB: {:.2} ms per frame, {} iterations",
            t.elapsed().as_secs_f64() * 10.0,
            it / 100
        );
    }
}
