// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use crate::demod::BearerDemod;
use crate::generator::{BearerGen, GenConfig, Noise};
use crate::phy::*;
use onair_core::Complex32;

#[test]
fn tables_and_layouts() {
    assert_eq!(table_count(), 118);
    for b in &BEARERS {
        assert_eq!(b.mos, b.uw + b.ps + b.teo * b.blocks, "{}", b.name);
        let f = frame_layout(b);
        assert_eq!(f.pilot_pos.len(), b.ps);
        assert_eq!(f.data_pos.len(), b.teo * b.blocks);
        assert!((b.mos as f64 / f64::from(b.sym_rate) - 0.08).abs() < 1e-9);
    }
    for m in [Mod::Q4, Mod::Q16, Mod::Q32, Mod::Q64] {
        let c = constellation(m);
        let p: f32 = c.iter().map(|v| v.norm_sqr()).sum::<f32>() / c.len() as f32;
        assert!((p - 1.0).abs() < 0.01, "{m:?} {p}");
    }
}

#[test]
fn turbo_round_trip_every_table() {
    let mut noise = Noise::new(7);
    let mut dec = TurboDecoder::default();
    let mut tested = 0;
    let mut seed = 1u32;
    for fam in 0..12 {
        for st in 0..SUBTYPES as i32 {
            let Some(t) = table(fam, st) else { continue };
            tested += 1;
            let m = t.modulation();
            let input: Vec<u8> = (0..t.data_bytes())
                .map(|_| {
                    seed ^= seed << 13;
                    seed ^= seed >> 17;
                    seed ^= seed << 5;
                    seed as u8
                })
                .collect();
            let s = encode_block(t, &input);
            let mut llr = vec![0f32; t.symbols * t.bps];
            for (i, &v) in s.iter().enumerate() {
                soft_demap(m, v, 0.1, &mut llr[i * t.bps..(i + 1) * t.bps]);
            }
            assert_eq!(dec.decode(t, &llr, 2, None), input, "clean fam {fam} {}", subtype_name(st));
            // Es/N0 of the capacity at this rate plus 3 dB
            let rate = t.data_bits() as f64 / (t.symbols * t.bps) as f64;
            let esn0 = 10.0 * (2f64.powf(rate * t.bps as f64) - 1.0).log10() + 3.0;
            let nv = 10f64.powf(-esn0 / 10.0);
            for (i, &v) in s.iter().enumerate() {
                let y = v + Complex32::new(
                    (noise.gauss() * (nv / 2.0).sqrt()) as f32,
                    (noise.gauss() * (nv / 2.0).sqrt()) as f32,
                );
                soft_demap(m, y, nv as f32, &mut llr[i * t.bps..(i + 1) * t.bps]);
            }
            let out = dec.decode(t, &llr, 8, None);
            let err: u32 = out.iter().zip(&input).map(|(a, b)| (a ^ b).count_ones()).sum();
            assert_eq!(err, 0, "fam {fam} {} esn0 {esn0:.1}", subtype_name(st));
        }
    }
    assert_eq!(tested, 118);
}

/// C/N0 of the R subtype at BLER 1e-3 (TS 102 744-2-1 Annex B), dB-Hz.
pub fn nominal_cn0(bi: usize) -> f64 {
    [48.3, 51.5, 51.5, 55.0, 56.0, 59.5, 62.0, 64.5, 61.5, 59.0, 62.5, 65.0, 67.5][bi]
}

pub struct Res {
    pub frames: u64,
    pub ok: u64,
    pub bearer: i32,
    pub spot: i32,
    pub mcc: i32,
    pub cfo: f64,
    pub cn0: f64,
    pub lines: Vec<String>,
}

pub fn run_demod(bi: usize, cn0: f64, secs: f64, off: f64, ppm: f64, seed: u32, chunk: usize) -> Res {
    let b = &BEARERS[bi];
    let fs = (4.0 * f64::from(b.sym_rate)).max(100_000.0);
    let mut sig = crate::sig::TxSig::default();
    sig.spot_beam = 77;
    let mut g = BearerGen::new(GenConfig { fs, bearer: bi, offset_hz: off, clock_ppm: ppm, seed, sig, ..GenConfig::default() });
    let mut d = BearerDemod::new(fs, b.sym_rate).unwrap();
    let mut noise = Noise::new(u64::from(seed) * 113 + bi as u64);
    let sigma = (fs * 10f64.powf(-cn0 / 10.0) / 2.0).sqrt();
    let total = (fs * secs) as usize;
    let mut buf = vec![Complex32::default(); 20_000];
    let mut lines = Vec::new();
    let mut done = 0;
    while done < total {
        let n = (total - done).min(buf.len());
        let blk = &mut buf[..n];
        blk.fill(Complex32::default());
        g.generate(blk);
        noise.add(blk, sigma);
        for c in blk.chunks(chunk) {
            d.feed(c);
            lines.extend(d.take_lines());
        }
        done += n;
    }
    let s = d.status();
    Res {
        frames: s.frames,
        ok: s.blocks_ok,
        bearer: s.bearer,
        spot: s.sig.spot_beam,
        mcc: s.sig.plmns.first().map_or(0, |p| p.mcc),
        cfo: s.cfo_hz,
        cn0: s.cn0_dbhz,
        lines,
    }
}

#[test]
fn every_bearer_decodes() {
    for bi in 0..BEARERS.len() {
        let b = &BEARERS[bi];
        let r = run_demod(bi, nominal_cn0(bi) + 6.0, 1.2, 150.0, 2.0, bi as u32 + 1, 4096);
        eprintln!("{:<18} frames {} ok {} bearer {} spot {} cn0 {:.1} cfo {:.0}", b.name, r.frames, r.ok, r.bearer, r.spot, r.cn0, r.cfo);
        if b.family < 0 {
            assert!(r.frames >= 8, "{} structure", b.name);
            continue;
        }
        assert!(r.ok >= 8 && r.bearer == bi as i32 && r.spot == 77 && r.mcc == 901, "{}", b.name);
    }
}
