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
            assert_eq!(
                dec.decode(t, &llr, 2, None),
                input,
                "clean fam {fam} {}",
                subtype_name(st)
            );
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
            let err: u32 = out
                .iter()
                .zip(&input)
                .map(|(a, b)| (a ^ b).count_ones())
                .sum();
            assert_eq!(err, 0, "fam {fam} {} esn0 {esn0:.1}", subtype_name(st));
        }
    }
    assert_eq!(tested, 118);
}

/// C/N0 of the R subtype at BLER 1e-3 (TS 102 744-2-1 Annex B), dB-Hz.
pub fn nominal_cn0(bi: usize) -> f64 {
    [
        48.3, 51.5, 51.5, 55.0, 56.0, 59.5, 62.0, 64.5, 61.5, 59.0, 62.5, 65.0, 67.5,
    ][bi]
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

pub fn run_demod(
    bi: usize,
    cn0: f64,
    secs: f64,
    off: f64,
    ppm: f64,
    seed: u32,
    chunk: usize,
) -> Res {
    let b = &BEARERS[bi];
    let fs = (4.0 * f64::from(b.sym_rate)).max(100_000.0);
    let sig = crate::sig::TxSig {
        spot_beam: 77,
        ..Default::default()
    };
    let mut g = BearerGen::new(GenConfig {
        fs,
        bearer: bi,
        offset_hz: off,
        clock_ppm: ppm,
        seed,
        sig,
        ..GenConfig::default()
    });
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
        let r = run_demod(
            bi,
            nominal_cn0(bi) + 6.0,
            1.2,
            150.0,
            2.0,
            bi as u32 + 1,
            4096,
        );
        eprintln!(
            "{:<18} frames {} ok {} bearer {} spot {} cn0 {:.1} cfo {:.0}",
            b.name, r.frames, r.ok, r.bearer, r.spot, r.cn0, r.cfo
        );
        if b.family < 0 {
            assert!(r.frames >= 8, "{} structure", b.name);
            continue;
        }
        assert!(
            r.ok >= 8 && r.bearer == bi as i32 && r.spot == 77 && r.mcc == 901,
            "{}",
            b.name
        );
    }
}

pub fn run_rx(
    carriers: &[crate::generator::SynthCarrier],
    cn0: f64,
    secs: f64,
    chunk: usize,
) -> (
    crate::rx::BganReceiver,
    Vec<onair_core::Decode>,
    Vec<onair_core::TableOut>,
) {
    use onair_core::{Receiver, RxOutput};
    let mut synth = crate::generator::BganSynth::new(crate::RATE, cn0, carriers, 9);
    let mut rx = crate::rx::BganReceiver::new();
    rx.set_tuning(1545.5e6, 0.0);
    let mut buf = vec![Complex32::default(); 100_000];
    let mut out = RxOutput::default();
    let mut decodes = Vec::new();
    let mut tables = Vec::new();
    let total = (crate::RATE * secs) as usize;
    let mut done = 0;
    while done < total {
        let n = (total - done).min(buf.len());
        synth.fill(&mut buf[..n]);
        for c in buf[..n].chunks(chunk) {
            out.clear();
            rx.process(c, &mut out);
            decodes.append(&mut out.decodes);
            if !out.tables.is_empty() {
                tables = std::mem::take(&mut out.tables);
            }
        }
        done += n;
    }
    (rx, decodes, tables)
}

#[test]
fn receiver_finds_and_decodes_five_carriers() {
    let t0 = std::time::Instant::now();
    let (rx, decodes, tables) = run_rx(&crate::generator::DEFAULT_CARRIERS, 72.0, 8.0, 50_000);
    eprintln!("{:.1} s", t0.elapsed().as_secs_f64());
    let rows = rx.rows();
    for r in &rows {
        eprintln!(
            "{:.4} MHz w {:.0} kind {} {} {} state {} cn0 {:.1} spot {} beam {} plmn {} sat {} load {:.0}%",
            r.freq_hz / 1e6,
            r.width_hz,
            r.kind,
            r.bearer,
            r.subtype,
            r.state,
            r.cn0_dbhz,
            r.spot_beam,
            r.beam_type,
            r.plmn,
            r.satellite,
            r.load * 100.0
        );
    }
    for d in decodes.iter().take(12) {
        eprintln!("{} {:?}", d.summary, d.fields);
    }
    eprintln!(
        "{} decodes; status {}",
        decodes.len(),
        onair_core::Receiver::status(&rx).text
    );
    for t in &tables {
        eprintln!("table {} {:?}", t.key, t.rows);
    }
    let decoded = rows.iter().filter(|r| r.kind == 1 && r.state == 2).count();
    assert!(decoded >= 5, "decoded {decoded}");
    let expect = [
        ("F80T0.25Q-1B", 0, 0),
        ("F80T1Q-4B", 12, 1),
        ("F80T1X-4B", 77, 2),
        ("F80T4.5X-8B", 112, 2),
        ("FR80T5X16-9B", 113, 2),
    ];
    for (b, spot, beam) in expect {
        assert!(
            rows.iter()
                .any(|r| r.bearer == b && r.spot_beam == spot && r.beam_type == beam),
            "{b}"
        );
    }
    assert!(rows.iter().all(|r| r.plmn == "901-11" || r.kind != 1));
    assert!(!decodes.is_empty() && decodes.len() < 200);
    assert!(tables.iter().any(|t| t.key == "beams" && t.rows.len() >= 5));
    assert!(onair_core::Receiver::status(&rx).locked);
}

#[test]
#[ignore]
fn sweep_sensitivity() {
    for bi in [0usize, 2, 3, 4, 8, 10, 12] {
        let mut found = 0.0;
        let mut c = nominal_cn0(bi) - 3.0;
        while c <= nominal_cn0(bi) + 8.0 {
            let r = run_demod(bi, c, 3.0, 300.0, 3.0, 11, 4096);
            let dec = r.lines.iter().filter(|l| l.starts_with("bulletin")).count() as u64;
            if r.frames >= 30 && dec * 10 >= r.frames * 9 {
                found = c;
                break;
            }
            c += 0.5;
        }
        eprintln!(
            "{:<18} nominal {:.1} decodes from {:.1}",
            BEARERS[bi].name,
            nominal_cn0(bi),
            found
        );
    }
}

fn bulletins(r: &Res) -> u64 {
    r.lines.iter().filter(|l| l.starts_with("bulletin")).count() as u64
}

#[test]
fn sensitivity_at_the_annex_b_figure() {
    // AWGN at the C/N0 TS 102 744-2-1 Annex B gives for BLER 1e-3 (R subtype, an ideal modem):
    // at least 85 % of the frames give their bulletin board (acquisition included)
    for bi in [0usize, 2, 8, 12] {
        let r = run_demod(bi, nominal_cn0(bi), 2.5, 300.0, 3.0, 11, 4096);
        let b = bulletins(&r);
        assert!(
            r.frames >= 28 && b * 100 >= r.frames * 85,
            "{} {b}/{}",
            BEARERS[bi].name,
            r.frames
        );
    }
}

#[test]
fn frequency_offsets() {
    // inside the comb's reach, and a large one (moved by the mixer ahead of the matched filter)
    for (bi, off) in [
        (0usize, -2500.0),
        (0, 2500.0),
        (2, 1500.0),
        (2, -4000.0),
        (10, -2500.0),
        (10, 4500.0),
    ] {
        let r = run_demod(bi, nominal_cn0(bi) + 4.0, 1.5, off, 0.0, 5, 4096);
        assert!(
            bulletins(&r) >= 12 && (r.cfo - off).abs() < 50.0,
            "{} {off}: {} cfo {:.0}",
            BEARERS[bi].name,
            bulletins(&r),
            r.cfo
        );
    }
}

#[test]
fn clock_offsets() {
    for (bi, ppm) in [
        (0usize, 50.0),
        (2, -50.0),
        (4, 20.0),
        (8, 50.0),
        (12, -20.0),
        (12, 50.0),
    ] {
        let r = run_demod(bi, nominal_cn0(bi) + 4.0, 3.0, 0.0, ppm, 21, 4096);
        let b = bulletins(&r);
        assert!(b >= 24, "{} {ppm} ppm: {b}/{}", BEARERS[bi].name, r.frames);
    }
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let a = run_demod(2, 58.0, 1.0, 400.0, 5.0, 3, 4096);
    let b = run_demod(2, 58.0, 1.0, 400.0, 5.0, 3, 37);
    let c = run_demod(2, 58.0, 1.0, 400.0, 5.0, 3, 1);
    assert!(a.lines.len() >= 10);
    assert_eq!(a.lines, b.lines);
    assert_eq!(a.lines, c.lines);
}

#[test]
fn receiver_block_sizes_give_the_same_decodes() {
    use crate::generator::SynthCarrier;
    let one: [SynthCarrier; 1] = [(0, 8, 110_000.0, 5, 0)];
    let summaries = |chunk| {
        let (_, d, _) = run_rx(&one, 64.0, 4.0, chunk);
        d.into_iter()
            .map(|d| (d.summary, d.fields))
            .collect::<Vec<_>>()
    };
    let a = summaries(4096);
    assert!(!a.is_empty());
    assert_eq!(a, summaries(37));
    assert_eq!(a, summaries(1));
}

#[test]
fn bad_input_does_not_panic() {
    use onair_core::{Receiver, RxOutput};
    let mut rx = crate::rx::BganReceiver::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut noise = Noise::new(3);
    let mut v: Vec<Complex32> = (0..3_000_000)
        .map(|_| Complex32::new(noise.gauss() as f32, noise.gauss() as f32))
        .collect();
    for i in (0..v.len()).step_by(977) {
        v[i] = Complex32::new(f32::NAN, f32::INFINITY);
    }
    for i in (5..v.len()).step_by(1301) {
        v[i] = Complex32::new(1e30, -1e30);
    }
    for c in v.chunks(65536) {
        rx.process(c, &mut out);
    }
    let _ = rx.status();
    rx.reset();
    for p in rx.params() {
        let _ = rx.set_param(&p.key, "garbage");
    }
    assert!(rx.set_param("max_carriers", "0").is_err());
    let mut d = BearerDemod::new(200_000.0, 33600).unwrap();
    d.feed(&v[..500_000]);
    d.feed(&[]);
    assert!(BearerDemod::new(50_000.0, 33600).is_none());
    assert!(BearerDemod::new(f64::NAN, 33600).is_none());
    // a strong carrier made only of noise-free random symbols
    let big = vec![Complex32::new(1e6, 1e6); 100_000];
    d.feed(&big);
}

#[test]
fn signalling_round_trip() {
    use crate::sig::*;
    let tx = TxSig::default();
    let mut s = CarrierSig::default();
    let mut lines = Vec::new();
    let b0 = build_block(&tx, 1234, 0, 120);
    assert!(block_looks_valid(&b0));
    assert_eq!(parse_block(&b0, &mut s, &mut lines), BlockKind::Good);
    assert_eq!(
        (s.rnc, s.frame_no, s.spot_beam, s.beam_type),
        (7, 1234, 42, 2)
    );
    assert_eq!(s.plmns[0].text(), "901-11");
    assert_eq!(s.sats[0].id, 3);
    assert!((s.sats[0].lon_deg - 24.9).abs() < 1e-9);
    assert_eq!(s.utc, Some([2026, 11, 9, 12, 20, 30, 0]));
    assert!((s.primaries[&42].mhz - 1545.0).abs() < 1e-9);
    assert!((s.return_mhz - 1645.0).abs() < 1e-9);
    assert_eq!(
        (
            s.sched_reserved_sum,
            s.sched_slots_sum,
            s.connections_listed
        ),
        (3, 8, 3)
    );
    assert_eq!(lines.len(), 1);
    assert!(
        lines[0].starts_with("bulletin rnc 7 frame 1234 bearer 1 spot 42"),
        "{}",
        lines[0]
    );
    // a connection PDU is counted, not read
    let b1 = build_block(&tx, 1, 1, 120);
    assert_eq!(parse_block(&b1, &mut s, &mut lines), BlockKind::Good);
    assert_eq!(s.connection_pdus, 1);
    // one bit wrong: the CRC fails
    let mut bad = b0.clone();
    bad[10] ^= 4;
    assert!(!block_looks_valid(&bad));
    assert_eq!(parse_block(&bad, &mut s, &mut lines), BlockKind::Bad);
    assert_eq!(parse_block(&[0; 40], &mut s, &mut lines), BlockKind::Empty);
    // a ForwardBearerCodeRate AVP in a type-7 SDU
    let mut body = vec![0x80 | 0x40 | 7, 2, 0x92, 0x0F, 0xB2, 0x01];
    body.insert(0, 0x80 | 0x40 | 0x08 | 1);
    body.insert(1, 6);
    body.truncate(2);
    body.extend_from_slice(&[7 << 3 | 3, 0x92, 0x0F, 0xB2, 0x01]);
    body[1] = (body.len() - 2) as u8;
    let c = crc_x25(&body);
    body.extend_from_slice(&[(c & 255) as u8, (c >> 8) as u8]);
    let mut s2 = CarrierSig::default();
    assert_eq!(parse_block(&body, &mut s2, &mut lines), BlockKind::Good);
    assert!(s2.have_next_code);
    assert_eq!(&s2.next_code_rate[..4], &[7, 7, 7, 10]);
    assert_eq!(&s2.next_code_mod16[..4], &[false, false, false, true]);
    // random octets never panic
    let mut n = Noise::new(9);
    for len in 0..300 {
        let d: Vec<u8> = (0..len)
            .map(|_| (n.gauss() * 1000.0) as i64 as u8)
            .collect();
        let _ = parse_block(&d, &mut s2, &mut lines);
        let _ = block_looks_valid(&d);
    }
}

/// A filtered OQPSK carrier at the GMR-2 forward rate (no framing: only its spectrum lines count).
fn add_oqpsk(out: &mut [Complex32], fs: f64, offset: f64, amp: f64, start: usize, bits: &[f32]) {
    use std::f64::consts::PI;
    let rs = 270_833.33 / 2.0;
    let dt = rs / fs;
    let p = |x: f64| {
        if x.abs() < 8.0 {
            let c = (PI * x / 16.0).cos();
            c * c
                * if x.abs() < 1e-6 {
                    1.0
                } else {
                    (PI * x).sin() / (PI * x)
                }
        } else {
            0.0
        }
    };
    for (n, o) in out.iter_mut().enumerate() {
        let t = (start + n) as f64 * dt;
        let k0 = t.floor() as i64;
        let (mut i, mut q) = (0.0, 0.0);
        for k in k0 - 8..=k0 + 8 {
            if k < 0 || (k as usize) * 2 + 1 >= bits.len() {
                continue;
            }
            let x = t - k as f64;
            i += p(x) * f64::from(bits[k as usize * 2]);
            q += p(x - 0.5) * f64::from(bits[k as usize * 2 + 1]);
        }
        let ph = 2.0 * PI * offset * (start + n) as f64 / fs;
        *o += Complex32::new(
            (amp * (ph.cos() * i - ph.sin() * q)) as f32,
            (amp * (ph.sin() * i + ph.cos() * q)) as f32,
        );
    }
}

#[test]
fn gmr2_carrier_is_told_apart() {
    use onair_core::{Receiver, RxOutput};
    let fs = crate::RATE;
    let mut rx = crate::rx::BganReceiver::new();
    rx.set_tuning(1540e6, 0.0);
    let mut noise = Noise::new(5);
    let secs = 9.0;
    let mut nb = Noise::new(77);
    let bits: Vec<f32> = (0..(secs * 140_000.0) as usize * 2 + 64)
        .map(|_| if nb.gauss() > 0.0 { 1.0 } else { -1.0 })
        .collect();
    let chunk = 100_000;
    let mut buf = vec![Complex32::default(); chunk];
    let mut out = RxOutput::default();
    for i in 0..(secs * fs) as usize / chunk {
        buf.fill(Complex32::default());
        add_oqpsk(&mut buf, fs, 100_000.0, 0.05, i * chunk, &bits);
        noise.add(&mut buf, 0.002);
        out.clear();
        rx.process(&buf, &mut out);
    }
    let rows = rx.rows();
    for r in &rows {
        eprintln!(
            "gmr: {:.4} MHz width {:.0} kind {} state {}",
            r.freq_hz / 1e6,
            r.width_hz,
            r.kind,
            r.state
        );
    }
    assert!(
        rows.iter().any(|r| r.kind == 2),
        "GMR-2 class carrier not identified"
    );
    assert!(rx.status().text.contains("GMR-2"));
}
