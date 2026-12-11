// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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
    use rusty_air_sdr_core::{Receiver, RxOutput};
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
pub(super) fn add_oqpsk(
    out: &mut [Complex32],
    fs: f64,
    offset: f64,
    amp: f64,
    start: usize,
    bits: &[f32],
) {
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
    use rusty_air_sdr_core::{Receiver, RxOutput};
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
