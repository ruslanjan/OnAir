// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// FY-2 S-VISSR (port of the S-VISSR parts of core/src/fygeo: fygeo_proto.cpp, fygeo_rx.cpp and
// fygeo_gen.cpp; the layout follows SatDump, GPL-3.0, see THIRD_PARTY.md).

use super::*;

#[test]
fn frame_layout_round_trip() {
    let mut l = Line::default();
    test_line(17, &mut l);
    let mut f = vec![0u8; FRAME_BYTES];
    pack(&mut f, 17, &l);
    let clear = f.clone();
    scramble(&mut f);
    assert_ne!(f, clear);
    descramble(&mut f);
    assert_eq!(f, clear);
    assert_eq!(line_counter(&f), 17);
    assert_eq!(spare_errors(&f).0, 0);
    let mut m = Line::default();
    unpack(&f, &mut m);
    for k in 0..4 {
        assert_eq!(m.ir[k], l.ir[k], "IR{}", k + 1);
    }
    for r in 0..4 {
        let want: Vec<u8> = l.vis[r].iter().map(|v| v & !3 | 2).collect();
        assert_eq!(m.vis[r], want);
    }
    // the preamble ends with the sync window
    let pre = preamble_bits();
    let w = pre[PREAMBLE - 64..]
        .iter()
        .fold(0u64, |a, &b| a << 1 | b as u64);
    assert_eq!(w, MARKER);
}

fn run(g: &mut SvissrGen, rx: &mut SvissrReceiver, sec: f64, block: usize) -> RxOutput {
    let mut out = RxOutput::default();
    let mut buf = vec![Complex32::default(); block];
    let mut left = (sec * RATE) as usize;
    while left > 0 {
        let n = left.min(block);
        g.generate(&mut buf[..n]);
        rx.process(&buf[..n], &mut out);
        left -= n;
    }
    rx.flush(&mut out);
    out
}

#[test]
fn clean_lines_exact() {
    let mut g = SvissrGen::new(RATE, 14.0, 12_000.0, 30.0, 3);
    g.set_lines(100, 8);
    let mut rx = SvissrReceiver::new(RATE);
    let out = run(&mut g, &mut rx, 3.0, 8192);
    assert!(rx.ok >= 3, "{}", rx.status().text);
    assert_eq!(rx.bad, 0, "{}", rx.status().text);
    let mut l = Line::default();
    let (w, ir1) = rx.picture(0).unwrap();
    let mut seen = 0;
    for line in 100..108 {
        test_line(line, &mut l);
        let row = &ir1[line * w..(line + 1) * w];
        if row.iter().all(|&v| v == 0) {
            continue;
        }
        seen += 1;
        assert_eq!(row, &l.ir[0][..], "line {line}");
    }
    assert!(seen >= 3);
    assert_eq!(out.decodes.len(), 1);
    assert!(out.decodes[0].summary.contains("FY-2 S-VISSR picture 1"));
    assert!(out.images.len() >= 5);
    assert!(out.images.iter().all(|i| i.is_valid()));
}

#[test]
fn noisy_lines_found() {
    // uncoded: at 7 dB the bit error ratio is about 1e-3 (NRZ-M doubles it), the frames are still found
    let mut g = SvissrGen::new(RATE, 7.0, -8000.0, -30.0, 4);
    let mut rx = SvissrReceiver::new(RATE);
    run(&mut g, &mut rx, 3.0, 4096);
    assert!(rx.ok >= 3, "{}", rx.status().text);
    assert!(rx.ber_pre < 0.01, "{}", rx.status().text);
    assert!(rx.line.is_some_and(|l| l < 8));
}

#[test]
fn block_sizes_agree() {
    let mut res = Vec::new();
    for block in [1usize, 37, 4096] {
        let mut g = SvissrGen::new(RATE, 12.0, 0.0, 0.0, 6);
        let mut rx = SvissrReceiver::new(RATE);
        let out = run(&mut g, &mut rx, 2.0, block);
        res.push((
            rx.ok,
            rx.line,
            out.decodes.len(),
            rx.picture(0).map(|p| p.1.to_vec()),
        ));
    }
    assert!(res[0].0 >= 2);
    assert_eq!(res[0], res[1]);
    assert_eq!(res[0], res[2]);
}

#[test]
fn junk_does_not_panic() {
    let mut rx = SvissrReceiver::new(RATE);
    let mut out = RxOutput::default();
    let mut r = Rng::new(9);
    let mut v: Vec<Complex32> = (0..300_000).map(|_| r.cgauss(1.0)).collect();
    v[3] = Complex32::new(f32::NAN, f32::INFINITY);
    rx.process(&v, &mut out);
    rx.process(&[], &mut out);
    rx.flush(&mut out);
    assert!(out.decodes.is_empty());
    let _ = rx.status();
}
