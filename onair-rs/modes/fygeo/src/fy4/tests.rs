// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// FengYun-4 LRIT (FY-4A: DVB-S2 QPSK 2/5 at 90 ksym/s; FY-4B: QPSK 8/9 at 120 ksym/s) and FY-4A
// HRIT-II/III (QPSK 5/6 at 1 Msym/s): port of the FY-4 parts of core/src/fygeo (fygeo_proto.cpp,
// fygeo_rx.cpp, fygeo_gen.cpp; the layouts follow SatDump, GPL-3.0, see THIRD_PARTY.md).

use super::*;

#[test]
fn headers_and_names() {
    let mut h = test_image_headers(3, 12, 1, "FY-4A");
    h.has_key = true;
    h.key = 0;
    h.data_bits = 800;
    let b = build_headers(&h);
    let mut p = parse_headers(&b).unwrap();
    assert_eq!(p.header_length as usize, b.len());
    p.header_length = 0;
    assert_eq!(p, h);
    let n = parse_name(&h.annotation).unwrap();
    assert_eq!(
        (n.sat.as_str(), n.region.as_str(), n.channel.as_str()),
        ("FY-4A", "DISK", "C012")
    );
    assert_eq!(utc_text(n.start_sec), "2026-11-01 12:03Z");
    assert_eq!(utc_text(header_time(&h).unwrap()), "2026-11-01 12:03Z");
    assert!(parse_name("FY4A_x").is_none());
    assert!(parse_headers(&b[..10]).is_none());
}

#[test]
fn ts_round_trip() {
    let mut cadu = ASM.to_be_bytes().to_vec();
    cadu.extend((0..1020).map(|i| i as u8));
    let mut ts = Vec::new();
    let mut cc = 0;
    for _ in 0..3 {
        cadu_to_ts(&cadu, PID, &mut cc, &mut ts);
    }
    let mut x = TsCadus::default();
    let mut out = Vec::new();
    for p in ts.chunks(188) {
        x.push(p.try_into().unwrap(), &mut out);
    }
    // the last one waits for the next start
    assert_eq!(out.len(), 2);
    assert!(out.iter().all(|c| c == &cadu));
    assert_eq!(x.pid_list()[0].0, PID);
}

fn run(g: &mut Fy4Gen, rx: &mut Fy4Receiver, sec: f64, block: usize) -> RxOutput {
    let mut out = RxOutput::default();
    let mut buf = vec![Complex32::default(); block];
    let mut left = (sec * rx.rate) as usize;
    while left > 0 {
        let n = left.min(block);
        g.generate(&mut buf[..n]);
        rx.process(&buf[..n], &mut out);
        left -= n;
    }
    rx.flush(&mut out);
    out
}

fn check(rx: &Fy4Receiver, out: &RxOutput, sat: &str) {
    for ch in [2usize, 12] {
        let want = test_picture(ch);
        let p = rx
            .products()
            .find(|p| p.complete && p.name.contains(&format!("C{ch:02}")))
            .unwrap_or_else(|| panic!("no channel {ch} picture: {}", rx.status().text));
        assert_eq!((p.w, p.h), (TEST_W, TEST_H * TEST_SEGS));
        assert!(p.name.starts_with(sat), "{}", p.name);
        for i in 0..p.pix.len() {
            assert_eq!(p.pix[i], (want[i] >> 4) as u8, "C{ch} pixel {i}");
        }
    }
    assert!(
        out.text
            .iter()
            .any(|t| t.text.contains("synthetic FengYun-4"))
    );
    assert!(out.images.iter().any(|i| i.is_valid() && !i.partial));
}

#[test]
fn fy4a_lrit() {
    let mut g = Fy4Gen::new(Link::Fy4aLrit, LRIT_RATE, 1.5, 2000.0, 20.0, 2, 2);
    let mut rx = Fy4Receiver::new(Link::Fy4aLrit);
    let out = run(&mut g, &mut rx, 9.0, 16384);
    check(&rx, &out, "FY-4A");
}

#[test]
fn fy4b_lrit() {
    let mut g = Fy4Gen::new(Link::Fy4bLrit, LRIT_RATE, 8.0, -1500.0, -20.0, 3, 2);
    let mut rx = Fy4Receiver::new(Link::Fy4aLrit);
    rx.set_param("satellite", "FY-4B").unwrap();
    let out = run(&mut g, &mut rx, 6.0, 4096);
    check(&rx, &out, "FY-4B");
}

#[test]
fn fy4a_hrit() {
    let mut g = Fy4Gen::new(Link::Fy4aHrit, HRIT_RATE, 7.0, 10_000.0, 30.0, 4, 2);
    let mut rx = Fy4Receiver::new(Link::Fy4aHrit);
    let out = run(&mut g, &mut rx, 1.5, 4096);
    check(&rx, &out, "FY-4A");
}

#[test]
fn block_sizes_agree() {
    let mut res = Vec::new();
    for block in [1usize, 37, 4096] {
        let mut g = Fy4Gen::new(Link::Fy4aHrit, HRIT_RATE, 12.0, 0.0, 0.0, 5, 2);
        let mut rx = Fy4Receiver::new(Link::Fy4aHrit);
        let out = run(&mut g, &mut rx, 1.0, block);
        let mut s: Vec<String> = out.decodes.iter().map(|d| d.summary.clone()).collect();
        s.sort();
        assert!(s.len() >= 3, "{s:?} {}", rx.status().text);
        res.push(s);
    }
    assert_eq!(res[0], res[1]);
    assert_eq!(res[0], res[2]);
}

#[test]
fn junk_does_not_panic() {
    let mut rx = Fy4Receiver::new(Link::Fy4aLrit);
    let mut out = RxOutput::default();
    let mut r = crate::util::Rng::new(3);
    let mut v: Vec<Complex32> = (0..200_000).map(|_| r.cgauss(1.0)).collect();
    v[7] = Complex32::new(f32::NAN, f32::INFINITY);
    rx.process(&v, &mut out);
    rx.process(&[], &mut out);
    rx.flush(&mut out);
    let _ = rx.status();
    // damaged files
    rx.file(
        &[0, 0, 16, 0, 0, 0, 0, 40, 0, 0, 0, 0, 0, 0, 1, 0],
        1,
        1,
        true,
    );
    rx.file(&[], 1, 1, true);
    let mut f = build_headers(&test_image_headers(0, 2, 0, "FY-4A"));
    f.extend_from_slice(&[0xFF, 0x4F, 0xFF, 0x51, 1, 2, 3]);
    rx.file(&f, 1, 1, false);
}
