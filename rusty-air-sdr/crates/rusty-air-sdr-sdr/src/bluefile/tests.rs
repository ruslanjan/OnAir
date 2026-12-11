// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn tmp(name: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("rusty-air-sdr-sdr-blue-{}", std::process::id()));
    std::fs::create_dir_all(&d).unwrap();
    d.join(name)
}

fn header(big: bool, fmt: &[u8; 2], xdelta: f64, data_size: f64) -> Vec<u8> {
    let mut h = vec![0u8; 512];
    h[..4].copy_from_slice(b"BLUE");
    let rep = if big { b"IEEE" } else { b"EEEI" };
    h[4..8].copy_from_slice(rep);
    h[8..12].copy_from_slice(rep);
    put_u(&mut h[32..40], 512f64.to_bits(), big);
    put_u(&mut h[40..48], data_size.to_bits(), big);
    put_u(&mut h[48..52], 1000, big);
    h[52..54].copy_from_slice(fmt);
    put_u(&mut h[264..272], xdelta.to_bits(), big);
    put_u(&mut h[272..276], 1, big);
    h
}

#[test]
fn parse_known_header_and_errors() {
    let h = header(true, b"CI", 1.0 / 250_000.0, 4000.0);
    let i = parse(&h, &[], 512 + 3000).unwrap();
    assert!(i.head_big && i.data_big && i.complex);
    assert_eq!(i.format(), "CI");
    assert_eq!(i.atom_bytes(), 4);
    assert!((i.sample_rate - 250_000.0).abs() < 1e-6);
    // the header says 4000 bytes, the file holds 3000
    assert!(i.truncated);
    assert_eq!(i.samples, 750);
    assert_eq!(i.data_bytes, 3000);

    let h0 = header(false, b"SF", 0.001, 0.0);
    let i = parse(&h0, &[], 512 + 400).unwrap();
    assert!(i.size_from_file && !i.truncated);
    assert_eq!(i.samples, 100);

    let mut b = h0.clone();
    b[0] = b'X';
    assert!(parse(&b, &[], 0).is_err());
    let mut b = h0.clone();
    b[4..8].copy_from_slice(b"ABCD");
    assert!(parse(&b, &[], 0).is_err());
    let mut b = h0.clone();
    b[53] = b'Q';
    assert!(parse(&b, &[], 0).is_err());
    let mut b = h0.clone();
    b[52] = b'V';
    assert!(parse(&b, &[], 0).is_err());
    let mut b = h0.clone();
    put_u(&mut b[48..52], 3000, false);
    assert!(parse(&b, &[], 0).is_err());
    let mut b = h0.clone();
    put_u(&mut b[12..16], 1, false);
    assert!(parse(&b, &[], 0).is_err());
    assert!(parse(&h0[..100], &[], 0).is_err());
    // a frequency axis is not a rate
    let mut b = h0.clone();
    put_u(&mut b[272..276], 3, false);
    assert_eq!(parse(&b, &[], 0).unwrap().sample_rate, 0.0);
}

#[test]
fn keywords_give_rate_frequency_and_text() {
    let mut h = header(false, b"CF", 0.0, 0.0);
    put_u(&mut h[272..276], 0, false);
    let mut ext = Vec::new();
    let mut kw = |tag: &str, typ: u8, val: &[u8]| {
        let total = (8 + val.len() + tag.len() + 7) & !7;
        let o = ext.len();
        ext.resize(o + total, 0);
        put_u(&mut ext[o..o + 4], total as u64, false);
        put_u(&mut ext[o + 4..o + 6], (total - val.len()) as u64, false);
        ext[o + 6] = tag.len() as u8;
        ext[o + 7] = typ;
        ext[o + 8..o + 8 + val.len()].copy_from_slice(val);
        ext[o + 8 + val.len()..o + 8 + val.len() + tag.len()].copy_from_slice(tag.as_bytes());
    };
    kw("srate", b'L', &48_000i32.to_le_bytes());
    kw("CENTER_FREQ", b'D', &1.4204e9f64.to_le_bytes());
    kw("COMMENT", b'A', b"hydrogen line  ");
    kw("ODD", b'Z', b"xx");
    put_u(&mut h[28..32], ext.len() as u64, false);
    let i = parse(&h, &ext, 0).unwrap();
    assert_eq!(i.sample_rate, 48_000.0);
    assert_eq!(i.center_hz, 1.4204e9);
    assert_eq!(i.description, "hydrogen line");
    assert_eq!(i.keywords.len(), 3);
    assert_eq!(i.keywords[0], ("srate".to_owned(), "48000".to_owned()));
    // a damaged record stops the list but keeps what was read
    let mut d = ext.clone();
    let o = (8 + 4 + 5 + 7) & !7;
    put_u(&mut d[o..o + 4], 100_000, false);
    assert_eq!(parse_keywords(&d, false).len(), 1);
}

#[test]
fn write_and_read_back_each_kind() {
    let x: Vec<Complex32> = (0..1000)
        .map(|i| Complex32::from_polar(0.8, i as f32 * 0.05))
        .collect();
    for (kind, big, tol) in [
        (b'F', false, 0.0),
        (b'D', true, 1e-7),
        (b'I', true, 1e-4),
        (b'L', false, 1e-7),
        (b'B', false, 1e-2),
    ] {
        let p = tmp(&format!("k{}{}.blue", kind as char, big));
        let mut w = Writer::create(
            &p,
            WriteSpec {
                kind,
                big_endian: big,
                sample_rate: 2.0e6,
                center_hz: 433.92e6,
                description: "test".into(),
                ..WriteSpec::default()
            },
        )
        .unwrap();
        w.write(&x[..300]).unwrap();
        w.write(&x[300..]).unwrap();
        assert_eq!(w.samples(), 1000);
        w.close().unwrap();
        assert!(has_magic(&p));
        let mut r = Reader::open(&p).unwrap();
        let i = r.info().clone();
        assert_eq!(i.samples, 1000);
        assert!((i.sample_rate - 2.0e6).abs() < 1e-3);
        assert_eq!(i.center_hz, 433.92e6);
        assert_eq!(i.description, "test");
        assert!(!i.truncated && !i.size_from_file);
        let mut y = vec![Complex32::default(); 1500];
        assert_eq!(r.read(&mut y).unwrap(), 1000);
        assert_eq!(r.read(&mut y).unwrap(), 0);
        for (a, b) in x.iter().zip(&y) {
            assert!(
                (a - b).norm() <= tol * 2.0 + 1e-9,
                "{} {a} {b}",
                kind as char
            );
        }
        std::fs::remove_file(&p).ok();
    }
}

#[test]
fn real_and_unsigned_files() {
    let p = tmp("u8.tmp");
    let mut d = header(false, b"SO", 1.0 / 8000.0, 4.0);
    d.extend_from_slice(&[0, 128, 192, 255]);
    std::fs::write(&p, &d).unwrap();
    let mut r = Reader::open(&p).unwrap();
    let mut y = [Complex32::default(); 8];
    assert_eq!(r.read(&mut y).unwrap(), 4);
    let re: Vec<f32> = y[..4].iter().map(|c| c.re).collect();
    assert_eq!(re, [-1.0, 0.0, 0.5, 127.0 / 128.0]);
    assert!(y.iter().all(|c| c.im == 0.0));
    std::fs::remove_file(&p).ok();
    assert!(is_blue_extension("a/b.TMP") && is_blue_extension("x.bluefile"));
    assert!(!is_blue_extension("x.cf32") && !is_blue_extension("blue"));
}

#[test]
fn source_and_sink_through_the_driver_keys() {
    let p = tmp("drv.blue");
    let args = format!("path={},freq=100M,kind=I", p.display());
    let x: Vec<Complex32> = (0..64)
        .map(|i| Complex32::new(i as f32 / 64.0, -0.5))
        .collect();
    {
        let mut s = crate::open_sink("bluefile", &args, 1.0e6).unwrap();
        assert_eq!(s.write(&x).unwrap(), 64);
        s.finish().unwrap();
    }
    let mut src = crate::open("bluefile", &format!("path={},loop=on", p.display()), 0.0).unwrap();
    assert_eq!(src.sample_rate(), 1.0e6);
    assert_eq!(src.center_frequency(), 100e6);
    assert!(!src.is_realtime());
    let mut y = vec![Complex32::default(); 100];
    assert_eq!(src.read(&mut y).unwrap(), 64);
    // loop: the next read starts again
    assert_eq!(src.read(&mut y).unwrap(), 64);
    assert!((y[10].re - 10.0 / 64.0).abs() < 1e-4);
    let mut once = crate::open("bluefile", &format!("path={}", p.display()), 0.0).unwrap();
    assert_eq!(once.read(&mut y).unwrap(), 64);
    assert!(matches!(once.read(&mut y), Err(Error::EndOfStream)));
    std::fs::remove_file(&p).ok();
    assert!(crate::open("bluefile", "", 0.0).is_err());
    assert!(crate::open("bluefile", "path=/no/such/file.blue", 0.0).is_err());
}
