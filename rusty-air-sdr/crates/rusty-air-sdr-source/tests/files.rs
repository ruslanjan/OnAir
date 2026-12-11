// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! IQ files: round trips through IqWriter + IqFileSource, WAV, SigMF, loop and end.

use rusty_air_sdr_core::{Complex32, Error, Generator, ModeId, ModeInfo, Source, SourceKind};
use rusty_air_sdr_source::{FileOptions, IqFileSource, IqFormat, IqWriter, open, wav, write_sigmf_meta};
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, Ordering};

fn tmp_dir() -> PathBuf {
    static N: AtomicU32 = AtomicU32::new(0);
    let d = std::env::temp_dir().join(format!(
        "rusty-air-sdr-source-test-{}-{}",
        std::process::id(),
        N.fetch_add(1, Ordering::Relaxed)
    ));
    std::fs::create_dir_all(&d).unwrap();
    d
}

fn signal(n: usize) -> Vec<Complex32> {
    (0..n)
        .map(|i| {
            let p = i as f32 * 0.05;
            Complex32::new(0.8 * p.cos(), 0.8 * p.sin())
        })
        .collect()
}

fn read_all(src: &mut dyn Source, chunk: usize) -> Vec<Complex32> {
    let mut all = Vec::new();
    let mut buf = vec![Complex32::default(); chunk];
    loop {
        match src.read(&mut buf) {
            Ok(n) => all.extend_from_slice(&buf[..n]),
            Err(Error::EndOfStream) => break,
            Err(e) => panic!("read failed: {e}"),
        }
    }
    all
}

fn tolerance(f: IqFormat) -> f32 {
    match f {
        IqFormat::Cu8 | IqFormat::Cs8 => 1.0 / 127.0,
        IqFormat::Ci16 { .. } | IqFormat::Cu16 { .. } => 1e-4,
        IqFormat::Cf32 { .. } => 0.0,
    }
}

fn assert_close(a: &[Complex32], b: &[Complex32], tol: f32) {
    assert_eq!(a.len(), b.len());
    for (i, (x, y)) in a.iter().zip(b).enumerate() {
        assert!((x - y).norm() <= tol * 1.5, "sample {i}: {x} vs {y}");
    }
}

#[test]
fn round_trip_every_raw_format() {
    let d = tmp_dir();
    let sig = signal(10_007);
    for (ext, fmt) in [
        ("cu8", IqFormat::Cu8),
        ("cs8", IqFormat::Cs8),
        ("cs16", IqFormat::CI16),
        ("ci16", IqFormat::CI16),
        ("cu16", IqFormat::CU16),
        ("cf32", IqFormat::CF32),
        ("fc32", IqFormat::CF32),
    ] {
        let p = d.join(format!("rt_250ksps_100MHz.{ext}"));
        let mut w = IqWriter::create(&p, fmt).unwrap();
        w.write(&sig[..5000]).unwrap();
        w.write(&sig[5000..]).unwrap();
        w.finish().unwrap();
        let mut src = IqFileSource::open(&p, &FileOptions::default()).unwrap();
        assert_eq!(src.info().format, fmt, "{ext}");
        assert_eq!(src.sample_rate(), 250e3, "{ext}");
        assert_eq!(src.center_frequency(), 100e6, "{ext}");
        assert!(!src.is_realtime());
        assert_eq!(src.info().total_samples(), Some(sig.len() as u64));
        // odd chunk size: reads cross the buffer edges
        let got = read_all(&mut src, 999);
        assert_close(&got, &sig, tolerance(fmt));
        assert!(src.describe().contains(fmt.name()));
    }
    std::fs::remove_dir_all(d).ok();
}

#[test]
fn big_endian_encode_decode() {
    let sig = signal(100);
    for fmt in [
        IqFormat::Ci16 { big_endian: true },
        IqFormat::Cu16 { big_endian: true },
        IqFormat::Cf32 { big_endian: true },
    ] {
        let mut b = Vec::new();
        fmt.encode(&sig, &mut b);
        let mut out = vec![Complex32::default(); 100];
        assert_eq!(fmt.decode(&b, &mut out), 100);
        assert_close(&out, &sig, tolerance(fmt));
    }
}

#[test]
fn partial_last_sample_is_dropped() {
    let d = tmp_dir();
    let p = d.join("part.cf32");
    let mut w = IqWriter::create(&p, IqFormat::CF32).unwrap();
    w.write(&signal(10)).unwrap();
    let mut f = w.finish().unwrap().into_inner().unwrap();
    std::io::Write::write_all(&mut f, &[1, 2, 3, 4, 5]).unwrap();
    drop(f);
    let opts = FileOptions {
        rate: Some(1e6),
        ..FileOptions::default()
    };
    let mut src = IqFileSource::open(&p, &opts).unwrap();
    assert_eq!(read_all(&mut src, 3).len(), 10);
    // looped: the part is not carried into the next pass
    let mut src = IqFileSource::open(
        &p,
        &FileOptions {
            looped: true,
            ..opts
        },
    )
    .unwrap();
    let mut buf = vec![Complex32::default(); 7];
    let mut total = Vec::new();
    for _ in 0..10 {
        let n = src.read(&mut buf).unwrap();
        total.extend_from_slice(&buf[..n]);
    }
    let sig = signal(10);
    for (i, s) in total.iter().enumerate() {
        assert_eq!(*s, sig[i % 10]);
    }
    std::fs::remove_dir_all(d).ok();
}

#[test]
fn loop_and_end_of_stream() {
    let d = tmp_dir();
    let p = d.join("loop_1Msps.cs8");
    let mut w = IqWriter::create(&p, IqFormat::Cs8).unwrap();
    w.write(&signal(100)).unwrap();
    w.finish().unwrap();

    let mut src = IqFileSource::open(&p, &FileOptions::default()).unwrap();
    let mut buf = vec![Complex32::default(); 64];
    assert_eq!(src.read(&mut buf).unwrap(), 64);
    assert_eq!(src.read(&mut buf).unwrap(), 36);
    assert!(matches!(src.read(&mut buf), Err(Error::EndOfStream)));
    assert!(matches!(src.read(&mut buf), Err(Error::EndOfStream)));
    assert_eq!(src.read(&mut []).unwrap(), 0);

    let mut src = IqFileSource::open(
        &p,
        &FileOptions {
            looped: true,
            ..FileOptions::default()
        },
    )
    .unwrap();
    let mut total = 0;
    for _ in 0..100 {
        total += src.read(&mut buf).unwrap();
    }
    assert!(total >= 6000);

    // an empty file: end at once, or an error (not a hang) when looped
    let e = d.join("empty_1Msps.cu8");
    std::fs::write(&e, b"").unwrap();
    let mut src = IqFileSource::open(&e, &FileOptions::default()).unwrap();
    assert!(matches!(src.read(&mut buf), Err(Error::EndOfStream)));
    let mut src = IqFileSource::open(
        &e,
        &FileOptions {
            looped: true,
            ..FileOptions::default()
        },
    )
    .unwrap();
    assert!(matches!(src.read(&mut buf), Err(Error::Format(_))));
    std::fs::remove_dir_all(d).ok();
}

#[test]
fn open_errors() {
    let d = tmp_dir();
    // no rate anywhere
    let p = d.join("norate.cu8");
    std::fs::write(&p, [0u8; 10]).unwrap();
    assert!(matches!(
        IqFileSource::open(&p, &FileOptions::default()),
        Err(Error::Format(_))
    ));
    assert!(
        IqFileSource::open(
            &p,
            &FileOptions {
                rate: Some(1e6),
                ..FileOptions::default()
            }
        )
        .is_ok()
    );
    // unknown extension
    let p = d.join("x_1Msps.bin");
    std::fs::write(&p, [0u8; 10]).unwrap();
    assert!(matches!(
        IqFileSource::open(&p, &FileOptions::default()),
        Err(Error::Unsupported(_))
    ));
    let o = FileOptions {
        format: Some(IqFormat::Cs8),
        ..FileOptions::default()
    };
    assert_eq!(
        IqFileSource::open(&p, &o).unwrap().info().format,
        IqFormat::Cs8
    );
    // missing file
    assert!(IqFileSource::open(d.join("gone_1Msps.cu8"), &FileOptions::default()).is_err());
    assert!(IqFileSource::open(d.join("gone.sigmf-meta"), &FileOptions::default()).is_err());
    // junk WAV
    let p = d.join("junk.wav");
    std::fs::write(&p, b"RIFF\x10\0\0\0WAVEjunk").unwrap();
    assert!(IqFileSource::open(&p, &FileOptions::default()).is_err());
    std::fs::remove_dir_all(d).ok();
}

fn write_wav(
    path: &std::path::Path,
    fmt: IqFormat,
    rate: u32,
    center: Option<u32>,
    sig: &[Complex32],
) {
    let mut bytes = wav::header(fmt, rate, sig.len() as u64, center).unwrap();
    fmt.encode(sig, &mut bytes);
    // a trailing chunk after the data (some writers add LIST)
    bytes.extend_from_slice(b"LIST\x04\0\0\0abcd");
    std::fs::write(path, bytes).unwrap();
}

#[test]
fn wav_files() {
    let d = tmp_dir();
    let sig = signal(3001);
    for fmt in [IqFormat::CI16, IqFormat::CF32, IqFormat::Cu8] {
        let p = d.join("SDRSharp_20240101_120000Z_145500000Hz_IQ.wav");
        write_wav(&p, fmt, 192_000, Some(100_000_000), &sig);
        let mut src = IqFileSource::open(&p, &FileOptions::default()).unwrap();
        assert_eq!(src.info().format, fmt);
        assert_eq!(src.sample_rate(), 192_000.0);
        // auxi wins over the name
        assert_eq!(src.center_frequency(), 100e6);
        let got = read_all(&mut src, 512);
        assert_close(&got, &sig, tolerance(fmt));
    }
    // no auxi: the name's frequency
    let p = d.join("baseband_145500000Hz_12-00-00_01-01-2024.wav");
    write_wav(&p, IqFormat::CI16, 48_000, None, &sig);
    let src = IqFileSource::open(&p, &FileOptions::default()).unwrap();
    assert_eq!(src.center_frequency(), 145.5e6);
    // a WAV under another name is found by its magic
    let p2 = d.join("rec.iq");
    std::fs::copy(&p, &p2).unwrap();
    assert_eq!(
        IqFileSource::open(&p2, &FileOptions::default())
            .unwrap()
            .sample_rate(),
        48_000.0
    );
    // the caller's centre and rate win
    let o = FileOptions {
        center: Some(1e6),
        rate: Some(96e3),
        ..FileOptions::default()
    };
    let src = IqFileSource::open(&p, &o).unwrap();
    assert_eq!(src.center_frequency(), 1e6);
    assert_eq!(src.sample_rate(), 96e3);
    std::fs::remove_dir_all(d).ok();
}

#[test]
fn sigmf_files() {
    let d = tmp_dir();
    let sig = signal(2000);
    let data = d.join("rec.sigmf-data");
    let meta = d.join("rec.sigmf-meta");
    let fmt = IqFormat::CI16;
    let mut w = IqWriter::create(&data, fmt).unwrap();
    w.write(&sig).unwrap();
    w.finish().unwrap();
    write_sigmf_meta(&meta, fmt, 2.048e6, Some(1090e6), Some("ADS-B")).unwrap();
    for p in [&meta, &data] {
        let mut src = IqFileSource::open(p, &FileOptions::default()).unwrap();
        assert_eq!(src.sample_rate(), 2.048e6);
        assert_eq!(src.center_frequency(), 1090e6);
        assert_eq!(src.info().description.as_deref(), Some("ADS-B"));
        let got = read_all(&mut src, 333);
        assert_close(&got, &sig, tolerance(fmt));
    }
    // header, sample_start, trailing bytes and big endian, data under another name
    let other = d.join("samples.bin");
    let mut bytes = vec![0xAAu8; 8];
    let be = IqFormat::Cf32 { big_endian: true };
    be.encode(&sig, &mut bytes);
    bytes.extend_from_slice(&[0x55; 16]);
    std::fs::write(&other, bytes).unwrap();
    let meta2 = d.join("two.sigmf-meta");
    std::fs::write(
        &meta2,
        r#"{"global":{"core:datatype":"cf32_be","core:sample_rate":48000,"core:header_bytes":8,
            "core:trailing_bytes":16,"core:dataset":"samples.bin"},
           "captures":[{"core:sample_start":100,"core:frequency":162.0e6}],"annotations":[]}"#,
    )
    .unwrap();
    let mut src = IqFileSource::open(&meta2, &FileOptions::default()).unwrap();
    assert_eq!(src.info().format, be);
    let got = read_all(&mut src, 4096);
    assert_eq!(got, sig[100..].to_vec());
    // meta without data, data without meta
    std::fs::write(
        d.join("lonely.sigmf-meta"),
        r#"{"global":{"core:datatype":"cu8"}}"#,
    )
    .unwrap();
    assert!(IqFileSource::open(d.join("lonely.sigmf-meta"), &FileOptions::default()).is_err());
    std::fs::write(d.join("orphan.sigmf-data"), [0u8; 4]).unwrap();
    assert!(IqFileSource::open(d.join("orphan.sigmf-data"), &FileOptions::default()).is_err());
    std::fs::remove_dir_all(d).ok();
}

const AIS: ModeInfo = ModeInfo {
    id: ModeId("ais"),
    name: "AIS",
    group: "Maritime",
    blurb: "",
    default_frequency: 162e6,
    sample_rate: 96_000.0,
    source_rate: 2.4e6,
    bandwidth: 50e3,
    band_center: 0.0,
    audio: false,
    keys: "",
};

struct Ramp(f32);
impl Generator for Ramp {
    fn mode(&self) -> ModeId {
        AIS.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for s in out {
            self.0 += 1.0;
            *s = Complex32::new(self.0, 0.0);
        }
    }
}

#[test]
fn open_by_kind() {
    let make = |m: ModeId| -> rusty_air_sdr_core::Result<(Box<dyn Generator>, ModeInfo)> {
        if m != AIS.id {
            return Err(Error::Unsupported(format!("unknown mode {m}")));
        }
        Ok((Box::new(Ramp(0.0)), AIS))
    };
    assert!(open(&SourceKind::TestSignal(ModeId("nope")), &make).is_err());
    let mut s = open(&SourceKind::TestSignal(AIS.id), &make).unwrap();
    assert_eq!(s.sample_rate(), AIS.sample_rate);
    assert_eq!(s.center_frequency(), 162e6);
    let mut b = [Complex32::default(); 3];
    assert_eq!(s.read(&mut b).unwrap(), 3);
    assert_eq!(b[2].re, 3.0);

    let d = tmp_dir();
    let p = d.join("k.cu8");
    IqWriter::create(&p, IqFormat::Cu8)
        .unwrap()
        .write(&signal(10))
        .unwrap();
    let kind = SourceKind::File {
        path: p.to_string_lossy().into_owned(),
        rate: Some(1e6),
        center: Some(5e6),
        looped: false,
    };
    let s = open(&kind, &make).unwrap();
    assert_eq!(s.center_frequency(), 5e6);
    std::fs::remove_dir_all(d).ok();

    let kind = SourceKind::RtlTcp {
        host: "127.0.0.1".into(),
        port: 1,
    };
    assert!(open(&kind, &make).is_err());
}

#[test]
fn random_bytes_never_panic() {
    let d = tmp_dir();
    let mut x: u64 = 12345;
    for (i, ext) in ["wav", "sigmf-meta", "cu8", "cf32", "cu16"]
        .iter()
        .enumerate()
    {
        for len in [0usize, 1, 7, 12, 44, 100, 4099] {
            let bytes: Vec<u8> = (0..len)
                .map(|k| {
                    x ^= x << 13;
                    x ^= x >> 7;
                    x ^= x << 17;
                    if k < 4 && i == 0 { b"RIFF"[k] } else { x as u8 }
                })
                .collect();
            let p = d.join(format!("r{len}_1Msps.{ext}"));
            std::fs::write(&p, &bytes).unwrap();
            if let Ok(mut s) = IqFileSource::open(
                &p,
                &FileOptions {
                    looped: true,
                    ..FileOptions::default()
                },
            ) {
                let mut b = vec![Complex32::default(); 100];
                for _ in 0..5 {
                    let _ = s.read(&mut b);
                }
            }
        }
    }
    std::fs::remove_dir_all(d).ok();
}
