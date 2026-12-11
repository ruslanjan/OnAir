// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use rusty_air_sdr_core::ModeId;

fn tuning(rate: f64) -> Tuning {
    Tuning {
        mode: ModeId("fm"),
        center: 100e6,
        offset: 25e3,
        source_rate: rate,
        channel_rate: 48e3,
        dc_shift: 0.0,
    }
}

fn tmp(name: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("rusty-air-sdr-iqrec-{}-{name}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    d
}

fn feed(tap: &mut Box<dyn Tap>, t: &Tuning, n: usize, blocks: usize) {
    let x: Vec<Complex32> = (0..n)
        .map(|i| Complex32::new((i as f32 * 0.1).cos() * 0.5, 0.25))
        .collect();
    let mut ctx = TapCtx::default();
    for _ in 0..blocks {
        tap.event(
            &TapEvent::Iq {
                samples: &x,
                tuning: t,
            },
            &mut ctx,
        );
        tap.event(
            &TapEvent::ChannelIq {
                samples: &x[..n / 10],
                tuning: t,
            },
            &mut ctx,
        );
    }
}

#[test]
fn record_and_read_back_sigmf() {
    let d = tmp("a");
    let p = d.join("rec.cs8");
    let mut r = IqRecorder::new();
    let mut tap = r.tap();
    let o = IqRecOptions {
        description: "fm".into(),
        hw: "test".into(),
        ..Default::default()
    };
    r.start(&p, o).unwrap();
    let t = tuning(1e6);
    feed(&mut tap, &t, 10_000, 50);
    std::thread::sleep(Duration::from_millis(50));
    r.stop();
    let s = r.stats();
    assert_eq!(s.error, "");
    assert!((s.seconds - 0.5).abs() < 1e-9, "{s:?}");
    // B7: only the SigMF pair, no .cs8 beside it
    assert!(!p.exists());
    let p = d.join("rec.sigmf-data");
    assert_eq!(s.path, p);
    assert_eq!(std::fs::metadata(&p).unwrap().len(), 500_000 * 2);
    let meta = std::fs::read_to_string(d.join("rec.sigmf-meta")).unwrap();
    let m = rusty_air_sdr_source::sigmf::parse_meta(&meta).unwrap();
    assert_eq!(m.format, IqFormat::Cs8);
    assert_eq!(m.rate, Some(1e6));
    assert_eq!(m.center, Some(100e6));
    let v: serde_json::Value = serde_json::from_str(&meta).unwrap();
    assert_eq!(v["global"]["core:hw"], "test");
    assert_eq!(v["annotations"][0]["core:sample_count"], 500_000);
    assert!(v["global"].get("core:dataset").is_none());
    // the IQ reads back
    let raw = std::fs::read(&p).unwrap();
    let mut out = vec![Complex32::default(); 2];
    IqFormat::Cs8.decode(&raw[..4], &mut out);
    assert!((out[0].re - 0.5).abs() < 0.01 && (out[0].im - 0.25).abs() < 0.01);
    std::fs::remove_dir_all(d).ok();
}

#[test]
fn channel_point_and_cap() {
    let d = tmp("b");
    let p = d.join("ch.cf32");
    let mut r = IqRecorder::new();
    let mut tap = r.tap();
    let o = IqRecOptions {
        format: IqFormat::CF32,
        point: IqTapPoint::Channel,
        sigmf: false,
        max_bytes: 8 * 2500,
        ..Default::default()
    };
    r.start(&p, o).unwrap();
    feed(&mut tap, &tuning(1e6), 10_000, 10); // 10 x 1000 channel samples
    std::thread::sleep(Duration::from_millis(50));
    r.stop();
    let s = r.stats();
    assert!(s.cap_reached);
    assert_eq!(s.rate, 48e3);
    assert_eq!(s.center, 100.025e6);
    assert_eq!(std::fs::metadata(&p).unwrap().len(), 8 * 2500);
    assert!(!d.join("ch.sigmf-meta").exists());
    std::fs::remove_dir_all(d).ok();
}

#[test]
fn rate_change_ends() {
    let d = tmp("c");
    let p = d.join("x.cs16");
    let mut r = IqRecorder::new();
    let mut tap = r.tap();
    r.start(
        &p,
        IqRecOptions {
            format: IqFormat::CI16,
            sigmf: false,
            ..Default::default()
        },
    )
    .unwrap();
    feed(&mut tap, &tuning(1e6), 100, 2);
    feed(&mut tap, &tuning(2e6), 100, 2);
    std::thread::sleep(Duration::from_millis(50));
    r.stop();
    assert!(r.stats().error.contains("rate"));
    assert_eq!(std::fs::metadata(&p).unwrap().len(), 4 * 200);
    std::fs::remove_dir_all(d).ok();
}

#[test]
fn names_and_patterns() {
    let t = Utc::from_unix(1_791_530_130); // 2026-10-09 07:15:30
    assert_eq!(
        iq_file_name("dvb", 554e6, 10e6, IqFormat::Cs8, "", t),
        "rusty_air_sdr_dvb_554.000MHz_10Msps_20261009-071530.cs8"
    );
    assert_eq!(
        iq_file_name(
            "fm",
            100e6,
            2.4e6,
            IqFormat::CF32,
            "{mode}-{freq}MHz-{rate}Msps {date}/{x}",
            t
        ),
        "fm-100.000MHz-2.4Msps 20261009_{x}.cf32"
    );
    assert_eq!(
        expand_pattern("{khz}{utctime}", "", 7_074_000.0, 0.0, t),
        "7074071530Z"
    );
    assert_eq!(expand_pattern("..{", "", 0.0, 0.0, t), "{");
}

/// B7: a meta file beside a raw file names it; no second data file is made.
#[test]
fn sigmf_beside_raw_makes_no_second_file() {
    let d = tmp("b7");
    std::fs::create_dir_all(&d).unwrap();
    let raw = d.join("clip.cs8");
    std::fs::write(&raw, [0u8; 64]).unwrap();
    let info = SigmfInfo {
        format: Some(IqFormat::Cs8),
        rate: 1e6,
        ..Default::default()
    };
    let meta = write_sigmf_beside(&raw, info).unwrap();
    assert_eq!(meta, d.join("clip.sigmf-meta"));
    assert!(!d.join("clip.sigmf-data").exists());
    let m = rusty_air_sdr_source::sigmf::parse_meta(&std::fs::read_to_string(&meta).unwrap()).unwrap();
    assert_eq!(m.dataset.as_deref(), Some("clip.cs8"));
    assert_eq!(rusty_air_sdr_source::sigmf::find_data(&meta, &m).unwrap(), raw);
    assert_eq!(data_path(&raw, true), d.join("clip.sigmf-data"));
    assert_eq!(data_path(&raw, false), raw);
    std::fs::remove_dir_all(d).ok();
}
