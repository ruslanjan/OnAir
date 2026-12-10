// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn decimate_and_bytes() {
    let s: Vec<f32> = (0..100).map(|i| -(i as f32)).collect();
    let d = decimate_max(&s, 16);
    assert_eq!(d.len(), 15);
    assert_eq!(d[0], 0.0);
    assert_eq!(d[1], -7.0);
    assert_eq!(decimate_max(&s, 4096).len(), 100);
    let b = spectrum_bytes(&[0.0, -120.0, -60.0, f32::NAN], 16, 9, 100e6, 2e6);
    assert_eq!(b[0], 1);
    assert_eq!(u32::from_le_bytes([b[1], b[2], b[3], b[4]]), 9);
    assert_eq!(f32::from_le_bytes([b[5], b[6], b[7], b[8]]), 100e6);
    assert_eq!(&b[21..], &[255, 0, 128, 0]);
}

#[test]
fn controls_and_json() {
    let b = Bridge::new(default_devices(ModeId("fm")));
    assert!(b.set_frequency(-1.0).is_err());
    assert!(b.set_frequency(1e13).is_err());
    b.set_frequency(100e6).unwrap();
    assert!(b.set_mode("no such").is_err());
    assert_eq!(b.set_mode("AIS").unwrap(), ModeId("ais"));
    let n = mode_number(ModeId("ais")).unwrap();
    assert_eq!(b.set_mode(&n.to_string()).unwrap(), ModeId("ais"));
    b.control(Control::Start(Some(0))).unwrap();
    let c = b.take_controls(100);
    assert_eq!(c.len(), 4);
    assert_eq!(
        b.commands_for(&c[0]).len(),
        2,
        "frequency: centre and offset"
    );
    let cmds = b.commands_for(&c[3]);
    assert!(matches!(
        cmds[0],
        Command::SetSource(SourceKind::TestSignal(_))
    ));
    assert_eq!(b.device_index(), Some(0));
    // a mode change on the test radio changes its signal too
    let cmds = b.commands_for(&Control::Mode(ModeId("ais")));
    assert!(matches!(
        cmds[0],
        Command::SetSource(SourceKind::TestSignal(ModeId("ais")))
    ));
    let v: serde_json::Value = serde_json::from_str(&b.status_json()).unwrap();
    assert_eq!(v["wanted"], true);
    assert_eq!(v["deviceKind"], "test");
    let v: serde_json::Value = serde_json::from_str(&b.devices_json()).unwrap();
    assert_eq!(v[0]["selected"], true);
    let v: serde_json::Value = serde_json::from_str(&modes_json()).unwrap();
    assert_eq!(v[n]["id"], "ais");
    let mut seq = 0;
    let v: serde_json::Value = serde_json::from_str(&b.telemetry_json(&mut seq)).unwrap();
    assert_eq!(v["running"], false);
    let v: serde_json::Value = serde_json::from_str(&b.spectrum_json(64, &mut seq)).unwrap();
    assert_eq!(v["running"], false);
    let snap = Snapshot {
        running: true,
        mode: Some(ModeId("ais")),
        spectrum: vec![-50.0; 256],
        spectrum_seq: 3,
        center: 162e6,
        sample_rate: 2e6,
        ..Snapshot::default()
    };
    let d = Decode::new(ModeId("ais"), "ship").field("mmsi", 1);
    b.publish(Arc::new(snap), &[d], 1.0);
    let v: serde_json::Value = serde_json::from_str(&b.spectrum_json(64, &mut seq)).unwrap();
    assert_eq!((v["bins"].as_u64(), seq), (Some(64), 3));
    let v: serde_json::Value = serde_json::from_str(&b.telemetry_json(&mut seq)).unwrap();
    assert_eq!(v["mode"], "ais");
    let mut cur = 0;
    let mut out = Vec::new();
    b.events_since(&mut cur, 10, &mut out);
    assert_eq!(out.len(), 1);
    let v: serde_json::Value = serde_json::from_str(&out[0]).unwrap();
    assert_eq!(v["fields"]["mmsi"], "1");
    assert_eq!(v["freqHz"], 162e6);
    assert_eq!(b.events_total(), 1);
    assert!(metrics_ok(&b));
}

fn metrics_ok(b: &Bridge) -> bool {
    policy::metrics_text(&b.metrics()).contains("rusty_air_sdr_events_total 1\n")
}

#[test]
fn audio_hub() {
    let h = AudioHub::default();
    let ids: Vec<u64> = (0..4).map(|_| h.open(16000).unwrap()).collect();
    assert!(h.open(16000).is_none());
    h.close(ids[3]);
    let a = AudioBlock {
        rate: 48000,
        channels: 2,
        samples: vec![0.5; 4800 * 2],
    };
    h.push(&a);
    let b = h.read(ids[0]).unwrap();
    assert!((b.len() / 2).abs_diff(1600) <= 1, "{}", b.len());
    // one second at most
    for _ in 0..20 {
        h.push(&a);
    }
    assert_eq!(h.read(ids[1]).unwrap().len(), 16000 * 2);
    assert!(h.read(ids[3]).is_none());
    let nan = AudioBlock {
        rate: 8000,
        channels: 1,
        samples: vec![f32::NAN; 10],
    };
    h.push(&nan);
    assert_eq!(&h.read(ids[2]).unwrap()[..2], &[0x00, 0x40]);
}
