// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The loader with the fake plug-in: working, missing, wrong ABI, load
//! error, the OS subfolder, shadowed copies and rescan.

mod common;

use rusty_air_sdr_codecs::{Codecs, Status};
use rusty_air_sdr_core::codec::SpeechCodecs;

#[test]
fn working_missing_and_decode() {
    let dir = common::temp_dir("work");
    common::put(common::fake(), &dir, "ambe2");
    let c = Codecs::with_dirs(vec![dir.clone()]);
    let s = c.state("ambe2").unwrap();
    assert_eq!(s.status, Status::Working, "{}", s.line());
    assert_eq!(s.sample_rate, Some(8000));
    assert_eq!(c.state("imbe").unwrap().status, Status::Missing);
    assert!(c.available("ambe2") && !c.available("imbe"));
    assert!(c.decoder("imbe").is_none());
    let mut d = c.decoder("ambe2").unwrap();
    assert_eq!(d.sample_rate(), 8000);
    let pcm = d.decode(&[0u8; 12]);
    assert_eq!(pcm.len(), 160);
    // a 1 kHz tone with peak 100 x 12 bytes
    let peak = pcm.iter().map(|v| v.abs()).max().unwrap();
    assert!((1150..=1200).contains(&peak), "{peak}");
    assert!(d.decode(&[]).is_empty());
    // two decoders at once, each its own state
    let mut d2 = c.decoder("ambe2").unwrap();
    assert_eq!(d2.decode(&[1; 23]).len(), 160);
    drop(d);
    drop(d2);
    std::fs::remove_dir_all(dir).ok();
}

#[test]
fn wrong_abi_and_load_error() {
    let dir = common::temp_dir("bad");
    common::put(common::fake_wrong_abi(), &dir, "imbe");
    std::fs::write(dir.join(rusty_air_sdr_codecs::file_name("ambe")), b"not a library").unwrap();
    let c = Codecs::with_dirs(vec![dir.clone()]);
    let s = c.state("imbe").unwrap();
    assert_eq!(s.status, Status::WrongAbi(99));
    assert!(s.line().contains("wrong ABI"), "{}", s.line());
    let s = c.state("ambe").unwrap();
    assert!(matches!(s.status, Status::LoadError(_)), "{:?}", s.status);
    assert!(!c.available("imbe") && !c.available("ambe"));
    std::fs::remove_dir_all(dir).ok();
}

#[test]
fn os_subfolder_shadow_and_rescan() {
    let a = common::temp_dir("a");
    let b = common::temp_dir("b");
    let sub = a.join(rusty_air_sdr_codecs::paths::os_subfolder());
    std::fs::create_dir_all(&sub).unwrap();
    let c = Codecs::with_dirs(vec![a.clone(), b.clone()]);
    assert_eq!(c.state("ysf").unwrap().status, Status::Missing);
    // two folders, each with its OS subfolder, each with the new and the OnAir SDR file name
    assert_eq!(c.state("ysf").unwrap().searched.len(), 8);
    // installed while running: found after a rescan, in the OS subfolder
    let used = common::put(common::fake(), &sub, "ysf");
    let ignored = common::put(common::fake(), &b, "ysf");
    assert!(!c.available("ysf"));
    c.rescan();
    let s = c.state("ysf").unwrap();
    assert_eq!(s.status, Status::Working);
    assert_eq!(s.path.as_deref(), Some(used.as_path()));
    assert_eq!(s.shadowed, vec![ignored]);
    let r = rusty_air_sdr_codecs::report(&c);
    assert!(
        r.contains("ysf: working") && r.contains("ignored copy"),
        "{r}"
    );
    std::fs::remove_dir_all(a).ok();
    std::fs::remove_dir_all(b).ok();
}

/// The faults of a native plug-in (`RUSTYAIRSDR-FAKE:` frames of the fake) stay in
/// its helper process: this test process goes on, the codec is stopped and
/// says why, the other codecs work, and a new search starts it again.
#[test]
fn a_crash_abort_hang_or_rubbish_stops_only_that_codec() {
    let mut faults = vec![
        ("segv", "crashed"),
        ("abort", "crashed"),
        ("hang", "did not answer"),
        ("print", "standard output"),
    ];
    // the memory limit of the helper (limits.rs) is set on Linux only
    if cfg!(target_os = "linux") {
        faults.push(("eat", "crashed"));
    }
    for (fault, why) in faults {
        let dir = common::temp_dir(fault);
        common::put(common::fake(), &dir, "ambe2");
        common::put(common::fake(), &dir, "imbe");
        let c = Codecs::with_dirs(vec![dir.clone()]);
        let mut bad = c.decoder("ambe2").unwrap();
        let mut bad2 = c.decoder("ambe2").unwrap();
        let mut good = c.decoder("imbe").unwrap();
        assert_eq!(bad.decode(&[0; 12]).len(), 160);
        let t0 = std::time::Instant::now();
        assert!(
            bad.decode(format!("RUSTYAIRSDR-FAKE:{fault}").as_bytes())
                .is_empty()
        );
        // a hang costs the time limit once (1.5 s), never more
        assert!(t0.elapsed() < std::time::Duration::from_secs(8), "{fault}");
        let s = c.state("ambe2").unwrap();
        let Status::Stopped(text) = &s.status else {
            panic!("{fault}: {:?}", s.status);
        };
        assert!(
            text.contains(why) && text.contains("ambe2"),
            "{fault}: {text}"
        );
        assert!(s.line().contains("stopped"), "{}", s.line());
        // stopped: no sound, no new decoder, no wait
        let t0 = std::time::Instant::now();
        assert!(bad.decode(&[0; 12]).is_empty() && bad2.decode(&[0; 12]).is_empty());
        assert!(!c.available("ambe2") && c.decoder("ambe2").is_none());
        assert!(t0.elapsed() < std::time::Duration::from_millis(500));
        // the other plug-in has its own helper
        assert!(c.available("imbe"));
        assert_eq!(good.decode(&[0; 12]).len(), 160);
        // a new search starts a new helper; the old decoders stay silent
        c.rescan();
        assert_eq!(c.state("ambe2").unwrap().status, Status::Working);
        assert_eq!(c.decoder("ambe2").unwrap().decode(&[0; 12]).len(), 160);
        assert!(bad.decode(&[0; 12]).is_empty());
        drop((bad, bad2, good));
        std::fs::remove_dir_all(dir).ok();
    }
}

/// A sample count that cannot be true and frames over the size limit.
#[test]
fn malformed_output_and_input_are_bounded() {
    let dir = common::temp_dir("huge");
    common::put(common::fake(), &dir, "ysf");
    let c = Codecs::with_dirs(vec![dir.clone()]);
    let mut d = c.decoder("ysf").unwrap();
    // "I wrote 2^31 - 1 samples": at most the 16000 that the plug-in was told are believed
    assert_eq!(d.decode(b"RUSTYAIRSDR-FAKE:huge").len(), 16_000);
    // a frame of 1 MB is not sent
    assert!(d.decode(&vec![0; 1 << 20]).is_empty());
    assert_eq!(d.decode(&[0; 12]).len(), 160);
    assert_eq!(c.state("ysf").unwrap().status, Status::Working);
    // many decoders, opened and closed: the helper keeps a bounded number
    let many: Vec<_> = (0..300).map(|_| c.decoder("ysf")).collect();
    assert_eq!(many.iter().filter(|d| d.is_some()).count(), 255);
    drop(many);
    assert!(c.decoder("ysf").is_some());
    std::fs::remove_dir_all(dir).ok();
}
