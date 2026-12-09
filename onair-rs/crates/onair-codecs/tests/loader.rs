// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The loader with the fake plug-in: working, missing, wrong ABI, load
//! error, the OS subfolder, shadowed copies and rescan.

mod common;

use onair_codecs::{Codecs, Status};
use onair_core::codec::SpeechCodecs;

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
    std::fs::write(dir.join(onair_codecs::file_name("ambe")), b"not a library").unwrap();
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
    let sub = a.join(onair_codecs::paths::os_subfolder());
    std::fs::create_dir_all(&sub).unwrap();
    let c = Codecs::with_dirs(vec![a.clone(), b.clone()]);
    assert_eq!(c.state("ysf").unwrap().status, Status::Missing);
    assert_eq!(c.state("ysf").unwrap().searched.len(), 4);
    // installed while running: found after a rescan, in the OS subfolder
    let used = common::put(common::fake(), &sub, "ysf");
    let ignored = common::put(common::fake(), &b, "ysf");
    assert!(!c.available("ysf"));
    c.rescan();
    let s = c.state("ysf").unwrap();
    assert_eq!(s.status, Status::Working);
    assert_eq!(s.path.as_deref(), Some(used.as_path()));
    assert_eq!(s.shadowed, vec![ignored]);
    let r = onair_codecs::report(&c);
    assert!(
        r.contains("ysf: working") && r.contains("ignored copy"),
        "{r}"
    );
    std::fs::remove_dir_all(a).ok();
    std::fs::remove_dir_all(b).ok();
}
