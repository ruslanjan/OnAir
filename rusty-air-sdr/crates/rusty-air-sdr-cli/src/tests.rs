// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn png_and_file_names() {
    assert_eq!(file_stem("noaa 19/ch A"), "noaa_19_ch_A");
    assert_eq!(file_stem(""), "image");
    let dir = std::env::temp_dir().join(format!("rusty-air-sdr-cli-png-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let mut saver = ImageSaver::new(Some(dir.clone()));
    let img = Arc::new(ImageOut {
        key: "a/b".into(),
        title: "t".into(),
        width: 3,
        height: 2,
        rgba: vec![200; 24],
        partial: false,
    });
    saver.save(std::slice::from_ref(&img));
    saver.save(&[img]);
    assert_eq!(saver.written, 1);
    let bytes = std::fs::read(dir.join("a_b.png")).unwrap();
    assert_eq!(&bytes[1..4], b"PNG");
    let bad = Arc::new(ImageOut {
        key: "bad".into(),
        width: 9,
        ..ImageOut::default()
    });
    saver.save(&[bad]);
    assert!(saver.error.is_some());
    std::fs::remove_dir_all(&dir).ok();
}

#[test]
fn host_port() {
    assert_eq!(
        parse_host_port("127.0.0.1:1234"),
        Some(("127.0.0.1".into(), 1234))
    );
    assert_eq!(parse_host_port("[::1]:1234"), Some(("::1".into(), 1234)));
    assert_eq!(parse_host_port("host"), None);
    assert_eq!(parse_host_port(":1234"), None);
    assert_eq!(parse_host_port("h:99999"), None);
}
