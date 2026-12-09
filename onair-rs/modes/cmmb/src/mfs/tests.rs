// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn frame_roundtrip_and_remux() {
    let mut g = MfsGen::new();
    let mut r = MfsToTs::new();
    let mut out = Vec::new();
    for _ in 0..6 {
        let f = g.next_frame();
        assert!(parse_mf_header(&f).is_some());
        assert!(r.feed(&f, &mut out));
    }
    assert!(r.control_seen);
    assert_eq!(r.control, g.control);
    assert_eq!(r.stats[1].frames, 3);
    assert_eq!(r.stats[1].video_aus, 6);
    assert!(out.iter().all(|p| p[0] == 0x47));
    assert!(out.iter().any(|p| p[1] & 0x1F == 0 && p[2] == 0)); // PAT
    // junk is refused without a panic
    let mut j = g.next_frame();
    j[10] ^= 1;
    assert!(!r.feed(&j, &mut out));
    assert!(!r.feed(&[0, 0, 0, 1, 200], &mut out));
    assert!(!r.control.clone().parse(&[1, 2, 3]));
}

#[test]
fn helpers() {
    let a = adts(&[1, 2, 3], 6, 2);
    assert_eq!(a.len(), 10);
    assert_eq!(a[0], 0xFF);
    let rtp: Vec<&[u8]> = vec![&[0x7C, 0x85, 1, 2], &[0x7C, 0x05, 3]];
    assert_eq!(depacketize_h264(&rtp), vec![0, 0, 0, 1, 0x65, 1, 2, 3]);
    let b = mux_block(1, &[9, 9]);
    assert_eq!(mux_payloads(&b, 1), vec![&[9u8, 9][..]]);
    assert!(mux_payloads(&b, 0).is_empty());
}
