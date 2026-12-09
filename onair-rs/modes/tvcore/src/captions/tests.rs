// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
/// One caption with its time span (seconds of the presentation clock).
use super::*;

#[test]
fn pop_on_and_sei() {
    let mut d = CaptionDecoder::new();
    let mut pairs = vec![(0x14, 0x20), (0x14, 0x20), (0x14, 0x2E), (0x14, 0x2E)];
    for ch in b"HELLO WORLD".chunks(2) {
        pairs.push((ch[0], *ch.get(1).unwrap_or(&0)));
    }
    pairs.push((0x14, 0x2F));
    pairs.push((0x14, 0x2F));
    let tr = cc608_triplets(&pairs);
    let nal = cc_sei_nal(&tr);
    let back = cc_from_avc(&nal, false);
    assert_eq!(back, tr);
    for (k, t) in back.chunks(3).enumerate() {
        d.feed(t, k as f64 * 0.04);
    }
    assert_eq!(d.at(1.0), "HELLO WORLD");
    d.feed(&cc608_triplets(&[(0x14, 0x2C)]), 4.0);
    assert_eq!(d.at(4.5), "");
    assert_eq!(d.cues().len(), 1);
}

#[test]
fn caption_708_text() {
    let mut d = CaptionDecoder::new();
    // packet: header (seq 0, size code 3 = 6 bytes), service 1 block of 4: "Hi!" CR
    let pkt = [0x03u8, 0x24, b'H', b'i', b'!', 0x0D];
    let mut tr = vec![0xFF, pkt[0], pkt[1]];
    tr.extend_from_slice(&[0xFE, pkt[2], pkt[3], 0xFE, pkt[4], pkt[5]]);
    d.feed(&tr, 1.0);
    assert_eq!(d.cc708_packets(), 1);
    assert_eq!(d.cues()[0].text, "Hi!");
}
