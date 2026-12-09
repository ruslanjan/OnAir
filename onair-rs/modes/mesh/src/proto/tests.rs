// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn node() -> MtNode {
    MtNode {
        num: 0x2a123456,
        long_name: "Test Base",
        short_name: "TB",
        hw: 4,
        lat: 54.6872,
        lon: 25.2797,
        alt: 112.0,
    }
}

#[test]
fn meshtastic_round_trip() {
    let k = Keys::new();
    let n = node();
    let text = meshtastic_data(1, b"hello mesh", 0);
    let p = meshtastic_packet(
        n.num,
        0xFFFF_FFFF,
        77,
        3,
        3,
        "LongFast",
        &tables::DEFAULT_PSK,
        &text,
    );
    let r = k.decode_meshtastic(&p);
    assert!(r.ok && r.decrypted, "{r:?}");
    assert_eq!(r.channel, "LongFast");
    assert_eq!(r.messages.len(), 1);
    assert_eq!(r.messages[0].text, "hello mesh");
    let pos = meshtastic_packet(
        n.num,
        0xFFFF_FFFF,
        78,
        3,
        3,
        "LongFast",
        &tables::DEFAULT_PSK,
        &meshtastic_data(3, &mt_position(&n, 1_791_360_000), 0),
    );
    let r = k.decode_meshtastic(&pos);
    let (la, lo) = r.position.unwrap();
    assert!((la - 54.6872).abs() < 1e-5 && (lo - 25.2797).abs() < 1e-5);
    let ni = meshtastic_packet(
        n.num,
        0xFFFF_FFFF,
        79,
        3,
        3,
        "LongFast",
        &tables::DEFAULT_PSK,
        &meshtastic_data(4, &mt_user(&n), 0),
    );
    let r = k.decode_meshtastic(&ni);
    assert_eq!(r.nodes[0].long_name, "Test Base");
    // a user channel
    let mut k2 = Keys::new();
    let key = [7u8; 16];
    let pk = meshtastic_packet(n.num, 0xFFFF_FFFF, 80, 3, 3, "Secret", &key, &text);
    assert!(!k2.decode_meshtastic(&pk).decrypted);
    assert!(k2.add_meshtastic("Secret", "BwcHBwcHBwcHBwcHBwcHBw=="));
    assert!(k2.decode_meshtastic(&pk).decrypted);
}

#[test]
fn meshcore_round_trip() {
    let k = Keys::new();
    let adv = meshcore_advert(11, "Base One", 54.68, 25.28, false, 1_791_360_000);
    let r = k.decode_meshcore(&adv);
    assert!(r.ok, "{r:?}");
    assert_eq!(r.kind, "ADVERT");
    assert_eq!(r.nodes[0].long_name, "Base One");
    assert_eq!(r.nodes[0].signature_ok, Some(true));
    assert!(r.position.is_some());
    let mut bad = adv.clone();
    bad[50] ^= 1;
    assert_eq!(k.decode_meshcore(&bad).nodes[0].signature_ok, Some(false));
    let g = meshcore_group_text(
        &MESHCORE_PUBLIC,
        "Base One",
        1_791_360_000,
        "hi all",
        &[0x12],
    );
    let r = k.decode_meshcore(&g);
    assert!(r.decrypted, "{r:?}");
    assert_eq!(r.messages[0].text, "hi all");
    assert_eq!(r.messages[0].from, "Base One");
    // hashtag channel
    let h = meshcore_group_text(&hashtag_secret("#test"), "X", 1, "tag", &[]);
    assert!(!k.decode_meshcore(&h).decrypted);
    let mut k2 = Keys::new();
    assert!(k2.add_meshcore("#test", ""));
    assert_eq!(k2.decode_meshcore(&h).messages[0].text, "tag");
}

#[test]
fn aprs_meshcom_lorawan() {
    let r = decode_lora_aprs(&lora_aprs_frame(
        "LY1AB-7>APLRT1,WIDE1-1:!5441.23N/02516.78E>Tracker",
    ));
    assert!(r.ok, "{r:?}");
    let (la, lo) = r.position.unwrap();
    assert!((la - 54.6872).abs() < 1e-3 && (lo - 25.2797).abs() < 1e-3);
    let r = decode_meshcom(&meshcom_frame(
        b':',
        0x1234,
        "LY1MC-1",
        "*",
        "Hello MeshCom",
    ));
    assert!(r.ok, "{r:?}");
    assert_eq!(r.messages[0].text, "Hello MeshCom");
    let r = decode_meshcom(&meshcom_frame(
        b'!',
        0x1235,
        "LY1MC-1",
        "*",
        "5441.23N/02516.78E#/B=085",
    ));
    assert!(r.ok && r.position.is_some(), "{r:?}");
    let r = decode_lorawan(&lorawan_data(
        2,
        0x260B1A2C,
        true,
        1200,
        &[],
        Some(1),
        &[1, 2, 3],
        0xdeadbeef,
    ));
    assert!(r.ok, "{r:?}");
    assert!(
        r.fields
            .iter()
            .any(|(k, v)| k == "network" && v.contains("Things")),
        "{:?}",
        r.fields
    );
    let r = decode_lorawan(&lorawan_join(0xA840410000000101, 0xA84041000181C61A, 7, 1));
    assert!(r.ok && r.kind.contains("Join"), "{r:?}");
}
