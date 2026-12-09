// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the ham panels.

use super::*;

#[test]
fn panel_ids_and_settings() {
    let p = panels();
    assert_eq!(p.len(), 8);
    let mut ids: Vec<_> = p.iter().map(|x| x.id()).collect();
    assert!(ids.iter().all(|i| i.starts_with("ham_")));
    ids.sort();
    ids.dedup();
    assert_eq!(ids.len(), 8);
    for mut x in panels() {
        x.load("not json");
        x.load("{}");
        if let Some(s) = x.save() {
            x.load(&s);
        }
        assert_eq!(x.group(), PanelGroup::Ham);
    }
    // network use is off by default
    assert!(!WlSettings::default().wl.telnet_enabled);
    assert!(!ElSettings::default().network_enabled);
}

#[test]
fn wav_header() {
    let w = wav_bytes(&[0.0, 1.0, -1.0], 48000);
    assert_eq!(w.len(), 44 + 6);
    assert_eq!(&w[0..4], b"RIFF");
    assert_eq!(u32::from_le_bytes([w[24], w[25], w[26], w[27]]), 48000);
    assert_eq!(i16::from_le_bytes([w[46], w[47]]), (32767.0 * 0.8) as i16);
}
