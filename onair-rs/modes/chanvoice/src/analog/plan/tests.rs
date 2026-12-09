// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn plans() {
    let cb = channels(Service::Cb, 0);
    assert_eq!(cb.len(), 40);
    assert_eq!(find_label(&cb, "ch 19").unwrap().mhz, 27.185);
    assert!((find_label(&cb, "23").unwrap().mhz - 27.235).abs() < 1e-9);
    let us = channels(Service::Cb, 3);
    assert!((find_label(&us, "23").unwrap().mhz - 27.255).abs() < 1e-9);
    assert_eq!(channels(Service::Cb, 1).len(), 80);
    assert_eq!(channels(Service::Cb, 2).len(), 80);
    assert_eq!(channels(Service::Cb, 4).len(), 77);
    let frs = channels(Service::Frs, 0);
    assert!((frs[7].mhz - 467.5625).abs() < 1e-9 && (frs[14].mhz - 462.55).abs() < 1e-9);
    assert!((channels(Service::Pmr, 0)[15].mhz - 446.19375).abs() < 1e-9);
    assert_eq!(channels(Service::Ham, 0).len(), 50);
    assert_eq!(channels(Service::HfVoice, 0).len(), 20);
    assert!(mic_band_at(174.5, 0).unwrap().name.contains("173.8"));
    let g = channels(Service::HfVoice, 0)
        .into_iter()
        .find(|c| c.label == "Gander 6604")
        .unwrap();
    assert!(on_air_at_minute(&g, 22) && !on_air_at_minute(&g, 26) && on_air_at_minute(&g, 54));
}
