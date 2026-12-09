// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn frames_and_plans() {
    let b = BssSpec {
        bssid: [0x24, 0x0A, 0xC4, 0x12, 0x34, 0x56],
        ssid: "HaLow-Home".into(),
        security: WPA3_SAE,
        op_class: 6,
        primary: 3,
        ccf: 3,
        country: "DE".into(),
        tim: true,
        dtim_period: 3,
        vendor_oui: [0x0C, 0xBF, 0x74],
        ..BssSpec::default()
    };
    let f = make_s1g_beacon(&b);
    assert!(fcs_ok(&f));
    let p = parse_frame(&f[..f.len() - 4]).unwrap();
    assert!(p.s1g_beacon);
    assert_eq!(p.ssid.as_deref(), Some("HaLow-Home"));
    assert_eq!(p.comp_ssid, Some(crc32(b"HaLow-Home")));
    assert_eq!(p.security, WPA3_SAE);
    assert_eq!(chan_mhz(p.op_class, p.ccf), Some(864.5));
    assert_eq!(p.country.as_deref(), Some("DE"));
    assert_eq!(p.dtim_period, Some(3));
    assert_eq!(p.vendor_ies, ["0C:BF:74"]);
    assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
    let us4: Vec<u32> = region_channels(0, 4).iter().map(|c| c.0).collect();
    assert_eq!(us4, [8, 16, 24, 32, 40, 48]);
    assert_eq!(region_of(864.0), Some(1));
    assert_eq!(nearest_channel(1, 863.6, 1).map(|c| c.0), Some(1));
    for n in 0..40 {
        let _ = parse_frame(&f[..n]);
    }
}
