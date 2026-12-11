// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn kermit_check_value() {
    assert_eq!(acars_crc(b"123456789"), 0x2189);
}

#[test]
fn acars_round_trip_with_continuation() {
    let long: String = (0..300).map(|i| (b'A' + (i % 26) as u8) as char).collect();
    for (uplink, text) in [
        (true, "WX OMDB 071300Z 32012KT CAVOK"),
        (false, "#M1BPOSN25360E056480,PARAR,125000,370"),
        (true, &long[..]),
    ] {
        let m = Acars {
            aes_id: 0x896411,
            ges_id: 5,
            uplink,
            mode: "2".into(),
            registration: "A6-EUA".into(),
            label: "H1".into(),
            block_id: if uplink { "A".into() } else { "3".into() },
            flight: "EK0501".into(),
            msg_no: "M01A".into(),
            text: text.to_string(),
            crc_ok: true,
            ..Default::default()
        };
        let sus = acars_to_sus(&m);
        let mut dec = SuDecoder::default();
        let (mut a, mut l) = (Vec::new(), Vec::new());
        for s in &sus {
            let back = split_sus(&s.bytes);
            assert!(back[0].crc_ok);
            dec.feed(&back[0], 1.0, &mut a, &mut l);
        }
        assert_eq!(a.len(), 1);
        let d = &a[0];
        assert!(d.crc_ok);
        assert_eq!(d.registration, "A6-EUA");
        assert_eq!(d.text, text);
        assert_eq!(d.uplink, uplink);
        if !uplink {
            assert_eq!(d.flight, "EK0501");
        }
    }
}

#[test]
fn system_and_logon() {
    let s = satellite_id_su(10, 64.5, 1545.0125, 0.0, 0);
    let i = parse_system_su(&s);
    assert_eq!((i.kind, i.sat_id), (2, 10));
    assert!((i.lon_deg - 64.5).abs() < 1e-9 && (i.freq_mhz[0] - 1545.0125).abs() < 1e-6);
    let c = parse_system_su(&channel_control_su(5, 10500, 1546.0, true));
    assert_eq!(
        (c.kind, c.bit_rate, c.ges_id, c.spot_beam),
        (3, 10500, 5, true)
    );
    let g = parse_system_su(&system_table_su(5, 2));
    assert_eq!(g.kind, 1);
    let mut dec = SuDecoder::default();
    let (mut a, mut l) = (Vec::new(), Vec::new());
    dec.feed(&logon_su(0x123456, 5, true), 0.0, &mut a, &mut l);
    assert_eq!(
        l,
        vec![Logon {
            aes_id: 0x123456,
            ges_id: 5,
            logon: true
        }]
    );
    let mut bad = logon_su(1, 1, true);
    bad.bytes[3] ^= 1;
    assert!(!split_sus(&bad.bytes)[0].crc_ok);
}
