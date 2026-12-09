// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// EUROCONTROL ASTERIX surveillance data: the data block framing and the data items of categories 021 (ADS-B target reports, edition 2.x
// UAP), 048 (monoradar target reports) and 062 (system track data), written from the public category descriptions.

use super::*;

pub fn sample(cat: u8) -> Target {
    let mut t = Target {
        cat,
        sac: 25,
        sic: 3,
        tod_s: Some(43210.5),
        track_no: Some(1234),
        address: Some(0x4CA7B1),
        callsign: "RYR58NK".into(),
        squawk: Some(4521),
        flight_level: Some(240.0),
        gs_kt: Some(250.0),
        track_deg: Some(90.0),
        ..Target::default()
    };
    match cat {
        48 => {
            t.polar = Some((45.5, 100.25));
            t.kind = "Mode S roll-call + PSR".into();
        }
        _ => {
            t.lat_lon = Some((54.5, 25.25));
            t.vrate_fpm = Some(-800.0);
            t.alt_ft = Some(24100.0);
        }
    }
    t
}

#[test]
fn records_round_trip() {
    for cat in [21u8, 48, 62] {
        let t = sample(cat);
        let block = wrap_block(cat, &[encode_record(&t), encode_record(&t)]);
        let mut out = Vec::new();
        let mut st = BlockStats::default();
        assert_eq!(decode_blocks(&block, &mut out, &mut st), block.len());
        assert_eq!(out.len(), 2, "cat {cat}");
        let r = &out[0];
        assert!(!r.partial, "cat {cat}: {}", r.items);
        assert_eq!(
            (r.sac, r.sic, r.address, r.squawk),
            (25, 3, Some(0x4CA7B1), Some(4521)),
            "cat {cat}"
        );
        assert_eq!(r.callsign, "RYR58NK");
        assert_eq!(r.flight_level, Some(240.0));
        assert!((r.tod_s.unwrap() - 43210.5).abs() < 0.01);
        assert!(
            (r.gs_kt.unwrap() - 250.0).abs() < 0.5,
            "cat {cat}: {:?}",
            r.gs_kt
        );
        assert!((r.track_deg.unwrap() - 90.0).abs() < 0.1);
        if cat == 48 {
            let (rho, th) = r.polar.unwrap();
            assert!((rho - 45.5).abs() < 0.01 && (th - 100.25).abs() < 0.01);
            assert_eq!(r.kind, "Mode S roll-call + PSR");
        } else {
            let (la, lo) = r.lat_lon.unwrap();
            assert!((la - 54.5).abs() < 1e-5 && (lo - 25.25).abs() < 1e-5);
            assert_eq!(r.vrate_fpm, Some(-800.0));
        }
    }
}

#[test]
fn unknown_items_and_bad_blocks() {
    // CAT 048 with FRN 20 (item 120, length not known): the record stops there
    let mut rec = vec![0x81, 0x01, 0x04, 0x19, 0x03];
    rec.extend_from_slice(&[1, 2, 3, 4]);
    let block = wrap_block(48, &[rec]);
    let mut out = Vec::new();
    let mut st = BlockStats::default();
    decode_blocks(&block, &mut out, &mut st);
    assert_eq!(out.len(), 1);
    assert!(out[0].partial);
    assert_eq!(st.partial_records, 1);
    // a length beyond the buffer stops the walk; other categories are counted
    let mut st = BlockStats::default();
    let mut v = wrap_block(34, &[vec![1, 2, 3]]);
    v.extend_from_slice(&[48, 0xFF, 0xFF, 1]);
    assert_eq!(decode_blocks(&v, &mut out, &mut st), 6);
    assert_eq!((st.other_category, st.bad_blocks), (1, 1));
}

#[test]
fn polar_conversion() {
    let (la, lo) = polar_to_lat_lon(54.0, 25.0, 60.0, 0.0, 0.0);
    assert!((la - 55.0).abs() < 0.01 && (lo - 25.0).abs() < 1e-9);
    let (la, lo) = xy_to_lat_lon(0.0, 0.0, 1852.0 * 60.0, 0.0);
    assert!(la.abs() < 1e-9 && (lo - 1.0).abs() < 0.01);
}

#[test]
fn pcap_ethernet_udp() {
    let payload = wrap_block(21, &[encode_record(&sample(21))]);
    let mut pkt = vec![0u8; 14];
    pkt[12] = 0x08;
    let mut ip = vec![
        0x45, 0, 0, 0, 0, 0, 0x40, 0, 64, 17, 0, 0, 10, 0, 0, 1, 239, 1, 1, 1,
    ];
    let ulen = 8 + payload.len();
    ip.extend_from_slice(&[0x1F, 0x90, 0x1F, 0x90, (ulen >> 8) as u8, ulen as u8, 0, 0]);
    pkt.extend_from_slice(&ip);
    pkt.extend_from_slice(&payload);
    let mut f = vec![0xD4, 0xC3, 0xB2, 0xA1, 2, 0, 4, 0];
    f.extend_from_slice(&[0; 8]);
    f.extend_from_slice(&65535u32.to_le_bytes());
    f.extend_from_slice(&1u32.to_le_bytes());
    f.extend_from_slice(&[0; 8]);
    f.extend_from_slice(&(pkt.len() as u32).to_le_bytes());
    f.extend_from_slice(&(pkt.len() as u32).to_le_bytes());
    f.extend_from_slice(&pkt);
    let p = pcap_payloads(&f).unwrap();
    assert_eq!(p, vec![payload]);
    assert!(pcap_payloads(&[0x0A, 0x0D, 0x0D, 0x0A]).is_err());
}
