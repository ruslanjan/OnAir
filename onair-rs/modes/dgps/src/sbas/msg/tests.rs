// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// SBAS L1 message content (RTCA DO-229, public description), ported from
// core/src/sbas/sbas_msg.cpp. Bit numbers are offsets into the 250 message
// bits from 0: preamble 0..7, type 8..13, data 14..225, CRC 226..249.
// Receive only: the corrections are shown, not applied.

use super::*;

#[test]
fn crc_preamble_and_a_service() {
    let d = [0u8; 212];
    let mut m = build_message(0, 63, &d);
    assert!(crc_ok(&m) && preamble_index(&m) == Some(0) && message_type(&m) == 63);
    m[100] ^= 1;
    assert!(!crc_ok(&m));
    assert_eq!(preamble_index(&build_message(2, 2, &d)), Some(2));
    assert_eq!(mask_bit_name(38), ("GLONASS 1".into(), 1));
    assert_eq!(mask_bit_name(100).1, 0);

    let mut net = Network::default();
    for prn in 131..=133u8 {
        for mm in 0..32u64 {
            let t = TYPES[(mm % 16) as usize];
            let mut d = [0u8; 212];
            synth_data(prn, mm, t, &mut d);
            let m = build_message(mm, t, &d);
            assert!(crc_ok(&m));
            net.add(prn, &m);
        }
    }
    assert_eq!(net.geos.len(), 3);
    assert_eq!(net.total, 96);
    let g = &net.geos[&131];
    assert!(g.mask_valid && g.iodp == 1 && g.slot_bit.len() == 15);
    assert_eq!(g.slot_name(14), "SBAS 131");
    assert_eq!(g.slot_name(0), "GPS 1");
    let f = g.fast[0];
    assert!(f.valid && f.udrei == 0 && f.iodp == 1 && f.prc_m.abs() <= 8.0);
    assert!(g.fast.iter().filter(|f| f.valid).count() >= 40);
    let n = g.nav.unwrap();
    let r = (n.pos[0].powi(2) + n.pos[1].powi(2) + n.pos[2].powi(2)).sqrt();
    assert!((r - 42_164_169.0).abs() < 100.0);
    let u = g.utc.unwrap();
    assert!(u.wn == 400 && u.dt_ls == 18 && u.utc_id == 1);
    assert_eq!(g.almanac.len(), 3);
    let ib = &g.iono[0];
    assert!(ib.mask_valid && ib.n_igp == 60);
    assert!(ib.values.iter().filter(|v| v.is_some()).count() >= 15);
    assert_eq!(g.long_term.len(), 2);
    assert!((g.long_term[0].dpos[0] - 1.5).abs() < 1e-9);
}
