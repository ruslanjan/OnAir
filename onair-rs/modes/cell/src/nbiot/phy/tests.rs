// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn tables_and_messages() {
    assert_eq!(npbch_res(100).len(), 100);
    assert_eq!(sym_useful(13) + NFFT, SUBFRAME);
    let m = Mib {
        sfn_msb: 9,
        hsfn_lsb: 1,
        sched: 4,
        value_tag: 5,
        ab: true,
        mode: GUARDBAND,
        raster: 2,
        ..Mib::default()
    };
    assert_eq!(mib_parse(&mib_encode(&m)), Some(m));
    let s = Sib1 {
        hsfn_msb: 3,
        plmns: vec![Plmn {
            mcc: 1,
            mnc: 1,
            mnc_digits: 2,
            reserved: false,
        }],
        tac: 0x1A2B,
        cell_id: 0x0123456,
        barred: false,
        intra_freq_resel: true,
        q_rx_lev_min_dbm: -128,
        q_qual_min_db: -20,
        p_max: Some(23),
        band: 8,
    };
    assert_eq!(sib1_parse(&sib1_encode(&s, 208)), Some(s));
    let mut x = vec![ZERO; SUBFRAME];
    let mut g = empty_grid();
    g[4][7] = Complex32::new(0.3, -0.2);
    modulate(&g, &mut x);
    let y = demod(&x);
    assert!((y[4][7] - g[4][7]).norm() < 1e-4 && y[4][6].norm() < 1e-4);
}
