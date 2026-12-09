// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn tables() {
    assert_eq!(sym_start(7, 128), 960);
    assert_eq!(sym_start(6, 128) + cp_len(6, 128), 832);
    for n in [6, 15, 25, 50, 75, 100] {
        let c = CellCfg {
            pci: 77,
            n_rb: n,
            ports: 2,
            phich_dur: 0,
            phich_res: 1,
        };
        let ctl = control(&c, 2);
        assert_eq!(ctl.pcfich.len(), 4);
        assert!(ctl.n_cce >= 2, "{n}");
        let d = DciSi {
            rb_start: 2,
            l_crb: 4,
            mcs: 5,
            rv: 3,
            n_prb_1a: 3,
            tbs: tbs(5, 3),
            ..DciSi::default()
        };
        assert_eq!(dci_parse(&dci_build(&d, n), n), Some(d));
    }
    assert_eq!(pbch_res(11, 50).len(), 240);
}
