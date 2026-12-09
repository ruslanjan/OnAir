// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub(super) const MODES: [ModeParams; 5] = [
    ModeParams {
        name: 'A',
        tu12: 288,
        tg12: 32,
        ns: 15,
        frames: 3,
        gx: 4,
        gy: 5,
        gk0: 2,
        sdc_symbols: 2,
        depth: 5,
    },
    ModeParams {
        name: 'B',
        tu12: 256,
        tg12: 64,
        ns: 15,
        frames: 3,
        gx: 2,
        gy: 3,
        gk0: 1,
        sdc_symbols: 2,
        depth: 5,
    },
    ModeParams {
        name: 'C',
        tu12: 176,
        tg12: 64,
        ns: 20,
        frames: 3,
        gx: 2,
        gy: 2,
        gk0: 1,
        sdc_symbols: 3,
        depth: 5,
    },
    ModeParams {
        name: 'D',
        tu12: 112,
        tg12: 88,
        ns: 24,
        frames: 3,
        gx: 1,
        gy: 3,
        gk0: 1,
        sdc_symbols: 3,
        depth: 5,
    },
    ModeParams {
        name: 'E',
        tu12: 27,
        tg12: 3,
        ns: 40,
        frames: 4,
        gx: 4,
        gy: 4,
        gk0: 2,
        sdc_symbols: 5,
        depth: 6,
    },
];

pub(super) fn build(mode: usize, occ: i32) -> Layout {
    let mp = mode_params(mode);
    let (kmin, kmax) = carrier_range(mode, occ);
    let w = (kmax - kmin + 1) as usize;
    let nsym = mp.ns * mp.frames;
    let mut cell = vec![CELL_NONE; nsym * w];
    let mut pilots = vec![Vec::new(); nsym];
    for gs in 0..nsym {
        let s = gs % mp.ns;
        let frame = gs / mp.ns;
        for k in kmin..=kmax {
            if carrier_unused(mode, k) {
                continue;
            }
            let at = gs * w + (k - kmin) as usize;
            if let Some((r, kd)) = pilot_ref(mode, occ, s as i32, k) {
                cell[at] = kd;
                pilots[gs].push(Pilot { k, kind: kd, r });
            } else if mode == MODE_E && ((frame == 0 && s == 4) || (frame == 3 && s == 39)) {
                // clause 8.4.5: AFS reference cells (power gain 1)
                if let Some(e) = AFS_REFS.iter().find(|e| e[0] == k) {
                    let ph = if frame == 0 { e[1] } else { e[2] };
                    cell[at] = CELL_AFS;
                    pilots[gs].push(Pilot {
                        k,
                        kind: CELL_AFS,
                        r: phasor(ph, 1.0),
                    });
                }
            }
        }
    }
    let fac_cells: Vec<(usize, i32)> = fac_cells(mode)
        .iter()
        .map(|c| (c[0] as usize, c[1]))
        .collect();
    for f in 0..mp.frames {
        for &(s, k) in &fac_cells {
            let at = (f * mp.ns + s) * w + (k - kmin) as usize;
            if cell[at] == CELL_NONE {
                cell[at] = CELL_FAC;
            }
        }
    }
    let (mut sdc_cells, mut msc_cells) = (Vec::new(), Vec::new());
    for gs in 0..nsym {
        for k in kmin..=kmax {
            if carrier_unused(mode, k) {
                continue;
            }
            let at = gs * w + (k - kmin) as usize;
            if cell[at] != CELL_NONE {
                continue;
            }
            if gs < mp.sdc_symbols {
                cell[at] = CELL_SDC;
                sdc_cells.push((gs, k));
            } else {
                cell[at] = CELL_MSC;
                msc_cells.push((gs, k));
            }
        }
    }
    Layout {
        mode,
        occ,
        kmin,
        kmax,
        ns: mp.ns,
        frames: mp.frames,
        n_fac: fac_cells.len(),
        n_sdc: sdc_cells.len(),
        n_sfa: msc_cells.len(),
        n_mux: msc_cells.len() / mp.frames,
        cell,
        pilots,
        fac_cells,
        sdc_cells,
        msc_cells,
    }
}
