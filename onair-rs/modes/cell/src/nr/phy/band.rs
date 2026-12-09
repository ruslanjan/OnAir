// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! NR bands, the GSCN raster, CORESET#0 and the numerology.

pub struct NrBand {
    pub band: u32,
    pub dl_low_mhz: f64,
    pub dl_high_mhz: f64,
    pub scs_khz: u32,
    pub gscn_lo: i32,
    pub gscn_hi: i32,
    pub gscn_step: i32,
    pub tdd: bool,
    pub region: &'static str,
}

pub(super) const fn b(
    band: u32,
    lo: f64,
    hi: f64,
    scs: u32,
    glo: i32,
    ghi: i32,
    step: i32,
    tdd: bool,
    region: &'static str,
) -> NrBand {
    NrBand {
        band,
        dl_low_mhz: lo,
        dl_high_mhz: hi,
        scs_khz: scs,
        gscn_lo: glo,
        gscn_hi: ghi,
        gscn_step: step,
        tdd,
        region,
    }
}

/// 38.104 Table 5.2-1 and 38.101-1 Table 5.4.3.3-1; the order is the preference when a GSCN lies in several bands.
pub const NR_BANDS: &[NrBand] = &[
    b(78, 3300.0, 3800.0, 30, 7711, 8051, 1, true, "3.5 GHz TDD"),
    b(77, 3300.0, 4200.0, 30, 7711, 8329, 1, true, "C-band TDD"),
    b(28, 758.0, 803.0, 15, 1901, 2002, 1, false, "APT 700"),
    b(20, 791.0, 821.0, 15, 1982, 2047, 1, false, "EU 800 DD"),
    b(8, 925.0, 960.0, 15, 2318, 2395, 1, false, "E-GSM 900"),
    b(3, 1805.0, 1880.0, 15, 4517, 4693, 1, false, "DCS 1800"),
    b(1, 2110.0, 2170.0, 15, 5279, 5419, 1, false, "IMT 2100"),
    b(7, 2620.0, 2690.0, 15, 6554, 6718, 1, false, "IMT-E 2600"),
    b(38, 2570.0, 2620.0, 15, 6431, 6544, 1, true, "TDD 2600"),
    b(40, 2300.0, 2400.0, 30, 5762, 5989, 1, true, "TDD 2300"),
    b(41, 2496.0, 2690.0, 30, 6252, 6714, 3, true, "TDD 2500"),
    b(41, 2496.0, 2690.0, 15, 6246, 6717, 3, true, "TDD 2500"),
    b(79, 4400.0, 5000.0, 30, 8480, 8880, 16, true, "4.7 GHz TDD"),
    b(48, 3550.0, 3700.0, 30, 7884, 7982, 1, true, "CBRS"),
    b(5, 869.0, 894.0, 15, 2177, 2230, 1, false, "CLR 850"),
    b(5, 869.0, 894.0, 30, 2183, 2224, 1, false, "CLR 850"),
    b(2, 1930.0, 1990.0, 15, 4829, 4969, 1, false, "PCS 1900"),
    b(25, 1930.0, 1995.0, 15, 4829, 4981, 1, false, "E-PCS 1900"),
    b(12, 729.0, 746.0, 15, 1828, 1858, 1, false, "Lower 700"),
    b(71, 617.0, 652.0, 15, 1547, 1624, 1, false, "600 MHz"),
    b(66, 2110.0, 2200.0, 15, 5279, 5494, 1, false, "AWS-3"),
    b(66, 2110.0, 2200.0, 30, 5285, 5488, 1, false, "AWS-3"),
    b(34, 2010.0, 2025.0, 15, 5030, 5056, 1, true, "TDD 2000"),
    b(34, 2010.0, 2025.0, 30, 5036, 5050, 1, true, "TDD 2000"),
    b(39, 1880.0, 1920.0, 15, 4706, 4795, 1, true, "TDD 1900"),
    b(50, 1432.0, 1517.0, 15, 3584, 3787, 1, true, "TDD 1500"),
];

pub fn band_info(band: u32) -> Option<&'static NrBand> {
    NR_BANDS.iter().find(|b| b.band == band)
}

pub fn gscn_to_hz(g: i32) -> f64 {
    if (2..=7498).contains(&g) {
        let n = (g + 1) / 3;
        let m = (g - 3 * n) * 2 + 3;
        n as f64 * 1.2e6 + m as f64 * 50e3
    } else if (7499..=22255).contains(&g) {
        3000e6 + (g - 7499) as f64 * 1.44e6
    } else {
        0.0
    }
}

/// The nearest GSCN; -1 out of range.
pub fn hz_to_gscn(hz: f64) -> i32 {
    if !hz.is_finite() || hz <= 0.0 {
        return -1;
    }
    if hz < 3000e6 - 0.5e6 {
        let mut best = -1;
        let mut bd = f64::MAX;
        let nc = (hz / 1.2e6).round() as i64;
        for n in nc - 1..=nc + 1 {
            if n < 1 {
                continue;
            }
            for m in [1i64, 3, 5] {
                let d = (n as f64 * 1.2e6 + m as f64 * 50e3 - hz).abs();
                if d < bd {
                    bd = d;
                    best = (3 * n + (m - 3) / 2) as i32;
                }
            }
        }
        return best;
    }
    let n = ((hz - 3000e6) / 1.44e6).round() as i64;
    if !(0..=14756).contains(&n) {
        return -1;
    }
    7499 + n as i32
}

/// The first band of the table holding the GSCN (0: none); `scs` 0 = any.
pub fn band_of_gscn(g: i32, scs: u32) -> u32 {
    NR_BANDS
        .iter()
        .find(|b| {
            (b.gscn_lo..=b.gscn_hi).contains(&g)
                && (g - b.gscn_lo) % b.gscn_step == 0
                && (scs == 0 || scs == b.scs_khz)
        })
        .map_or(0, |b| b.band)
}

/// The usual Lmax of a band (4 or 8).
pub fn lmax_for(band: u32, hz: f64) -> usize {
    match band_info(band) {
        Some(b) if b.tdd => {
            if hz > 2.4e9 {
                8
            } else {
                4
            }
        }
        _ => {
            if hz > 3e9 {
                8
            } else {
                4
            }
        }
    }
}

/// CORESET#0 of the MIB (38.213 Tables 13-1 to 13-4): (RBs, symbols, RB offset); None when the row is reserved.
pub fn coreset0_info(ssb_scs: u32, pdcch_scs: u32, idx: usize) -> Option<(u32, u32, u32)> {
    const T1: [(u32, u32, u32); 16] = [
        (24, 2, 0),
        (24, 2, 2),
        (24, 2, 4),
        (24, 3, 0),
        (24, 3, 2),
        (24, 3, 4),
        (48, 1, 12),
        (48, 1, 16),
        (48, 2, 12),
        (48, 2, 16),
        (48, 3, 12),
        (48, 3, 16),
        (96, 1, 38),
        (96, 2, 38),
        (96, 3, 38),
        (0, 0, 0),
    ];
    const T2: [(u32, u32, u32); 16] = [
        (24, 2, 5),
        (24, 2, 6),
        (24, 2, 7),
        (24, 2, 8),
        (24, 3, 5),
        (24, 3, 6),
        (24, 3, 7),
        (24, 3, 8),
        (48, 1, 18),
        (48, 1, 20),
        (48, 2, 18),
        (48, 2, 20),
        (48, 3, 18),
        (48, 3, 20),
        (0, 0, 0),
        (0, 0, 0),
    ];
    const T3: [(u32, u32, u32); 16] = [
        (48, 1, 2),
        (48, 1, 6),
        (48, 2, 2),
        (48, 2, 6),
        (48, 3, 2),
        (48, 3, 6),
        (96, 1, 28),
        (96, 2, 28),
        (96, 3, 28),
        (0, 0, 0),
        (0, 0, 0),
        (0, 0, 0),
        (0, 0, 0),
        (0, 0, 0),
        (0, 0, 0),
        (0, 0, 0),
    ];
    const T4: [(u32, u32, u32); 16] = [
        (24, 2, 0),
        (24, 2, 1),
        (24, 2, 2),
        (24, 2, 3),
        (24, 2, 4),
        (24, 3, 0),
        (24, 3, 1),
        (24, 3, 2),
        (24, 3, 3),
        (24, 3, 4),
        (48, 1, 12),
        (48, 1, 14),
        (48, 1, 16),
        (48, 2, 12),
        (48, 2, 14),
        (48, 2, 16),
    ];
    if idx > 15 {
        return None;
    }
    let t = match (ssb_scs == 15, pdcch_scs == 15) {
        (true, true) => &T1,
        (true, false) => &T2,
        (false, true) => &T3,
        (false, false) => &T4,
    };
    let r = t[idx];
    (r.0 != 0).then_some(r)
}

/// The first OFDM symbol of SSB i within the half frame (38.213 4.1, Case A / C).
pub fn ssb_first_symbol(i: usize, lmax: usize) -> Option<usize> {
    (i < lmax).then_some(if i & 1 != 0 { 8 } else { 2 } + 14 * (i >> 1))
}

// ------------------------------------------------------------------------------------------------ timing

/// OFDM at rate nfft * scs: symbol and cyclic prefix lengths of symbol l of a half frame (38.211 5.3.1).
#[derive(Clone, Copy, Debug)]
pub struct Numerology {
    pub scs_khz: u32,
    pub nfft: usize,
}

impl Numerology {
    pub fn rate(&self) -> f64 {
        1000.0 * self.scs_khz as f64 * self.nfft as f64
    }
    pub fn syms_per_half(&self) -> usize {
        70 * (self.scs_khz as usize / 15)
    }
    fn per_half_ms(&self) -> usize {
        7 << (self.scs_khz / 30)
    }
    pub fn cp_len(&self, l: usize) -> usize {
        let mu = self.scs_khz / 30;
        let base = self.nfft * 144 / 2048;
        let extra = self.nfft * 16 / 2048 * (1 << mu);
        base + if l.is_multiple_of(self.per_half_ms()) {
            extra
        } else {
            0
        }
    }
    /// The first sample of symbol l's cyclic prefix.
    pub fn sym_start(&self, l: usize) -> usize {
        let per = self.per_half_ms();
        let half_ms = (self.rate() * 0.0005).round() as usize;
        (l / per) * half_ms
            + (0..l % per)
                .map(|j| self.nfft + self.cp_len(j))
                .sum::<usize>()
    }
    pub fn half_len(&self) -> usize {
        (self.rate() * 0.005).round() as usize
    }
}

// ------------------------------------------------------------------------------------------------ test signal
