// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CODAR / HF ocean radar: the radar bands, the scan plan and the "possible" hint (C++ `codar_proto.cpp`).

/// One radar band (working edges a little wide of the ITU allocations).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Band {
    pub name: &'static str,
    pub lo_mhz: f64,
    pub hi_mhz: f64,
}

/// The ITU oceanographic radar bands.
pub const BANDS: &[Band] = &[
    Band {
        name: "4.4 - 4.65 MHz",
        lo_mhz: 4.40,
        hi_mhz: 4.70,
    },
    Band {
        name: "5.25 MHz",
        lo_mhz: 5.20,
        hi_mhz: 5.30,
    },
    Band {
        name: "12 - 14 MHz",
        lo_mhz: 11.90,
        hi_mhz: 14.10,
    },
    Band {
        name: "24.45 - 24.65 MHz",
        lo_mhz: 24.40,
        hi_mhz: 24.70,
    },
    Band {
        name: "41.5 - 42.5 MHz",
        lo_mhz: 41.40,
        hi_mhz: 42.60,
    },
];

/// The band's name, "" outside them.
pub fn band_of(mhz: f64) -> &'static str {
    BANDS
        .iter()
        .find(|b| mhz >= b.lo_mhz && mhz <= b.hi_mhz)
        .map(|b| b.name)
        .unwrap_or("")
}

/// Radio centres (MHz) that together take in every radar band at this sample rate (each covers 80 % of the rate),
/// band by band.
pub fn scan_plan(sample_rate: f64) -> Vec<f64> {
    let mut out = Vec::new();
    let w = 0.8 * sample_rate / 1e6;
    if !(w > 0.01) {
        return out;
    }
    for b in BANDS {
        let span = b.hi_mhz - b.lo_mhz;
        let n = ((span / w - 1e-9).ceil() as usize).clamp(1, 1000);
        for i in 0..n {
            out.push(((b.lo_mhz + span * (i as f64 + 0.5) / n as f64) * 1000.0).round() / 1000.0);
        }
    }
    out
}

/// "possible ...": a guess from the numbers, never an identification.
pub fn hint_for(centre_mhz: f64, bw_khz: f64, period_sec: f64) -> String {
    let res = if bw_khz > 0.0 { 150.0 / bw_khz } else { 0.0 }; // range resolution c / 2B, km
    let cls = if centre_mhz <= 0.0 {
        ""
    } else if centre_mhz < 8.0 {
        ", long range band"
    } else if centre_mhz < 20.0 {
        ", medium range band"
    } else if centre_mhz < 30.0 {
        ", short range band"
    } else {
        ", very short range band"
    };
    let per = if period_sec > 0.0 {
        format!(" every {period_sec:.2} s")
    } else {
        String::new()
    };
    let kind = if period_sec > 0.35 && period_sec < 1.2 && (15.0..=150.0).contains(&bw_khz) {
        "SeaSonde-like radar"
    } else {
        "HF ocean radar"
    };
    format!("possible {kind}: {bw_khz:.0} kHz sweep{per} (about {res:.1} km range resolution){cls}")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bands_plan_hint() {
        assert_eq!(band_of(13.5), "12 - 14 MHz");
        assert_eq!(band_of(7.0), "");
        let p = scan_plan(2e6);
        assert!(p.contains(&13.0) || p.iter().any(|f| (12.0..14.0).contains(f)));
        assert_eq!(p.iter().filter(|f| (11.9..=14.1).contains(*f)).count(), 2);
        assert!(scan_plan(0.0).is_empty() && scan_plan(f64::NAN).is_empty());
        assert!(
            hint_for(13.5, 50.0, 0.5)
                .starts_with("possible SeaSonde-like radar: 50 kHz sweep every 0.50 s")
        );
        assert!(hint_for(0.0, 300.0, 0.0).contains("HF ocean radar"));
    }
}
