// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Wi-Fi HaLow MAC frames and channel plans: the S1G beacon, management beacon, probe request / response and data frames, the FCS,
// the information elements a monitor lists (SSID, RSN security for information only, S1G Operation and Capabilities, TIM, Country,
// power constraint, rates, RAW, TWT, vendor specific) and the regional S1G channel plans with operating classes.
// Port of core/src/halow/halow_mac.cpp and halow_chan.cpp (element layouts and class numbers marked unverified there).

// ---------------------------------------------------------------- channel plans

pub struct RegionInfo {
    pub code: &'static str,
    pub name: &'static str,
    pub start_mhz: f64,
    pub bands: &'static [(f64, f64)],
    pub widths: &'static [u32],
}

pub const REGIONS: &[RegionInfo] = &[
    RegionInfo {
        code: "US",
        name: "United States / Canada",
        start_mhz: 902.0,
        bands: &[(902.0, 928.0)],
        widths: &[1, 2, 4, 8, 16],
    },
    RegionInfo {
        code: "EU",
        name: "Europe (ETSI)",
        start_mhz: 863.0,
        bands: &[(863.0, 868.0)],
        widths: &[1, 2],
    },
    RegionInfo {
        code: "JP",
        name: "Japan",
        start_mhz: 916.5,
        bands: &[(916.5, 927.5)],
        widths: &[1, 2, 4],
    },
    RegionInfo {
        code: "KR",
        name: "South Korea",
        start_mhz: 917.5,
        bands: &[(917.5, 923.5)],
        widths: &[1, 2, 4],
    },
    RegionInfo {
        code: "SG",
        name: "Singapore",
        start_mhz: 863.0,
        bands: &[(866.0, 869.0), (920.0, 925.0)],
        widths: &[1, 2, 4],
    },
    RegionInfo {
        code: "AU",
        name: "Australia",
        start_mhz: 902.0,
        bands: &[(915.0, 928.0)],
        widths: &[1, 2, 4, 8],
    },
    RegionInfo {
        code: "NZ",
        name: "New Zealand",
        start_mhz: 902.0,
        bands: &[(915.0, 928.0)],
        widths: &[1, 2, 4, 8],
    },
    RegionInfo {
        code: "CN",
        name: "China",
        start_mhz: 755.0,
        bands: &[(755.0, 779.0), (779.0, 787.0)],
        widths: &[1, 2, 4],
    },
    RegionInfo {
        code: "IN",
        name: "India",
        start_mhz: 863.0,
        bands: &[(865.0, 867.0)],
        widths: &[1, 2],
    },
    RegionInfo {
        code: "TW",
        name: "Taiwan",
        start_mhz: 902.0,
        bands: &[(920.0, 928.0)],
        widths: &[1, 2, 4, 8],
    },
];

/// Operating class per region and width (unverified beyond US 1 - 5 and EU 6 - 7, as in the C++).
pub fn operating_class(region: usize, width_mhz: u32) -> u8 {
    const CLS: [[u8; 5]; 10] = [
        [1, 2, 3, 4, 5],
        [6, 7, 0, 0, 0],
        [8, 9, 10, 0, 0],
        [11, 12, 13, 0, 0],
        [14, 15, 16, 0, 0],
        [17, 18, 19, 20, 0],
        [17, 18, 19, 20, 0],
        [21, 22, 23, 0, 0],
        [24, 25, 0, 0, 0],
        [26, 27, 28, 29, 0],
    ];
    let wi = match width_mhz {
        1 => 0,
        2 => 1,
        4 => 2,
        8 => 3,
        16 => 4,
        _ => return 0,
    };
    CLS.get(region).map(|r| r[wi]).unwrap_or(0)
}

pub(super) fn class_start(c: u8) -> f64 {
    match c {
        1..=5 => 902.0,
        6 | 7 => 863.0,
        8..=10 => 916.5,
        11..=13 => 917.5,
        14..=16 => 863.0,
        17..=20 => 902.0,
        21..=23 => 755.0,
        24 | 25 => 863.0,
        26..=29 => 902.0,
        _ => 0.0,
    }
}

/// Centre frequency of an S1G channel from its operating class and number; None when the class is unknown.
pub fn chan_mhz(op_class: u8, ccf: u8) -> Option<f64> {
    let s = class_start(op_class);
    (ccf > 0 && s > 0.0).then(|| s + 0.5 * f64::from(ccf))
}

/// The channels (number, centre MHz) of one width in a region.
pub fn region_channels(region: usize, width_mhz: u32) -> Vec<(u32, f64)> {
    let Some(r) = REGIONS.get(region) else {
        return Vec::new();
    };
    if !r.widths.contains(&width_mhz) {
        return Vec::new();
    }
    let wm = f64::from(width_mhz);
    let mut v = Vec::new();
    for &(lo, hi) in r.bands {
        let origin = if r.start_mhz == 902.0 && width_mhz >= 4 {
            904.0
        } else {
            lo
        };
        let mut c = origin + wm / 2.0 + ((lo - origin) / wm - 1e-9).ceil() * wm;
        while c + wm / 2.0 <= hi + 1e-6 {
            let ccf = ((c - r.start_mhz) * 2.0).round() as i64;
            if ccf > 0 && ccf < 256 {
                v.push((ccf as u32, r.start_mhz + 0.5 * ccf as f64));
            }
            c += wm;
        }
    }
    v
}

/// The first region whose band holds the frequency.
pub fn region_of(mhz: f64) -> Option<usize> {
    REGIONS.iter().position(|r| {
        r.bands
            .iter()
            .any(|&(lo, hi)| mhz >= lo - 1e-6 && mhz <= hi + 1e-6)
    })
}

/// The nearest channel of that width within 1 MHz.
pub fn nearest_channel(region: usize, mhz: f64, width_mhz: u32) -> Option<(u32, f64)> {
    region_channels(region, width_mhz)
        .into_iter()
        .filter(|c| (c.1 - mhz).abs() < 1.0)
        .min_by(|a, b| (a.1 - mhz).abs().total_cmp(&(b.1 - mhz).abs()))
}
