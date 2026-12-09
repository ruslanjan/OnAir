// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The band allocations of the overlay.

/// A band allocation (MHz) with its label.
pub struct Band {
    pub lo_mhz: f64,
    pub hi_mhz: f64,
    pub name: &'static str,
    pub what: &'static str,
}

const fn b(lo_mhz: f64, hi_mhz: f64, name: &'static str, what: &'static str) -> Band {
    Band {
        lo_mhz,
        hi_mhz,
        name,
        what,
    }
}

/// The band overlay of the C++ analyser (saAllocations).
pub const BANDS: &[Band] = &[
    b(0.1485, 0.2835, "LW", "long-wave broadcasting"),
    b(0.5265, 1.6065, "MW", "medium-wave broadcasting"),
    b(1.81, 2.0, "160 m", "amateur"),
    b(3.5, 3.8, "80 m", "amateur"),
    b(5.9, 6.2, "49 m", "short-wave broadcasting"),
    b(7.0, 7.2, "40 m", "amateur"),
    b(9.4, 9.9, "31 m", "short-wave broadcasting"),
    b(14.0, 14.35, "20 m", "amateur"),
    b(26.965, 27.405, "CB", "citizens band"),
    b(28.0, 29.7, "10 m", "amateur"),
    b(50.0, 52.0, "6 m", "amateur"),
    b(87.5, 108.0, "FM", "FM broadcasting"),
    b(108.0, 117.975, "VOR/ILS", "aeronautical radionavigation"),
    b(118.0, 137.0, "Airband", "aeronautical voice (AM)"),
    b(137.0, 138.0, "WX sat", "weather satellites (NOAA, Meteor)"),
    b(144.0, 146.0, "2 m", "amateur"),
    b(146.0, 174.0, "VHF mobile", "land mobile, pagers"),
    b(156.0, 162.05, "Marine", "maritime VHF, AIS"),
    b(174.0, 230.0, "DAB", "DAB+ (band III)"),
    b(225.0, 400.0, "Mil air", "military aviation, satellites"),
    b(380.0, 400.0, "TETRA", "emergency services"),
    b(430.0, 440.0, "70 cm", "amateur"),
    b(433.05, 434.79, "ISM 433", "short-range devices"),
    b(446.0, 446.2, "PMR446", "licence-free radios"),
    b(
        470.0,
        694.0,
        "UHF TV",
        "digital terrestrial TV: DVB-T/T2, DTMB, ISDB-T or ATSC, by country",
    ),
    b(694.0, 790.0, "LTE 700", "mobile (band 28 / n28)"),
    b(791.0, 862.0, "LTE 800", "mobile (band 20)"),
    b(863.0, 870.0, "SRD 868", "short-range devices, LoRa"),
    b(876.0, 880.0, "GSM-R up", "railway GSM uplink"),
    b(880.0, 915.0, "GSM 900 up", "mobile uplink (band 8)"),
    b(921.0, 925.0, "GSM-R", "railway GSM downlink"),
    b(925.0, 960.0, "GSM 900", "mobile downlink (band 8)"),
    b(960.0, 1215.0, "DME", "aeronautical radionavigation"),
    b(1089.0, 1091.0, "ADS-B", "1090 MHz Mode S"),
    b(1164.0, 1300.0, "GNSS L5/L2", "satellite navigation"),
    b(1240.0, 1300.0, "23 cm", "amateur"),
    b(1452.0, 1492.0, "L-band SDL", "mobile downlink (band 32)"),
    b(1525.0, 1559.0, "Inmarsat", "mobile satellite downlink"),
    b(1559.0, 1610.0, "GNSS L1", "GPS, Galileo, GLONASS, BeiDou"),
    b(1616.0, 1626.5, "Iridium", "mobile satellite"),
    b(1710.0, 1785.0, "LTE 1800 up", "mobile uplink (band 3)"),
    b(1805.0, 1880.0, "LTE 1800", "mobile downlink (band 3)"),
    b(1920.0, 1980.0, "UMTS up", "mobile uplink (band 1)"),
    b(2110.0, 2170.0, "UMTS 2100", "mobile downlink (band 1)"),
    b(
        2400.0,
        2483.5,
        "ISM 2.4",
        "Wi-Fi, Bluetooth, microwave ovens",
    ),
    b(2500.0, 2690.0, "LTE 2600", "mobile (band 7)"),
    b(3400.0, 3800.0, "5G n78", "mobile"),
    b(5150.0, 5350.0, "Wi-Fi 5 GHz", "RLAN (UNII-1/2)"),
    b(5470.0, 5725.0, "Wi-Fi 5.5", "RLAN (radar DFS)"),
    b(5725.0, 5875.0, "ISM 5.8", "Wi-Fi, FPV video, SRD"),
];

/// The narrowest allocation holding `mhz`.
pub fn allocation_at(mhz: f64) -> Option<&'static Band> {
    BANDS
        .iter()
        .filter(|b| mhz >= b.lo_mhz && mhz < b.hi_mhz)
        .min_by(|a, b| (a.hi_mhz - a.lo_mhz).total_cmp(&(b.hi_mhz - b.lo_mhz)))
}
