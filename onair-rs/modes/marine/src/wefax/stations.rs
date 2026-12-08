// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! HF radiofax stations and their broadcast times (port of core/src/marine/marine_wefax_stations.cpp). Source: the NOAA
//! "Worldwide Marine Radiofacsimile Broadcast Schedules" and the stations' own schedules; the times are approximate.

/// A radiofax station.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Station {
    pub id: &'static str,
    pub name: &'static str,
    pub callsign: &'static str,
    pub country: &'static str,
    pub region: &'static str,
    /// Assigned (carrier) frequencies, kHz; the USB dial is 1.9 kHz below.
    pub carrier_khz: &'static [f64],
}

/// A scheduled chart: station id, start (minutes after 00:00 UTC), lpm, IOC, product.
pub type Broadcast = (&'static str, u32, i32, i32, &'static str);

pub const STATIONS: &[Station] = &[
    Station {
        id: "DDK",
        name: "DWD Pinneberg (Hamburg)",
        callsign: "DDH3 DDK3 DDK6",
        country: "Germany",
        region: "Europe",
        carrier_khz: &[3855.0, 7880.0, 13882.5],
    },
    Station {
        id: "GYA",
        name: "Northwood (UK Met Office / Royal Navy)",
        callsign: "GYA",
        country: "United Kingdom",
        region: "Europe",
        carrier_khz: &[2618.5, 4610.0, 8040.0, 11086.5],
    },
    Station {
        id: "SVJ4",
        name: "Athens",
        callsign: "SVJ4",
        country: "Greece",
        region: "Europe",
        carrier_khz: &[4481.0, 8105.0],
    },
    Station {
        id: "TAH",
        name: "Istanbul (Turkish Met Service)",
        callsign: "TAH",
        country: "Turkey",
        region: "Europe",
        carrier_khz: &[3377.0, 6825.0],
    },
    Station {
        id: "RBW",
        name: "Murmansk",
        callsign: "RBW41",
        country: "Russia",
        region: "Europe",
        carrier_khz: &[6445.5, 7907.0],
    },
    Station {
        id: "NMF",
        name: "Boston (NOAA / USCG)",
        callsign: "NMF",
        country: "United States",
        region: "North America",
        carrier_khz: &[4235.0, 6340.5, 9110.0, 12750.0],
    },
    Station {
        id: "NMG",
        name: "New Orleans (NOAA / USCG)",
        callsign: "NMG",
        country: "United States",
        region: "North America",
        carrier_khz: &[4317.9, 8503.9, 12789.9, 17146.4],
    },
    Station {
        id: "NMC",
        name: "Point Reyes (NOAA / USCG)",
        callsign: "NMC",
        country: "United States",
        region: "North America",
        carrier_khz: &[4346.0, 8682.0, 12786.0, 17151.2, 22527.0],
    },
    Station {
        id: "NOJ",
        name: "Kodiak (NOAA / USCG)",
        callsign: "NOJ",
        country: "United States",
        region: "North America",
        carrier_khz: &[2054.0, 4298.0, 8459.0, 12412.5],
    },
    Station {
        id: "KVM70",
        name: "Honolulu (NOAA)",
        callsign: "KVM70",
        country: "United States",
        region: "Oceania",
        carrier_khz: &[9982.5, 11090.0, 16135.0, 23331.5],
    },
    Station {
        id: "CFH",
        name: "Halifax (Canadian Forces)",
        callsign: "CFH",
        country: "Canada",
        region: "North America",
        carrier_khz: &[4271.0, 6496.4, 10536.0, 13510.0],
    },
    Station {
        id: "VCO",
        name: "Sydney, Nova Scotia (CCG)",
        callsign: "VCO",
        country: "Canada",
        region: "North America",
        carrier_khz: &[4416.0, 6915.1],
    },
    Station {
        id: "VFF",
        name: "Iqaluit (CCG, summer)",
        callsign: "VFF",
        country: "Canada",
        region: "North America",
        carrier_khz: &[3253.0, 7710.0],
    },
    Station {
        id: "VFA",
        name: "Inuvik (CCG, summer)",
        callsign: "VFA",
        country: "Canada",
        region: "North America",
        carrier_khz: &[4292.0, 8457.8],
    },
    Station {
        id: "JMH",
        name: "Tokyo (Japan Meteorological Agency)",
        callsign: "JMH",
        country: "Japan",
        region: "Asia",
        carrier_khz: &[3622.5, 7795.0, 13988.5],
    },
    Station {
        id: "JFX",
        name: "Kagoshima (Japan Coast Guard)",
        callsign: "JFX",
        country: "Japan",
        region: "Asia",
        carrier_khz: &[4274.0, 8658.0, 13074.0, 16907.5, 22559.6],
    },
    Station {
        id: "HLL2",
        name: "Seoul (KMA)",
        callsign: "HLL2",
        country: "South Korea",
        region: "Asia",
        carrier_khz: &[3585.0, 5857.5, 7433.5, 9165.0, 13570.0],
    },
    Station {
        id: "BAF",
        name: "Beijing",
        callsign: "BAF",
        country: "China",
        region: "Asia",
        carrier_khz: &[5526.9, 8121.9, 10116.9, 14366.9, 16025.9, 18236.9],
    },
    Station {
        id: "XSG",
        name: "Shanghai",
        callsign: "XSG",
        country: "China",
        region: "Asia",
        carrier_khz: &[4170.0, 8302.0, 12382.0, 16559.0],
    },
    Station {
        id: "XSQ",
        name: "Guangzhou",
        callsign: "XSQ",
        country: "China",
        region: "Asia",
        carrier_khz: &[4199.8, 8412.5, 12629.3, 16826.3],
    },
    Station {
        id: "BMF",
        name: "Taipei",
        callsign: "BMF",
        country: "Taiwan",
        region: "Asia",
        carrier_khz: &[4616.0, 8140.0, 13900.0, 18560.0],
    },
    Station {
        id: "HSW64",
        name: "Bangkok (Thai Navy)",
        callsign: "HSW64",
        country: "Thailand",
        region: "Asia",
        carrier_khz: &[7395.0],
    },
    Station {
        id: "VMC",
        name: "Charleville (Bureau of Meteorology)",
        callsign: "VMC",
        country: "Australia",
        region: "Oceania",
        carrier_khz: &[2628.0, 5100.0, 11030.0, 13920.0, 20469.0],
    },
    Station {
        id: "VMW",
        name: "Wiluna (Bureau of Meteorology)",
        callsign: "VMW",
        country: "Australia",
        region: "Oceania",
        carrier_khz: &[5755.0, 7535.0, 10555.0, 15615.0, 18060.0],
    },
    Station {
        id: "ZKLF",
        name: "Wellington (MetService)",
        callsign: "ZKLF",
        country: "New Zealand",
        region: "Oceania",
        carrier_khz: &[3247.4, 5807.0, 9459.0, 13550.5, 16340.1],
    },
    Station {
        id: "CBV",
        name: "Valparaiso (Chilean Navy)",
        callsign: "CBV",
        country: "Chile",
        region: "South America",
        carrier_khz: &[4228.0, 8677.0, 17146.4],
    },
    Station {
        id: "CBM",
        name: "Punta Arenas, Magallanes (Chilean Navy)",
        callsign: "CBM",
        country: "Chile",
        region: "South America",
        carrier_khz: &[4322.0, 8696.0],
    },
    Station {
        id: "ZSJ",
        name: "Cape Town (South African Navy)",
        callsign: "ZSJ",
        country: "South Africa",
        region: "Africa",
        carrier_khz: &[4014.0, 7508.0, 13538.0, 18238.0],
    },
];

pub const BROADCASTS: &[Broadcast] = &[
    (
        "DDK",
        270,
        120,
        576,
        "Surface analysis, North Atlantic and Europe",
    ),
    ("DDK", 630, 120, 576, "Surface analysis"),
    ("DDK", 990, 120, 576, "Surface analysis"),
    ("DDK", 1350, 120, 576, "Surface analysis"),
    ("DDK", 540, 120, 576, "Sea state / wave forecast"),
    ("GYA", 180, 120, 576, "Surface analysis"),
    ("GYA", 540, 120, 576, "Surface analysis"),
    ("GYA", 900, 120, 576, "Surface analysis"),
    ("GYA", 1260, 120, 576, "Surface analysis"),
    ("GYA", 600, 120, 576, "Sea and swell forecast"),
    ("SVJ4", 540, 120, 576, "Surface analysis, Mediterranean"),
    ("SVJ4", 960, 120, 576, "Surface forecast"),
    ("NMF", 150, 120, 576, "Surface analysis, Atlantic"),
    ("NMF", 495, 120, 576, "Surface analysis"),
    ("NMF", 840, 120, 576, "Surface analysis"),
    ("NMF", 1185, 120, 576, "Surface analysis"),
    ("NMG", 0, 120, 576, "Tropical surface analysis"),
    ("NMG", 360, 120, 576, "Tropical surface analysis"),
    ("NMG", 720, 120, 576, "Tropical surface analysis"),
    ("NMG", 1080, 120, 576, "Tropical surface analysis"),
    ("NMC", 100, 120, 576, "Surface analysis, Pacific"),
    ("NMC", 460, 120, 576, "Surface analysis"),
    ("NMC", 820, 120, 576, "Surface analysis"),
    ("NMC", 1180, 120, 576, "Surface analysis"),
    ("NOJ", 240, 120, 576, "Surface analysis, Alaska"),
    ("NOJ", 960, 120, 576, "Surface analysis"),
    ("KVM70", 90, 120, 576, "Surface analysis, Pacific"),
    ("KVM70", 810, 120, 576, "Surface analysis"),
    ("CFH", 180, 120, 576, "Surface analysis"),
    ("CFH", 900, 120, 576, "Surface analysis"),
    ("JMH", 180, 120, 576, "Asia surface analysis"),
    ("JMH", 540, 120, 576, "Asia surface analysis"),
    ("JMH", 900, 120, 576, "Asia surface analysis"),
    ("JMH", 1260, 120, 576, "Asia surface analysis"),
    ("HLL2", 210, 120, 576, "Surface analysis"),
    ("HLL2", 930, 120, 576, "Surface analysis"),
    ("BMF", 120, 120, 576, "Surface analysis"),
    ("VMC", 90, 120, 576, "MSL analysis, Australia"),
    ("VMC", 450, 120, 576, "MSL analysis"),
    ("VMC", 810, 120, 576, "MSL analysis"),
    ("VMC", 1170, 120, 576, "MSL analysis"),
    ("VMW", 120, 120, 576, "MSL analysis, Indian Ocean"),
    ("VMW", 840, 120, 576, "MSL analysis"),
    ("ZKLF", 60, 120, 576, "MSL analysis, Southwest Pacific"),
    ("ZKLF", 780, 120, 576, "MSL analysis"),
    ("CBV", 660, 120, 576, "Surface analysis, Southeast Pacific"),
    ("CBV", 1380, 120, 576, "Surface analysis"),
    ("ZSJ", 360, 120, 576, "Surface analysis, South Atlantic"),
    ("ZSJ", 1080, 120, 576, "Surface analysis"),
];

/// The station and its carrier for a USB dial frequency (Hz), within 1 kHz.
pub fn station_at(dial_hz: f64) -> Option<(&'static Station, f64)> {
    if !dial_hz.is_finite() {
        return None;
    }
    let carrier = dial_hz / 1e3 + 1.9;
    STATIONS.iter().find_map(|s| {
        s.carrier_khz
            .iter()
            .find(|&&c| (c - carrier).abs() <= 1.0)
            .map(|&c| (s, c))
    })
}

/// The chart a station sends near `minute_utc` (within 20 minutes of its start).
pub fn broadcast_near(station: &str, minute_utc: u32) -> Option<&'static Broadcast> {
    BROADCASTS.iter().find(|b| {
        let d = (i64::from(b.1) - i64::from(minute_utc)).rem_euclid(1440);
        b.0 == station && (d <= 20 || d >= 1440 - 20)
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn finds_station() {
        let (s, c) = station_at(7_878_100.0).unwrap();
        assert_eq!(s.id, "DDK");
        assert!((c - 7880.0).abs() < 1e-9);
        assert!(station_at(1e6).is_none());
        assert!(station_at(f64::NAN).is_none());
        assert_eq!(
            broadcast_near("GYA", 9 * 60 + 5).map(|b| b.4),
            Some("Surface analysis")
        );
    }
}
