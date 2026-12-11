// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The SNR that each RustyAirSDR mode needs to decode, as measured by the RustyAirSDR
//! sensitivity sweep (docs/SENSITIVITY.md): the lowest SNR at which at least
//! 90 % of the trials decode, in the noise bandwidth of the mode. The values
//! are for white noise, for the "combined" impairment set (carrier and clock
//! offset, echo, phase noise) and for TU6 Rayleigh fading. They are receiver
//! thresholds from generated signals, not field results. Port of
//! `core/src/prop/mode_snr.cpp`.

/// The thresholds of one mode.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ModeSnr {
    /// The mode id of the sensitivity sweep.
    pub id: &'static str,
    pub name: &'static str,
    /// The bandwidth that the SNR refers to.
    pub bw_hz: f64,
    pub awgn_db: f64,
    pub combined_db: Option<f64>,
    pub fading_db: Option<f64>,
    /// The document that the values come from.
    pub source: &'static str,
}

/// The channel condition of a threshold.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Condition {
    WhiteNoise,
    /// Falls back to white noise.
    Combined,
    /// Falls back to combined.
    Fading,
}

const S: &str = "docs/SENSITIVITY.md";

const fn m(
    id: &'static str,
    name: &'static str,
    bw_hz: f64,
    awgn: f64,
    comb: f64,
    fad: f64,
) -> ModeSnr {
    ModeSnr {
        id,
        name,
        bw_hz,
        awgn_db: awgn,
        combined_db: if comb == N { None } else { Some(comb) },
        fading_db: if fad == N { None } else { Some(fad) },
        source: S,
    }
}

const N: f64 = -999.0;

/// The measured thresholds.
pub const MODE_THRESHOLDS: [ModeSnr; 47] = [
    m("dvbt2", "DVB-T2", 7.61e6, 14.0, 18.0, 20.0),
    m("dvbt", "DVB-T", 7.61e6, 15.0, 16.0, 22.0),
    m("atsc", "ATSC 1.0", 5.38e6, 15.0, 17.0, N),
    m("dab", "DAB / DAB+", 1.536e6, 3.0, 9.0, 5.0),
    m("isdbt", "ISDB-T", 5.57e6, 18.0, 20.0, N),
    m("fm", "FM broadcast (audio)", 200e3, 5.0, 3.0, N),
    m("fm-rds", "FM broadcast (RDS)", 200e3, 16.0, 14.0, 26.0),
    m("hdr-fm", "HD Radio FM", 400e3, 16.0, N, N),
    m("hdr-am", "HD Radio AM", 30e3, 37.0, N, N),
    m("am", "AM (envelope)", 9e3, 27.0, 29.0, N),
    m("am-sync", "AM (synchronous)", 9e3, 27.0, N, N),
    m("ssb", "SSB voice", 2.7e3, 20.0, N, N),
    m("drm", "DRM", 10e3, 16.0, N, 24.0),
    ModeSnr {
        source: "docs/SENSITIVITY-4.0-B2.md",
        ..m("ft8", "FT8", 2500.0, -21.0, N, N)
    },
    m("dvbs2", "DVB-S2", 5e6, 3.0, N, N),
    m("dtmb", "DTMB", 7.56e6, 18.0, 19.0, 23.0),
    m("atv", "Analog TV (PAL B/G)", 7e6, -4.0, N, N),
    m("dmr", "DMR", 12.5e3, 5.0, 3.0, 9.0),
    m("p25", "P25 phase 1", 12.5e3, 6.0, 7.0, 13.0),
    m("nxdn", "NXDN", 6.25e3, 9.0, 9.0, 14.0),
    m("dpmr", "dPMR", 6.25e3, 7.0, 9.0, 12.0),
    m("dstar", "D-STAR", 6.25e3, 8.0, 8.0, 21.0),
    m("m17", "M17", 9e3, 5.0, 5.0, 5.0),
    m("tetrapol", "TETRAPOL", 12.5e3, 10.0, 10.0, 13.0),
    m("adsb", "ADS-B", 2e6, 14.0, 12.0, 22.0),
    m("ais", "AIS", 25e3, 16.0, 18.0, 21.0),
    m("acars", "ACARS", 25e3, 7.0, 5.0, 19.0),
    m("vdl2", "VDL Mode 2", 25e3, 12.0, N, 15.0),
    m("aero", "Inmarsat Aero", 12.5e3, 11.0, N, N),
    m("inmc", "Inmarsat-C", 1.2e3, 0.0, N, N),
    m("iridium", "Iridium", 35e3, 12.0, 15.0, 14.0),
    m("globalstar", "Globalstar", 1.23e6, 0.0, 0.0, -3.0),
    m("orbcomm", "Orbcomm", 10e3, 8.0, 6.0, 17.0),
    m("argos", "Argos", 5e3, 17.0, 10.0, 17.0),
    m("sarsat", "COSPAS-SARSAT", 3e3, 0.0, 0.0, 3.0),
    m("sonde", "Radiosonde", 10e3, 12.0, 9.0, N),
    m("pager", "POCSAG / FLEX", 25e3, 1.0, 1.0, 13.0),
    m("packet", "APRS / AX.25", 25e3, 5.0, 5.0, 21.0),
    m("wisun", "Wi-SUN FAN", 200e3, 10.0, 15.0, 17.0),
    m("halow", "Wi-Fi HaLow", 1e6, 7.0, 8.0, 10.0),
    m("zigbee", "Zigbee", 2e6, 2.0, 7.0, 13.0),
    m("zwave", "Z-Wave", 100e3, 10.0, 13.0, 13.0),
    m("sigfox", "Sigfox", 600.0, 17.0, N, N),
    m("ble", "Bluetooth LE", 1e6, 8.0, 17.0, N),
    m("meteor", "Meteor-M LRPT", 72e3, 8.0, N, N),
    m("hrpt", "MetOp AHRPT", 2.33e6, 8.0, 16.0, N),
    m("goes", "GOES HRIT", 927e3, -1.0, 1.0, N),
];

/// Find the thresholds of a mode id.
pub fn find_mode_threshold(id: &str) -> Option<&'static ModeSnr> {
    MODE_THRESHOLDS.iter().find(|m| m.id == id)
}

impl ModeSnr {
    /// The required SNR for a channel condition, with the fall-backs.
    pub fn required_snr_db(&self, c: Condition) -> f64 {
        let comb = self.combined_db.unwrap_or(self.awgn_db);
        match c {
            Condition::WhiteNoise => self.awgn_db,
            Condition::Combined => comb,
            Condition::Fading => self.fading_db.unwrap_or(comb),
        }
    }

    /// The SNR in another bandwidth: a wider bandwidth needs less SNR per Hz.
    pub fn required_snr_in_db(&self, c: Condition, bw_hz: f64) -> f64 {
        self.required_snr_db(c) + 10.0 * (self.bw_hz / bw_hz.max(1.0)).log10()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_measured_thresholds() {
        let m = find_mode_threshold("dvbs2").unwrap();
        assert!(m.awgn_db == 3.0 && m.bw_hz == 5e6);
        assert_eq!(find_mode_threshold("ft8").unwrap().awgn_db, -21.0);
        assert!(find_mode_threshold("nope").is_none());
        let d = find_mode_threshold("dmr").unwrap();
        assert_eq!(d.required_snr_db(Condition::WhiteNoise), 5.0);
        assert_eq!(d.required_snr_db(Condition::Combined), 3.0);
        assert_eq!(d.required_snr_db(Condition::Fading), 9.0);
        assert_eq!(m.required_snr_db(Condition::Fading), 3.0);
        assert!(MODE_THRESHOLDS.len() >= 40);
        let ids: std::collections::HashSet<_> = MODE_THRESHOLDS.iter().map(|m| m.id).collect();
        assert_eq!(ids.len(), MODE_THRESHOLDS.len());
        let ft8 = find_mode_threshold("ft8").unwrap();
        assert!((ft8.required_snr_in_db(Condition::WhiteNoise, 2500.0) + 21.0).abs() < 1e-9);
    }
}
