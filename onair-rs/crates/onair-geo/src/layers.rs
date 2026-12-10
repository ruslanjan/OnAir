// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The layers of the map, one for each kind of source, as the layer
//! switches of the C++ map (core/src/geo/maplayers.cpp): aircraft, ships,
//! APRS, balloons and sondes, drones, mesh networks, beacons, the rest.

/// A kind of source that puts positions on the map.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Layer {
    Aircraft,
    Ships,
    Aprs,
    Sondes,
    Drones,
    Mesh,
    Beacons,
    Other,
}

impl Layer {
    pub const ALL: [Layer; 8] = [
        Layer::Aircraft,
        Layer::Ships,
        Layer::Aprs,
        Layer::Sondes,
        Layer::Drones,
        Layer::Mesh,
        Layer::Beacons,
        Layer::Other,
    ];

    /// The stable name for a settings file.
    pub fn key(self) -> &'static str {
        match self {
            Layer::Aircraft => "aircraft",
            Layer::Ships => "ships",
            Layer::Aprs => "aprs",
            Layer::Sondes => "sondes",
            Layer::Drones => "drones",
            Layer::Mesh => "mesh",
            Layer::Beacons => "beacons",
            Layer::Other => "other",
        }
    }

    /// The name on the switch.
    pub fn name(self) -> &'static str {
        match self {
            Layer::Aircraft => "Aircraft",
            Layer::Ships => "Ships",
            Layer::Aprs => "APRS",
            Layer::Sondes => "Sondes and balloons",
            Layer::Drones => "Drones",
            Layer::Mesh => "Mesh and LoRa",
            Layer::Beacons => "Distress beacons",
            Layer::Other => "Other",
        }
    }

    /// What the layer holds, for the tooltip.
    pub fn about(self) -> &'static str {
        match self {
            Layer::Aircraft => {
                "ADS-B, UAT, Mode A/C/S, FLARM, OGN, ADS-L, ACARS, VDL, HFDL, Inmarsat Aero"
            }
            Layer::Ships => "AIS, DSC, VDES, NAVTEX",
            Layer::Aprs => "APRS, LoRa APRS, packet radio, CATS",
            Layer::Sondes => "Radiosondes and Horus balloons",
            Layer::Drones => "Drone Remote ID and DJI drones",
            Layer::Mesh => "Meshtastic, MeshCore, MeshCom, LoRaWAN",
            Layer::Beacons => "COSPAS-SARSAT 406 MHz",
            Layer::Other => "Every other mode that gives a position",
        }
    }
}

/// The layer of the positions of a mode (by the id of the mode).
pub fn layer_of(mode: &str) -> Layer {
    let m = mode.to_ascii_lowercase();
    let has = |words: &[&str]| words.iter().any(|w| m.contains(w));
    // the order matters: "lora_aprs" is APRS, "dji_drones" is not AIS
    if has(&["drone", "remote_id"]) {
        Layer::Drones
    } else if has(&["aprs", "packet", "cats", "ax25"]) {
        Layer::Aprs
    } else if has(&["sonde", "horus", "balloon"]) {
        Layer::Sondes
    } else if has(&["sarsat", "epirb"]) {
        Layer::Beacons
    } else if has(&["mesh", "lorawan"]) {
        Layer::Mesh
    } else if has(&[
        "adsb", "ads_b", "ads_l", "uat", "mode_a", "mode_s", "flarm", "ogn", "acars", "vdl",
        "hfdl", "aero",
    ]) {
        Layer::Aircraft
    } else if m == "ais" || m.starts_with("ais_") || has(&["dsc", "vdes", "navtex"]) {
        Layer::Ships
    } else {
        Layer::Other
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn modes_go_to_their_layers() {
        for (mode, layer) in [
            ("adsb", Layer::Aircraft),
            ("uat", Layer::Aircraft),
            ("mode_a_c", Layer::Aircraft),
            ("vdl2", Layer::Aircraft),
            ("inmarsat_aero", Layer::Aircraft),
            ("ogn_tracker", Layer::Aircraft),
            ("ais", Layer::Ships),
            ("dsc", Layer::Ships),
            ("aprs", Layer::Aprs),
            ("lora_aprs", Layer::Aprs),
            ("hf_packet_300_bd", Layer::Aprs),
            ("radiosonde", Layer::Sondes),
            ("horus_balloons", Layer::Sondes),
            ("dji_drones", Layer::Drones),
            ("drone_remote_id", Layer::Drones),
            ("meshtastic", Layer::Mesh),
            ("lorawan", Layer::Mesh),
            ("cospas_sarsat_406_mhz", Layer::Beacons),
            ("ft8", Layer::Other),
            ("cell_towers", Layer::Other),
        ] {
            assert_eq!(layer_of(mode), layer, "{mode}");
        }
        assert_eq!(Layer::ALL.len(), 8);
        let keys: std::collections::HashSet<&str> = Layer::ALL.iter().map(|l| l.key()).collect();
        assert_eq!(keys.len(), 8, "the keys are different");
    }
}
