// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The LoRa settings of the protocols. Sources: meshtastic/firmware src/mesh/RadioInterface.cpp (regions, slot hash),
//! src/mesh/MeshRadio.h (modemPresetToParams, wide LoRa), src/DisplayFormatters.cpp (preset names); api.meshcore.nz/api/v1/config
//! (MeshCore community presets, fetched 2026-10-13), MeshCore src/helpers/radiolib (sync word 0x12, preamble 32 up to SF8);
//! LoRa APRS iGate / tracker configurations; MeshCom country_profile.cpp; LoRaWAN RP002-1.0.4. Port of mesh_proto.cpp,
//! mesh_presets_data.cpp, mesh_proto_aprs.cpp and mesh_proto_lorawan.cpp.

use crate::phy::code::auto_ldro;

/// The protocols.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Proto {
    Meshtastic,
    MeshCore,
    LoraAprs,
    MeshCom,
    Lorawan,
}

impl Proto {
    pub fn name(self) -> &'static str {
        match self {
            Proto::Meshtastic => "Meshtastic",
            Proto::MeshCore => "MeshCore",
            Proto::LoraAprs => "LoRa APRS",
            Proto::MeshCom => "MeshCom",
            Proto::Lorawan => "LoRaWAN",
        }
    }
}

/// One LoRa setting of a plan.
#[derive(Clone, Debug, PartialEq)]
pub struct Setting {
    pub name: String,
    pub freq_hz: f64,
    pub sf: u32,
    pub bw_hz: f64,
    pub cr: u32,
    pub preamble: u32,
    pub sync: u8,
    pub ldro: bool,
}

impl Setting {
    pub fn new(
        name: impl Into<String>,
        freq_hz: f64,
        sf: u32,
        bw_hz: f64,
        cr: u32,
        preamble: u32,
        sync: u8,
    ) -> Self {
        Setting {
            name: name.into(),
            freq_hz,
            sf,
            bw_hz,
            cr,
            preamble,
            sync,
            ldro: auto_ldro(sf, bw_hz),
        }
    }
}

// ---------------------------------------------------------------- Meshtastic

struct PresetRow {
    name: &'static str,
    sf: u32,
    bw_khz: f64,
    cr: u32,
    /// The default channel name, when not `name`.
    channel: Option<&'static str>,
    fixed_hz: f64,
}

const fn pr(name: &'static str, sf: u32, bw_khz: f64, cr: u32) -> PresetRow {
    PresetRow {
        name,
        sf,
        bw_khz,
        cr,
        channel: None,
        fixed_hz: 0.0,
    }
}

const PRESETS: &[PresetRow] = &[
    pr("LongFast", 11, 250.0, 5),
    pr("LongSlow", 12, 125.0, 8),
    pr("MediumSlow", 10, 250.0, 5),
    pr("MediumFast", 9, 250.0, 5),
    pr("ShortSlow", 8, 250.0, 5),
    pr("ShortFast", 7, 250.0, 5),
    PresetRow {
        name: "LongModerate",
        sf: 11,
        bw_khz: 125.0,
        cr: 8,
        channel: Some("LongMod"),
        fixed_hz: 0.0,
    },
    pr("ShortTurbo", 7, 500.0, 5),
    pr("LongTurbo", 11, 500.0, 8),
    // Finnish EU2 setup: a user preset with an override frequency in EU_868
    PresetRow {
        name: "EdgeFastLow",
        sf: 8,
        bw_khz: 62.5,
        cr: 8,
        channel: None,
        fixed_hz: 869431274.4140625,
    },
];

/// The preset names (firmware order, LongFast first).
pub fn meshtastic_presets() -> Vec<&'static str> {
    PRESETS.iter().map(|p| p.name).collect()
}

/// The names that carry the default key on the default channel (Channels::getName: the preset's display name).
pub const MESHTASTIC_DEFAULT_CHANNELS: &[&str] = &[
    "LongFast",
    "LongSlow",
    "LongTurbo",
    "LongMod",
    "LongModerate",
    "MediumFast",
    "MediumSlow",
    "ShortFast",
    "ShortSlow",
    "ShortTurbo",
    "EdgeFastLow",
];

struct Region {
    name: &'static str,
    start: f64,
    end: f64,
    wide: bool,
}

const fn rg(name: &'static str, start: f64, end: f64) -> Region {
    Region {
        name,
        start,
        end,
        wide: false,
    }
}

// RadioInterface.cpp regions[] (MHz)
const REGIONS: &[Region] = &[
    rg("US", 902.0, 928.0),
    rg("EU_433", 433.0, 434.0),
    rg("EU_868", 869.4, 869.65),
    rg("CN", 470.0, 510.0),
    rg("JP", 920.5, 923.5),
    rg("ANZ", 915.0, 928.0),
    rg("ANZ_433", 433.05, 434.79),
    rg("RU", 868.7, 869.2),
    rg("KR", 920.0, 923.0),
    rg("TW", 920.0, 925.0),
    rg("IN", 865.0, 867.0),
    rg("NZ_865", 864.0, 868.0),
    rg("TH", 920.0, 925.0),
    rg("UA_433", 433.0, 434.7),
    rg("UA_868", 868.0, 868.6),
    rg("MY_433", 433.0, 435.0),
    rg("MY_919", 919.0, 924.0),
    rg("SG_923", 917.0, 925.0),
    rg("PH_433", 433.0, 434.7),
    rg("PH_868", 868.0, 869.4),
    rg("PH_915", 915.0, 918.0),
    rg("KZ_433", 433.075, 434.775),
    rg("KZ_863", 863.0, 868.0),
    rg("NP_865", 865.0, 868.0),
    rg("BR_902", 902.0, 907.5),
    Region {
        name: "LORA_24",
        start: 2400.0,
        end: 2483.5,
        wide: true,
    },
];

pub fn meshtastic_regions() -> Vec<&'static str> {
    REGIONS.iter().map(|r| r.name).collect()
}

fn key(s: &str) -> String {
    s.chars()
        .filter(|c| !matches!(c, '_' | ' ' | '-'))
        .flat_map(|c| c.to_lowercase())
        .collect()
}

fn djb2(s: &str) -> u32 {
    s.bytes().fold(5381u32, |h, c| {
        h.wrapping_shl(5).wrapping_add(h).wrapping_add(c as u32)
    })
}

/// MeshRadio.h wide_lora (2.4 GHz SX128x): 1625 kHz for the 500 kHz presets, 406.25 for 125, else 812.5.
fn preset_bw_khz(bw: f64, wide: bool) -> f64 {
    if !wide {
        bw
    } else if bw >= 500.0 {
        1625.0
    } else if bw <= 125.0 {
        406.25
    } else {
        812.5
    }
}

/// A preset in a region: the slot frequency (numChannels = floor(span / bw), slot = djb2(channel name) % numChannels) and the
/// LoRa settings (preamble 16, sync word 0x2B). None for an unknown region or preset.
pub fn meshtastic_setting(region: &str, preset: &str) -> Option<Setting> {
    let g = REGIONS.iter().find(|g| key(g.name) == key(region))?;
    let k = key(preset);
    let p = PRESETS
        .iter()
        .find(|p| key(p.name) == k || (k == "longmod" && p.name == "LongModerate"))?;
    let bw = preset_bw_khz(p.bw_khz, g.wide) / 1000.0;
    let f = if p.fixed_hz > 0.0 && key(g.name) == "eu868" {
        p.fixed_hz.round()
    } else {
        if g.end - g.start < bw {
            return None;
        }
        let n = ((g.end - g.start) / bw + 1e-9).floor() as u32;
        if n == 0 {
            return None;
        }
        let slot = djb2(p.channel.unwrap_or(p.name)) % n;
        ((g.start + bw / 2.0 + slot as f64 * bw) * 1e6).round()
    };
    Some(Setting::new(p.name, f, p.sf, bw * 1e6, p.cr, 16, 0x2B))
}

// ---------------------------------------------------------------- MeshCore

/// A MeshCore community preset (title, region, MHz, kHz, SF, CR).
pub struct CorePreset {
    pub title: &'static str,
    pub region: &'static str,
    pub mhz: f64,
    pub bw_khz: f64,
    pub sf: u32,
    pub cr: u32,
}

const fn cp(
    title: &'static str,
    region: &'static str,
    mhz: f64,
    bw_khz: f64,
    sf: u32,
    cr: u32,
) -> CorePreset {
    CorePreset {
        title,
        region,
        mhz,
        bw_khz,
        sf,
        cr,
    }
}

/// api.meshcore.nz/api/v1/config, fetched 2026-10-13, plus the 2.4 GHz setting of the C++ app's custom buttons.
pub const CORE_PRESETS: &[CorePreset] = &[
    cp("EU/UK (Narrow)", "Europe", 869.618, 62.5, 8, 8),
    cp("Australia", "Oceania", 915.800, 250.0, 10, 5),
    cp("Australia (Narrow)", "Oceania", 916.575, 62.5, 7, 7),
    cp("Australia (Mid)", "Oceania", 915.075, 125.0, 9, 5),
    cp("Australia: SA, WA", "Oceania", 923.125, 62.5, 8, 8),
    cp("Australia: QLD", "Oceania", 923.125, 62.5, 8, 5),
    cp("Brazil", "South America", 923.125, 62.5, 8, 8),
    cp("Canada", "North America", 910.525, 62.5, 7, 5),
    cp("Costa Rica", "North America", 910.525, 125.0, 11, 5),
    cp("EU/UK (Deprecated)", "Europe", 869.525, 250.0, 11, 5),
    cp("Czech Republic (Narrow)", "Europe", 869.432, 62.5, 7, 5),
    cp("EU 433MHz (Long Range)", "Europe", 433.650, 250.0, 11, 5),
    cp("EU 433MHz (Narrow)", "Europe", 433.650, 62.5, 8, 8),
    cp("Hungary", "Europe", 869.618, 62.5, 7, 5),
    cp("Netherlands", "Europe", 869.618, 62.5, 7, 5),
    cp("Netherlands (Limburg)", "Europe", 869.618, 62.5, 8, 8),
    cp("New Zealand (Narrow)", "Oceania", 917.375, 62.5, 7, 5),
    cp("New Zealand (Gisborne)", "Oceania", 917.375, 250.0, 11, 5),
    cp("Portugal 433", "Europe", 433.375, 62.5, 9, 6),
    cp("Portugal 868", "Europe", 869.618, 62.5, 7, 6),
    cp("Slovakia", "Europe", 869.618, 62.5, 7, 5),
    cp("Switzerland", "Europe", 869.618, 62.5, 8, 8),
    cp("USA", "North America", 910.525, 62.5, 7, 5),
    cp(
        "USA - Southern California",
        "North America",
        927.875,
        62.5,
        7,
        5,
    ),
    cp("Vietnam (Narrow)", "Asia", 920.250, 62.5, 8, 5),
    cp("Vietnam (Deprecated)", "Asia", 920.250, 250.0, 11, 5),
    cp("2.4 GHz", "2.4 GHz", 2450.0, 812.5, 10, 5),
];

pub const CORE_REGIONS: &[&str] = &[
    "Europe",
    "North America",
    "Oceania",
    "South America",
    "Asia",
    "2.4 GHz",
];

/// The receiver's LoRa setting of a MeshCore preset (sync word 0x12, preamble 32 up to SF8, else 16).
pub fn core_setting(p: &CorePreset) -> Setting {
    Setting::new(
        p.title,
        (p.mhz * 1e6).round(),
        p.sf,
        p.bw_khz * 1e3,
        p.cr,
        if p.sf <= 8 { 32 } else { 16 },
        0x12,
    )
}

// ---------------------------------------------------------------- LoRa APRS, MeshCom, LoRaWAN

/// LoRa APRS (125 kHz, preamble 8, sync word 0x12).
pub fn lora_aprs_presets() -> Vec<Setting> {
    [
        ("LoRa APRS EU", 433.775, 12, 5),
        ("LoRa APRS PL", 434.855, 9, 7),
        ("LoRa APRS UK", 439.9125, 12, 5),
        ("LoRa APRS 915", 915.0, 12, 5),
    ]
    .iter()
    .map(|&(n, f, sf, cr)| Setting::new(n, f * 1e6, sf, 125e3, cr, 8, 0x12))
    .collect()
}

/// MeshCom (country_profile.cpp: CR 4/6, sync word 0x2B).
pub fn meshcom_presets() -> Vec<Setting> {
    [
        ("MeshCom EU", 433.175, 250.0, 11, 32),
        ("MeshCom UK", 439.9125, 125.0, 10, 8),
        ("MeshCom LA", 433.925, 125.0, 10, 8),
        ("MeshCom 868", 869.525, 250.0, 11, 8),
        ("MeshCom 915", 906.875, 250.0, 11, 8),
        ("MeshCom VR2", 435.775, 250.0, 11, 8),
        ("MeshCom 435", 435.750, 250.0, 11, 8),
        ("MeshCom 436", 436.250, 250.0, 11, 8),
        ("MeshCom 442", 442.000, 250.0, 11, 8),
    ]
    .iter()
    .map(|&(n, f, bw, sf, pre)| Setting::new(n, f * 1e6, sf, bw * 1e3, 6, pre, 0x2B))
    .collect()
}

/// LoRaWAN uplink channels: EU868 (868.1, 868.3, 868.5, 867.1 - 867.9 MHz, SF7 - SF12 at 125 kHz, SF7 at 250 kHz on 868.3) or
/// US915 (902.3 + 0.2 n MHz, SF7 - SF10, and the 500 kHz channels at SF8). CR 4/5, preamble 8, public sync word 0x34.
pub fn lorawan_plan(us: bool) -> Vec<Setting> {
    let mut v = Vec::new();
    let mut add = |mhz: f64, sf: u32, bw: f64| {
        v.push(Setting::new(
            format!("LoRaWAN {mhz:.1}"),
            (mhz * 1e6).round(),
            sf,
            bw,
            5,
            8,
            0x34,
        ))
    };
    if us {
        for c in 0..64 {
            for sf in 7..=10 {
                add(902.3 + 0.2 * c as f64, sf, 125e3);
            }
        }
        for c in 0..8 {
            add(903.0 + 1.6 * c as f64, 8, 500e3);
        }
    } else {
        for f in [868.1, 868.3, 868.5, 867.1, 867.3, 867.5, 867.7, 867.9] {
            for sf in 7..=12 {
                add(f, sf, 125e3);
            }
        }
        add(868.3, 7, 250e3);
    }
    v
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn meshtastic_slots() {
        // the firmware's known slots: LongFast in EU_868 is 869.525 MHz, in US 906.875 MHz
        assert_eq!(
            meshtastic_setting("EU_868", "LongFast").unwrap().freq_hz,
            869.525e6
        );
        assert_eq!(
            meshtastic_setting("US", "LongFast").unwrap().freq_hz,
            906.875e6
        );
        let w = meshtastic_setting("LORA_24", "LongFast").unwrap();
        assert_eq!(w.bw_hz, 812.5e3);
        assert!(w.freq_hz > 2.4e9 && w.freq_hz < 2.4835e9);
        assert!(meshtastic_setting("EU_868", "NoSuch").is_none());
        let s = meshtastic_setting("EU868", "longmod").unwrap();
        assert_eq!((s.sf, s.cr), (11, 8));
        assert!(meshtastic_setting("EU_868", "LongSlow").unwrap().ldro);
    }
}
