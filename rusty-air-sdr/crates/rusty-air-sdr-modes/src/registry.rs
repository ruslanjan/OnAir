// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The list of all modes. `MODULES` is the only place that names the mode
//! modules; everything else asks this registry.

use crate::ModeDef;
use rusty_air_sdr_core::{GROUPS, Generator, ModeId, ModeInfo, Receiver};
use std::sync::LazyLock;

/// Every mode module's `MODES`, one line each (any order: [`all`] sorts by
/// group). The integrator adds a line here for each new module. A mode crate
/// is behind the Cargo feature of its group (see [`BUILD_GROUPS`]).
const MODULES: &[&[ModeDef]] = &[
    #[cfg(feature = "tv")]
    rusty_air_sdr_mode_cmmb::MODES,
    #[cfg(feature = "tv")]
    rusty_air_sdr_mode_atv::MODES,
    #[cfg(feature = "tv")]
    rusty_air_sdr_mode_dvbc::MODES,
    #[cfg(feature = "tv")]
    rusty_air_sdr_mode_dvbsh::MODES,
    #[cfg(feature = "tv")]
    rusty_air_sdr_mode_dtmb::MODES,
    #[cfg(feature = "tv")]
    rusty_air_sdr_mode_dvbs::MODES,
    #[cfg(feature = "tv")]
    rusty_air_sdr_mode_isdbt::MODES,
    #[cfg(feature = "tv")]
    rusty_air_sdr_mode_atsc3::MODES,
    #[cfg(feature = "tv")]
    rusty_air_sdr_mode_atsc::MODES,
    #[cfg(feature = "tv")]
    rusty_air_sdr_mode_dvbt::MODES,
    #[cfg(feature = "tv")]
    rusty_air_sdr_mode_tvcore::MODES,
    #[cfg(feature = "custom")]
    rusty_air_sdr_mode_modebuilder::MODES,
    #[cfg(feature = "custom")]
    rusty_air_sdr_mode_kaws::MODES,
    #[cfg(feature = "custom")]
    rusty_air_sdr_mode_kaal::MODES,
    #[cfg(feature = "custom")]
    rusty_air_sdr_mode_plugins::MODES,
    #[cfg(feature = "tools")]
    rusty_air_sdr_mode_wb::MODES,
    #[cfg(feature = "hf")]
    rusty_air_sdr_mode_hfbeacon::MODES,
    #[cfg(feature = "hf")]
    rusty_air_sdr_mode_cishf::MODES,
    #[cfg(feature = "hf")]
    rusty_air_sdr_mode_pactor::MODES,
    #[cfg(feature = "hf")]
    rusty_air_sdr_mode_hfutil::MODES,
    #[cfg(feature = "ham")]
    rusty_air_sdr_mode_general::MODES,
    #[cfg(feature = "ham")]
    rusty_air_sdr_mode_ifkp::MODES,
    #[cfg(feature = "ham")]
    rusty_air_sdr_mode_cw::MODES,
    #[cfg(feature = "ham")]
    rusty_air_sdr_mode_fldigi::MODES,
    #[cfg(feature = "ham")]
    rusty_air_sdr_mode_wsjt::MODES,
    #[cfg(feature = "iot")]
    rusty_air_sdr_mode_wifi::MODES,
    #[cfg(feature = "iot")]
    rusty_air_sdr_mode_nrf24::MODES,
    #[cfg(feature = "iot")]
    rusty_air_sdr_mode_zigbee::MODES,
    #[cfg(feature = "iot")]
    rusty_air_sdr_mode_halow::MODES,
    #[cfg(feature = "iot")]
    rusty_air_sdr_mode_mesh::MODES,
    #[cfg(feature = "iot")]
    rusty_air_sdr_mode_dect::MODES,
    #[cfg(feature = "iot")]
    rusty_air_sdr_mode_ism::MODES,
    #[cfg(feature = "pagers")]
    rusty_air_sdr_mode_pager::MODES,
    #[cfg(feature = "cellular")]
    rusty_air_sdr_mode_tdscdma::MODES,
    #[cfg(feature = "cellular")]
    rusty_air_sdr_mode_cell::MODES,
    #[cfg(feature = "two-way")]
    rusty_air_sdr_mode_mpt1327::MODES,
    #[cfg(feature = "two-way")]
    rusty_air_sdr_mode_chanvoice::MODES,
    #[cfg(feature = "digital-voice")]
    rusty_air_sdr_mode_dmr::MODES,
    #[cfg(feature = "weather")]
    rusty_air_sdr_mode_sferics::MODES,
    #[cfg(feature = "weather")]
    rusty_air_sdr_mode_hamsci::MODES,
    #[cfg(feature = "weather")]
    rusty_air_sdr_mode_ssdv::MODES,
    #[cfg(feature = "weather")]
    rusty_air_sdr_mode_sonde::MODES,
    #[cfg(feature = "satellite")]
    rusty_air_sdr_mode_fy3::MODES,
    #[cfg(feature = "satellite")]
    rusty_air_sdr_mode_xband::MODES,
    #[cfg(feature = "satellite")]
    rusty_air_sdr_mode_fygeo::MODES,
    #[cfg(feature = "satellite")]
    rusty_air_sdr_mode_wxsat::MODES,
    #[cfg(feature = "satellite")]
    rusty_air_sdr_mode_sarsat::MODES,
    #[cfg(feature = "satellite")]
    rusty_air_sdr_mode_sd3::MODES,
    #[cfg(feature = "satellite")]
    rusty_air_sdr_mode_cubesat::MODES,
    #[cfg(feature = "satellite")]
    rusty_air_sdr_mode_globalstar::MODES,
    #[cfg(feature = "satellite")]
    rusty_air_sdr_mode_satmisc::MODES,
    #[cfg(feature = "satellite")]
    rusty_air_sdr_mode_iridium::MODES,
    #[cfg(feature = "satellite")]
    rusty_air_sdr_mode_bgan::MODES,
    #[cfg(feature = "marine")]
    rusty_air_sdr_mode_dgps::MODES,
    #[cfg(feature = "marine")]
    rusty_air_sdr_mode_gnss::MODES,
    #[cfg(feature = "marine")]
    rusty_air_sdr_mode_marine::MODES,
    #[cfg(feature = "aircraft")]
    rusty_air_sdr_mode_dji::MODES,
    #[cfg(feature = "aircraft")]
    rusty_air_sdr_mode_uplink::MODES,
    #[cfg(feature = "aircraft")]
    rusty_air_sdr_mode_airband::MODES,
    #[cfg(feature = "aircraft")]
    rusty_air_sdr_mode_vdl2::MODES,
    #[cfg(feature = "aircraft")]
    rusty_air_sdr_mode_hfdl::MODES,
    #[cfg(feature = "broadcast")]
    rusty_air_sdr_mode_hdr::MODES,
    #[cfg(feature = "broadcast")]
    rusty_air_sdr_mode_drm::MODES,
    #[cfg(feature = "broadcast")]
    rusty_air_sdr_mode_dab::MODES,
    #[cfg(feature = "tools")]
    rusty_air_sdr_mode_x40c::MODES,
    #[cfg(feature = "tools")]
    rusty_air_sdr_mode_x40b::MODES,
    #[cfg(feature = "tools")]
    rusty_air_sdr_mode_x40a::MODES,
    crate::analog::MODES,
    crate::ais::MODES,
    crate::aprs::MODES,
    crate::adsb::MODES,
    crate::pocsag::MODES,
    crate::acars::MODES,
];

/// The Cargo feature of each group of mode crates, and whether this build
/// has it (`Cargo.toml` of this crate, `docs/BUILD_FEATURES.md`). The modes of
/// this crate itself (FM, NFM, AM, USB, LSB, ADS-B, AIS, APRS, POCSAG, ACARS)
/// are in every build.
pub const BUILD_GROUPS: &[(&str, bool)] = &[
    ("tv", cfg!(feature = "tv")),
    ("broadcast", cfg!(feature = "broadcast")),
    ("aircraft", cfg!(feature = "aircraft")),
    ("marine", cfg!(feature = "marine")),
    ("satellite", cfg!(feature = "satellite")),
    ("weather", cfg!(feature = "weather")),
    ("digital-voice", cfg!(feature = "digital-voice")),
    ("two-way", cfg!(feature = "two-way")),
    ("cellular", cfg!(feature = "cellular")),
    ("pagers", cfg!(feature = "pagers")),
    ("iot", cfg!(feature = "iot")),
    ("ham", cfg!(feature = "ham")),
    ("hf", cfg!(feature = "hf")),
    ("tools", cfg!(feature = "tools")),
    ("custom", cfg!(feature = "custom")),
];

/// The feature groups that this build does not have (empty in a full build).
pub fn missing_groups() -> Vec<&'static str> {
    BUILD_GROUPS
        .iter()
        .filter(|g| !g.1)
        .map(|g| g.0)
        .collect()
}

/// Ids that older settings files hold (the names of the old `ModeId` enum).
const LEGACY_IDS: &[(&str, &str)] = &[
    ("FmBroadcast", "fm"),
    ("Nfm", "nfm"),
    ("Am", "am"),
    ("Usb", "usb"),
    ("Lsb", "lsb"),
    ("Ais", "ais"),
    ("Adsb", "adsb"),
    ("Pocsag", "pocsag"),
    ("Acars", "acars"),
    ("Aprs", "aprs"),
];

static ALL: LazyLock<Vec<ModeDef>> = LazyLock::new(|| {
    let built_in: Vec<ModeDef> = MODULES.iter().flat_map(|m| m.iter().copied()).collect();
    // the modes of the plugins (docs/PLUGINS.md); the plugin loader put them there at the start of the program
    let (mut v, refused) = crate::extra::merge(built_in, rusty_air_sdr_core::extend::take_modes());
    for (id, why) in refused {
        log::warn!("plugin mode \"{id}\" is not used: {why}");
    }
    // stable: within a group the modules' order is kept
    v.sort_by_key(|d| group_index(d.info.group));
    v
});

/// Position of a group in [`GROUPS`] (unknown groups sort last).
pub fn group_index(group: &str) -> usize {
    GROUPS
        .iter()
        .position(|g| *g == group)
        .unwrap_or(GROUPS.len())
}

/// All modes, in group order.
pub fn all() -> &'static [ModeDef] {
    &ALL
}

/// The mode with this id.
pub fn get(id: ModeId) -> Option<&'static ModeDef> {
    ALL.iter().find(|d| d.info.id == id)
}

/// The description of a mode.
pub fn info(id: ModeId) -> Option<&'static ModeInfo> {
    get(id).map(|d| &d.info)
}

/// The mode's name, or the id itself for an unknown mode.
pub fn name(id: ModeId) -> &'static str {
    info(id).map_or(id.0, |i| i.name)
}

/// The mode for a key typed by a person or read from an old file: the id,
/// an old enum name ("FmBroadcast"), or the id or name in any letter case.
pub fn lookup(key: &str) -> Option<&'static ModeDef> {
    let key = key.trim();
    if let Some(d) = ALL.iter().find(|d| d.info.id.0 == key) {
        return Some(d);
    }
    if let Some((_, id)) = LEGACY_IDS.iter().find(|(old, _)| *old == key) {
        return get(ModeId(id));
    }
    ALL.iter()
        .find(|d| d.info.id.0.eq_ignore_ascii_case(key) || d.info.name.eq_ignore_ascii_case(key))
}

/// The modes grouped under their headings, in [`GROUPS`] order; empty groups
/// are left out.
pub fn by_group() -> Vec<(&'static str, Vec<&'static ModeDef>)> {
    let mut out: Vec<(&'static str, Vec<&'static ModeDef>)> = Vec::new();
    for d in ALL.iter() {
        match out.last_mut() {
            Some((g, v)) if *g == d.info.group => v.push(d),
            _ => out.push((d.info.group, vec![d])),
        }
    }
    out
}

/// A new receiver of the mode.
pub fn receiver(id: ModeId) -> Option<Box<dyn Receiver>> {
    get(id).map(|d| (d.receiver)())
}

/// A new test-signal generator of the mode, if it has one.
pub fn generator(id: ModeId) -> Option<Box<dyn Generator>> {
    get(id).and_then(|d| d.generator).map(|g| g())
}

#[cfg(test)]
mod tests {
    use super::*;
    use rusty_air_sdr_core::{Complex32, RxOutput};
    use std::collections::HashSet;

    #[test]
    fn ids_unique_and_infos_sane() {
        let mut seen = HashSet::new();
        assert!(!all().is_empty());
        for d in all() {
            let i = &d.info;
            assert!(seen.insert(i.id), "duplicate id {}", i.id);
            assert!(
                !i.id.0.is_empty()
                    && i.id.0.len() <= 32
                    && i.id
                        .0
                        .bytes()
                        .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'_'),
                "id {:?}: lower-case letters, digits and _ only",
                i.id
            );
            assert!(!i.name.is_empty(), "{}", i.id);
            assert!(GROUPS.contains(&i.group), "{}: group {:?}", i.id, i.group);
            assert!(
                i.sample_rate.is_finite() && i.sample_rate > 0.0,
                "{}: sample_rate",
                i.id
            );
            assert!(
                i.source_rate.is_finite() && i.source_rate >= i.sample_rate,
                "{}: source_rate",
                i.id
            );
            assert!(
                i.bandwidth.is_finite() && i.bandwidth > 0.0 && i.band_center.is_finite(),
                "{}: bandwidth",
                i.id
            );
            assert!(
                i.default_frequency.is_finite() && i.default_frequency >= 0.0,
                "{}",
                i.id
            );
            assert_eq!(get(i.id).map(|d| d.info.id), Some(i.id));
            assert_eq!(lookup(i.id.0).map(|d| d.info.id), Some(i.id));
        }
        // group order
        let idx: Vec<usize> = all().iter().map(|d| group_index(d.info.group)).collect();
        assert!(idx.windows(2).all(|w| w[0] <= w[1]));
        let n: usize = by_group().iter().map(|g| g.1.len()).sum();
        assert_eq!(n, all().len());
    }

    /// The modes of this crate are in every build; a group that is off adds
    /// no mode, and `all` gives every group.
    #[test]
    fn build_groups_match_the_features() {
        for id in ["fm", "nfm", "am", "usb", "lsb", "adsb", "ais", "aprs", "pocsag", "acars"] {
            assert!(get(ModeId(id)).is_some(), "{id}");
        }
        let on = |name: &str| BUILD_GROUPS.iter().any(|g| g.0 == name && g.1);
        assert_eq!(get(ModeId("dmr")).is_some(), on("digital-voice"));
        assert_eq!(get(ModeId("tetra")).is_some(), on("digital-voice"));
        assert_eq!(get(ModeId("ft8")).is_some(), on("ham"));
        assert_eq!(missing_groups().len(), BUILD_GROUPS.iter().filter(|g| !g.1).count());
        if cfg!(feature = "all") {
            assert!(missing_groups().is_empty());
            assert!(all().len() > 400, "{} modes", all().len());
        }
    }

    #[test]
    fn unknown_and_legacy_ids() {
        let id = ModeId("no-such-mode");
        assert!(get(id).is_none());
        assert!(info(id).is_none());
        assert!(receiver(id).is_none());
        assert!(generator(id).is_none());
        assert_eq!(name(id), "no-such-mode");
        assert_eq!(lookup("FmBroadcast").map(|d| d.info.id), Some(ModeId("fm")));
        assert_eq!(lookup("ADS-B").map(|d| d.info.id), Some(ModeId("adsb")));
        assert_eq!(lookup("Ais").map(|d| d.info.id), Some(ModeId("ais")));
        assert!(lookup("").is_none());
    }

    /// Each generator's output goes through its receiver for 0.2 s: no panic,
    /// and the receiver reports its own mode.
    #[test]
    fn generators_feed_their_receivers() {
        for d in all() {
            let mut rx = (d.receiver)();
            assert_eq!(rx.mode(), d.info.id);
            let _ = rx.params();
            let _ = rx.status();
            rx.set_tuning(d.info.default_frequency, 0.0);
            let Some(make) = d.generator else { continue };
            let mut g = make();
            assert_eq!(g.mode(), d.info.id);
            let total = (0.2 * d.info.sample_rate) as usize;
            let mut block = vec![Complex32::default(); 4096];
            let mut out = RxOutput::default();
            let mut done = 0;
            while done < total {
                g.generate(&mut block);
                out.clear();
                rx.process(&block, &mut out);
                done += block.len();
            }
            // odd and empty blocks too
            rx.process(&block[..7], &mut out);
            rx.process(&[], &mut out);
            rx.reset();
        }
    }

    /// Bad input never panics a receiver.
    #[test]
    fn receivers_survive_bad_input() {
        for d in all() {
            let mut rx = (d.receiver)();
            let mut out = RxOutput::default();
            let mut junk = vec![Complex32::new(f32::NAN, f32::INFINITY); 5000];
            junk[100] = Complex32::new(1e30, -1e30);
            rx.process(&junk, &mut out);
            rx.process(&vec![Complex32::new(1.0, 0.0); 10_000], &mut out);
            let _ = rx.status();
            let _ = rx.set_param("no-such-key", "x");
        }
    }
}
