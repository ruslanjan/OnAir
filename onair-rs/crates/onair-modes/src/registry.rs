// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The list of all modes. `MODULES` is the only place that names the mode
//! modules; everything else asks this registry.

use crate::ModeDef;
use onair_core::{GROUPS, Generator, ModeId, ModeInfo, Receiver};
use std::sync::LazyLock;

/// Every mode module's `MODES`, one line each (any order: [`all`] sorts by
/// group). The integrator adds a line here for each new module.
const MODULES: &[&[ModeDef]] = &[
    onair_mode_cmmb::MODES,
    onair_mode_atv::MODES,
    onair_mode_dvbc::MODES,
    onair_mode_dvbsh::MODES,
    onair_mode_dtmb::MODES,
    onair_mode_dvbs::MODES,
    onair_mode_isdbt::MODES,
    onair_mode_atsc3::MODES,
    onair_mode_atsc::MODES,
    onair_mode_dvbt::MODES,
    onair_mode_tvcore::MODES,
    onair_mode_modebuilder::MODES,
    onair_mode_kaws::MODES,
    onair_mode_kaal::MODES,
    onair_mode_plugins::MODES,
    onair_mode_wb::MODES,
    onair_mode_hfbeacon::MODES,
    onair_mode_cishf::MODES,
    onair_mode_pactor::MODES,
    onair_mode_hfutil::MODES,
    onair_mode_general::MODES,
    onair_mode_ifkp::MODES,
    onair_mode_cw::MODES,
    onair_mode_fldigi::MODES,
    onair_mode_wsjt::MODES,
    onair_mode_wifi::MODES,
    onair_mode_nrf24::MODES,
    onair_mode_zigbee::MODES,
    onair_mode_halow::MODES,
    onair_mode_mesh::MODES,
    onair_mode_dect::MODES,
    onair_mode_ism::MODES,
    onair_mode_pager::MODES,
    onair_mode_tdscdma::MODES,
    onair_mode_cell::MODES,
    onair_mode_mpt1327::MODES,
    onair_mode_chanvoice::MODES,
    onair_mode_dmr::MODES,
    onair_mode_sferics::MODES,
    onair_mode_hamsci::MODES,
    onair_mode_ssdv::MODES,
    onair_mode_sonde::MODES,
    onair_mode_fy3::MODES,
    onair_mode_xband::MODES,
    onair_mode_fygeo::MODES,
    onair_mode_wxsat::MODES,
    onair_mode_sarsat::MODES,
    onair_mode_sd3::MODES,
    onair_mode_cubesat::MODES,
    onair_mode_globalstar::MODES,
    onair_mode_satmisc::MODES,
    onair_mode_iridium::MODES,
    onair_mode_bgan::MODES,
    onair_mode_dgps::MODES,
    onair_mode_gnss::MODES,
    onair_mode_marine::MODES,
    onair_mode_dji::MODES,
    onair_mode_uplink::MODES,
    onair_mode_airband::MODES,
    onair_mode_vdl2::MODES,
    onair_mode_hfdl::MODES,
    onair_mode_hdr::MODES,
    onair_mode_drm::MODES,
    onair_mode_dab::MODES,
    onair_mode_x40c::MODES,
    onair_mode_x40b::MODES,
    onair_mode_x40a::MODES,
    crate::analog::MODES,
    crate::ais::MODES,
    crate::aprs::MODES,
    crate::adsb::MODES,
    crate::pocsag::MODES,
    crate::acars::MODES,
];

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
    let (mut v, refused) = crate::extra::merge(built_in, onair_core::extend::take_modes());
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
    use onair_core::{Complex32, RxOutput};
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
