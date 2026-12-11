// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The scan lists that the Lists tab makes from other data (port of C++
//! `scan/scan_lists.cpp`): one list per memory tag (or every memory), and
//! the band plan ranges of a country, merged into one list.

use rusty_air_sdr_scan::lists::ListItem;
use rusty_air_sdr_store::bandplan::Plan;
use rusty_air_sdr_store::memory::Memory;

/// The services of the band plans that the Lists tab offers ("": all).
pub(super) const SERVICES: &[(&str, &str)] =
    &[("", "All services"), ("tv", "TV"), ("fm", "FM"), ("dab", "DAB"), ("air", "Airband"), ("pmr", "PMR"), ("marine", "Marine"), ("ham", "Ham"), ("ism", "ISM")];

/// The tags of the memories, each once (case is ignored), sorted.
pub(super) fn memory_tags(mems: &[Memory]) -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    for m in mems {
        for t in m.tags.split(',').map(str::trim).filter(|t| !t.is_empty()) {
            if !out.iter().any(|o| o.eq_ignore_ascii_case(t)) {
                out.push(t.to_owned());
            }
        }
    }
    out.sort_by_key(|t| t.to_lowercase());
    out
}

/// The memories with `tag` ("": all) as list items.
pub(super) fn memory_items(mems: &[Memory], tag: &str) -> Vec<ListItem> {
    mems.iter()
        .filter(|m| m.freq_hz > 0 && (tag.is_empty() || rusty_air_sdr_scan::lists::has_tag(&m.tags, tag)))
        .map(|m| ListItem::point(m.freq_hz as f64, &m.mode, &m.name))
        .collect()
}

/// The mode id of a band plan's mode name ("FM" -> "fm"), or "" when the
/// app has no such mode.
fn mode_of(name: &str) -> String {
    let key = name.trim().to_lowercase();
    rusty_air_sdr_modes::registry::lookup(&key).map_or(String::new(), |d| d.info.id.0.to_owned())
}

/// The bands of the plans of `country` (ISO code, case ignored) with
/// `service` ("": all) as range items, in steps of the band raster (or
/// 12.5 kHz).
pub(super) fn band_ranges(plans: &[Plan], country: &str, service: &str) -> Vec<ListItem> {
    let want = country.trim().to_lowercase();
    let mut out = Vec::new();
    for p in plans.iter().filter(|p| p.countries.iter().any(|c| c.to_lowercase() == want)) {
        for b in &p.bands {
            if (!service.is_empty() && b.service != service) || b.end_hz <= b.start_hz {
                continue;
            }
            let mode = b.modes.first().map(|m| mode_of(m)).unwrap_or_default();
            let step = if b.step_hz > 0.0 { b.step_hz } else { 12_500.0 };
            out.push(ListItem::range(b.start_hz, b.end_hz, step, &mode, &b.name));
        }
    }
    out
}

/// `a` then `b`; a point that the list holds already (same frequency and
/// mode) is dropped, also inside `a`.
pub(super) fn merge(a: Vec<ListItem>, b: Vec<ListItem>) -> Vec<ListItem> {
    let mut out: Vec<ListItem> = Vec::new();
    for it in a.into_iter().chain(b) {
        let dup = !it.is_range() && out.iter().any(|o| !o.is_range() && (o.freq_hz - it.freq_hz).abs() < 1.0 && o.mode == it.mode);
        if !dup {
            out.push(it);
        }
    }
    out
}

/// The countries of the plans, sorted.
pub(super) fn countries(plans: &[Plan]) -> Vec<String> {
    let mut v: Vec<String> = plans.iter().flat_map(|p| p.countries.iter().cloned()).collect();
    v.sort();
    v.dedup();
    v
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mem(name: &str, f: u64, mode: &str, tags: &str) -> Memory {
        let mut m = Memory::new(name, f, mode);
        m.tags = tags.into();
        m
    }

    #[test]
    fn lists_from_memory_tags() {
        let mems = vec![mem("PMR 1", 446_006_250, "nfm", "pmr, Local"), mem("Tower", 118_100_000, "am", "air,local"), mem("Zero", 0, "fm", "pmr")];
        assert_eq!(memory_tags(&mems), vec!["air", "Local", "pmr"]);
        assert_eq!(memory_items(&mems, "").len(), 2, "a memory with no frequency is left out");
        let local = memory_items(&mems, "LOCAL");
        assert_eq!(local.len(), 2);
        let pmr = memory_items(&mems, "pmr");
        assert_eq!((pmr.len(), pmr[0].mode.as_str(), pmr[0].name.as_str()), (1, "nfm", "PMR 1"));
        let m = merge(local.clone(), pmr);
        assert_eq!(m.len(), 2, "the PMR point is there already");
    }

    #[test]
    fn lists_from_band_plans() {
        let plans = rusty_air_sdr_store::bandplan::builtin_plans();
        let cs = countries(plans);
        assert!(!cs.is_empty());
        let c = cs.iter().find(|c| !band_ranges(plans, c, "").is_empty()).unwrap();
        let all = band_ranges(plans, &c.to_lowercase(), "");
        assert!(all.iter().all(|i| i.is_range() && i.is_valid()));
        let some = SERVICES.iter().skip(1).map(|(s, _)| band_ranges(plans, c, s).len()).sum::<usize>();
        assert!(some <= all.len());
        assert!(band_ranges(plans, "no such country", "").is_empty());
    }
}
