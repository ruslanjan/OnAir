// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The modes that plugins add (`docs/PLUGINS.md`). They are checked with
//! the rules of the built-in modes before they go into the list. A built-in
//! mode always wins: a plugin cannot replace a mode of the program.

use crate::ModeDef;
use rusty_air_sdr_core::GROUPS;

/// Why a mode of a plugin cannot go into the list, or None when it can.
fn problem(d: &ModeDef, list: &[ModeDef]) -> Option<&'static str> {
    let i = &d.info;
    let id_ok = !i.id.0.is_empty()
        && i.id.0.len() <= 32
        && i.id
            .0
            .bytes()
            .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'_');
    if !id_ok {
        return Some("the id must be 1 to 32 lower-case letters, digits or _");
    }
    if list.iter().any(|x| x.info.id == i.id) {
        return Some("a mode with this id is in the list");
    }
    // `registry::lookup` also finds a mode by its name
    if list.iter().any(|x| {
        x.info.name.eq_ignore_ascii_case(i.name) || x.info.name.eq_ignore_ascii_case(i.id.0)
    }) {
        return Some("a mode with this name is in the list");
    }
    if i.name.is_empty() || !GROUPS.contains(&i.group) {
        return Some("the name is empty or the group is not a group of the list");
    }
    let rates_ok = i.sample_rate.is_finite()
        && i.sample_rate > 0.0
        && i.source_rate.is_finite()
        && i.source_rate >= i.sample_rate;
    let band_ok = i.bandwidth.is_finite() && i.bandwidth > 0.0 && i.band_center.is_finite();
    if !rates_ok || !band_ok || !i.default_frequency.is_finite() || i.default_frequency < 0.0 {
        return Some("a rate, the bandwidth or the frequency is not a correct number");
    }
    None
}

/// The built-in modes with the plugin modes that pass the checks, and the
/// refused plugin modes (id, reason).
pub fn merge(
    built_in: Vec<ModeDef>,
    extra: Vec<ModeDef>,
) -> (Vec<ModeDef>, Vec<(String, &'static str)>) {
    let mut list = built_in;
    let mut refused = Vec::new();
    for d in extra {
        match problem(&d, &list) {
            None => list.push(d),
            Some(why) => refused.push((d.info.id.0.to_owned(), why)),
        }
    }
    (list, refused)
}

#[cfg(test)]
mod tests {
    use super::*;
    use rusty_air_sdr_core::{ModeId, ModeInfo};

    fn def(id: &'static str, name: &'static str) -> ModeDef {
        ModeDef {
            info: ModeInfo {
                id: ModeId(id),
                name,
                group: "Plugins",
                blurb: "",
                default_frequency: 100e6,
                sample_rate: 48_000.0,
                source_rate: 1_024_000.0,
                bandwidth: 12_500.0,
                band_center: 0.0,
                audio: false,
                keys: "",
            },
            receiver: || unreachable!("not called in this test"),
            generator: None,
        }
    }

    #[test]
    fn plugin_modes_are_checked_and_built_in_modes_win() {
        let built_in = vec![def("fm", "FM"), def("adsb", "ADS-B")];
        let mut bad_group = def("my_group", "My group");
        bad_group.info.group = "No such group";
        let mut bad_rate = def("my_rate", "My rate");
        bad_rate.info.source_rate = 1000.0;
        let extra = vec![
            def("my_mode", "My mode"),
            def("fm", "Another FM"),
            def("my_fm", "fm"),
            def("My-Mode", "Bad id"),
            bad_group,
            bad_rate,
            def("my_mode", "The same id again"),
            def("my_other", "My other mode"),
        ];
        let (list, refused) = merge(built_in, extra);
        let ids: Vec<&str> = list.iter().map(|d| d.info.id.0).collect();
        assert_eq!(ids, ["fm", "adsb", "my_mode", "my_other"]);
        let refused_ids: Vec<&str> = refused.iter().map(|r| r.0.as_str()).collect();
        assert_eq!(
            refused_ids,
            ["fm", "my_fm", "My-Mode", "my_group", "my_rate", "my_mode"]
        );
        assert_eq!(list[0].info.name, "FM");
    }
}
