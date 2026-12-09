// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the radio panels.

use super::*;

#[test]
fn ids_and_specs() {
    let p = panels();
    assert!(
        p.iter()
            .all(|x| x.id().starts_with("sdr_") && x.group() == PanelGroup::Radio)
    );
    let mut l = LinkSettings {
        kind: "civ".into(),
        device: "/dev/ttyUSB0".into(),
        ..LinkSettings::default()
    };
    assert_eq!(l.spec(), "kind=civ,device=/dev/ttyUSB0,baud=19200,addr=94");
    l.device.clear();
    assert_eq!(l.spec(), "kind=civ,host=127.0.0.1,port=4532,addr=94");
    let mut r = RigPanel::default();
    r.load("{\"follow\":true}");
    assert!(r.s.follow);
    r.load("not json");
    assert!(r.s.follow);
    let s = r.save().unwrap();
    let mut r2 = RigPanel::default();
    r2.load(&s);
    assert_eq!(r2.s.link, r.s.link);
}
