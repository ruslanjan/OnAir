// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::demux::{StreamKind, TsDemux};
use crate::ts::TsSink;

#[test]
fn multiplex_parses() {
    let mut g = TsGen::new(TsGenConfig::default());
    let mut d = TsDemux::new();
    let pk = g.packets_for(3.0);
    for p in &pk {
        assert_eq!(p[0], 0x47);
        d.push_packet(p);
    }
    let sn = d.snapshot();
    assert_eq!(sn.cc_errors, 0);
    assert_eq!(sn.services.len(), 2);
    let s1 = &sn.services[0];
    assert_eq!(
        (s1.id, s1.name.as_str(), s1.provider.as_str(), s1.lcn),
        (1, "RustyAirSDR One", "RustyAirSDR", 1)
    );
    assert!(
        s1.have_pmt
            && s1
                .streams
                .iter()
                .any(|s| s.kind == StreamKind::Teletext && s.subs.len() == 2)
    );
    assert!(
        s1.streams
            .iter()
            .any(|s| s.kind == StreamKind::Subtitles && s.subs[0].page == 1)
    );
    assert_eq!(sn.network_name, "RustyAirSDR test network");
    assert!(sn.utc.starts_with("2026-12-08 00:00:0"), "{}", sn.utc);
    let utc = g.config().start_utc;
    assert_eq!(s1.now, event_title(1, utc / 1800));
    assert_eq!(s1.next, event_title(1, utc / 1800 + 1));
    assert!(d.epg_of(2).len() >= 8);
    assert_eq!(sn.services[1].type_name(), "radio");
}
