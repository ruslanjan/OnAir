// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The links (port of core/src/xband/xband_proto.cpp's table and xband_tel.h): one profile per mode-list row.
// Link parameters from SatDump's pipelines (https://github.com/SatDump/SatDump, GPL-3.0, Copyright Aang23
// and contributors), as the C++ has them.

use super::*;

#[test]
fn table_is_consistent() {
    for (i, p) in ALL.iter().enumerate() {
        assert_eq!(*p as usize, i);
        let l = p.link();
        assert_eq!(Profile::from_id(l.id), Some(*p));
        if l.cadu > 0 && l.rs_i > 0 {
            assert_eq!(4 + l.rs_i * (255 - l.rs_fill), l.cadu, "{}", l.name);
        }
        if l.mpdu > 0 {
            let data = l.cadu - 4 - l.rs_i * 2 * l.rs_e;
            let head = if l.tm_frames { 6 } else { 8 + l.insert_zone };
            assert!(head + l.mpdu <= data, "{}", l.name);
        }
        assert!(l.sample_rate > l.symbol_rate);
    }
}
