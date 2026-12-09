// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The links (port of core/src/xband/xband_proto.cpp's table and xband_tel.h): one profile per mode-list row.
// Link parameters from SatDump's pipelines (https://github.com/SatDump/SatDump, GPL-3.0, Copyright Aang23
// and contributors), as the C++ has them.

use super::*;

impl Profile {
    pub fn link(self) -> &'static Link {
        &LINKS[self as usize]
    }
    pub fn from_id(id: &str) -> Option<Profile> {
        ALL.iter().copied().find(|p| p.link().id == id)
    }
    /// The spacecraft id and virtual channel of the test signal's frames.
    pub fn test_scid_vcid(self) -> (u32, u32) {
        use Profile::*;
        let scid = match self {
            Npp => 159,
            Jpss2 => 177,
            AquaAura => 154,
            Terra => 42,
            MetopDump => 11,
            MetopSg => 3,
            _ => 1,
        };
        let vcid = match self {
            Npp | Jpss2 => 16,
            AquaAura => 30,
            Terra => 42,
            MetopDump => 9,
            GcomW1 => 17,
            LandsatX => 5,
            MetopSg => 16,
            ProbaS => 4,
            _ => 0,
        };
        (scid, vcid)
    }
    /// The virtual channel whose packets carry the instrument.
    pub fn wanted_vcid(self, vcid: u32) -> bool {
        use Profile::*;
        match self {
            Npp | Jpss2 | MetopSg => vcid == 16,
            AquaAura => vcid == 30,
            Terra => vcid == 42,
            MetopDump => vcid == 9,
            GcomW1 => vcid == 17,
            LandsatX => vcid == 5,
            ProbaS => vcid == 4,
            _ => false,
        }
    }
    /// The satellite of a spacecraft id, where the link tells them apart.
    pub fn sat_name(self, scid: u32) -> Option<&'static str> {
        use Profile::*;
        match (self, scid) {
            (Npp | Jpss2, 157) => Some("Suomi NPP"),
            (Npp | Jpss2, 159) => Some("NOAA-20"),
            (Npp | Jpss2, 177) => Some("NOAA-21"),
            (AquaAura, 154) => Some("Aqua"),
            (AquaAura, 204) => Some("Aura"),
            (Terra, 42) => Some("Terra"),
            (MetopDump, 12) => Some("MetOp-A"),
            (MetopDump, 11) => Some("MetOp-B"),
            (MetopDump, 13) => Some("MetOp-C"),
            (MetopSg, 3) => Some("MetOp-SG A1"),
            (MetopSg, 0x42) => Some("MetOp-SG B1"),
            _ => None,
        }
    }
}
