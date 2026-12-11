// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! What the automatic search does with an identified carrier, and the wide
//! signals that it does not identify (finding B12: the stations of the FM
//! broadcast band were cut into 12.5 kHz carriers, and the identifier named
//! the pieces JT4, Hellschreiber, FST4, MT63, CODAR or QAM and started
//! those decoders).

use super::AutoConfig;
use crate::sigid::{self, Region};
use rusty_air_sdr_core::{Complex32, Hz, ModeId};

/// The FM broadcast band, Hz.
const FM_BAND: (f64, f64) = (87.5e6, 108e6);

/// A signal of the FM broadcast band at least this wide is a station.
const FM_MIN_HZ: f64 = 60e3;

/// A narrow analogue carrier in the air band.
fn in_airband(hz: Hz) -> bool {
    (118e6..137e6).contains(&hz)
}

/// The signals of one span block, found once and only when a new carrier
/// needs them.
#[derive(Default)]
pub(super) struct BlockRegions(Option<Vec<Region>>);

impl BlockRegions {
    pub(super) fn get(&mut self, x: &[Complex32], rate: f64) -> &[Region] {
        self.0
            .get_or_insert_with(|| sigid::find_regions(x, rate, 64, 6.0))
    }
}

/// The text for a carrier at `hz` (from the span centre) that is a part of
/// a wideband FM station, else None. A station gets no receiver: the
/// automatic receivers are narrow, and a piece of a station is not a
/// narrow digital signal.
pub(super) fn wide_identity(regs: &[Region], center: Hz, hz: f64) -> Option<String> {
    let r = regs.iter().find(|r| hz >= r.lo_hz && hz <= r.hi_hz)?;
    let abs = center + r.centre_hz;
    ((FM_BAND.0..=FM_BAND.1).contains(&abs) && r.bw_hz >= FM_MIN_HZ)
        .then(|| format!("FM broadcast station {:.1} MHz", abs / 1e6))
}

/// The mode for an identification result: the best candidate with a mode
/// (not "unknown"), else AM / NFM from the modulation, else the air band.
pub(super) fn choose(
    r: &sigid::IdResult,
    abs: Hz,
    width: f64,
    cfg: &AutoConfig,
) -> (Option<ModeId>, String) {
    if r.verdict != sigid::Verdict::Unknown
        && let Some(c) = r.cands.first()
    {
        let text = format!("{} ({:.0} %)", c.name, c.confidence * 100.0);
        if let Some(m) = c.mode {
            return (Some(m), text);
        }
        if cfg.analogue {
            match r.f.module {
                sigid::Mod::Am => return (Some(ModeId("am")), text),
                sigid::Mod::Fm if width < 30e3 => return (Some(ModeId("nfm")), text),
                _ => {}
            }
        }
        return (None, text);
    }
    if cfg.airband && in_airband(abs) && width < 15e3 {
        return (Some(ModeId("am")), "air band".into());
    }
    if cfg.analogue {
        match r.f.module {
            sigid::Mod::Am => return (Some(ModeId("am")), "AM".into()),
            sigid::Mod::Fm if width < 30e3 => return (Some(ModeId("nfm")), "FM".into()),
            _ => {}
        }
    }
    (None, r.headline.clone())
}
