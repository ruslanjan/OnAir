// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The mode list keeps a plain function for each mode
//! (`ModeDef::receiver: fn() -> Box<dyn Receiver>`). A plain function
//! cannot carry the plugin that it belongs to. Thus there is a fixed table
//! of 64 slots, and one function for each slot that makes the receiver of
//! the plugin mode in that slot. The program can have at most 64 plugin
//! modes; more are refused with a message.

use crate::manifest::ModeEntry;
use crate::mode::WasmReceiver;
use crate::runtime::Code;
use rusty_air_sdr_core::{ModeDef, ModeId, ModeInfo, Receiver};
use std::sync::Mutex;

/// The most plugin modes in one run of the program.
pub const SLOTS: usize = 64;

struct Slot {
    code: Code,
    entry: ModeEntry,
    index: usize,
}

static TABLE: Mutex<Vec<Slot>> = Mutex::new(Vec::new());

fn make<const N: usize>() -> Box<dyn Receiver> {
    let t = TABLE.lock().unwrap_or_else(|e| e.into_inner());
    // a slot is filled before its function is given out, and is never removed
    let s = &t[N];
    Box::new(WasmReceiver::new(s.code.clone(), s.entry.clone(), s.index))
}

macro_rules! makers {
    ($($n:literal)*) => { [$(make::<$n>),*] };
}

const MAKERS: [fn() -> Box<dyn Receiver>; SLOTS] = makers!(
    0 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20 21 22 23 24 25 26 27 28 29 30 31
    32 33 34 35 36 37 38 39 40 41 42 43 44 45 46 47 48 49 50 51 52 53 54 55 56 57 58 59 60 61 62 63
);

fn leak(s: &str) -> &'static str {
    Box::leak(s.to_owned().into_boxed_str())
}

/// The entry of the mode list for a plugin mode, or None when all slots are in use.
/// The texts of the entry are kept for the life of the program.
pub fn mode_def(code: &Code, entry: &ModeEntry, index: usize) -> Option<ModeDef> {
    let mut t = TABLE.lock().unwrap_or_else(|e| e.into_inner());
    if t.len() >= SLOTS {
        return None;
    }
    let n = t.len();
    t.push(Slot {
        code: code.clone(),
        entry: entry.clone(),
        index,
    });
    Some(ModeDef {
        info: ModeInfo {
            id: ModeId::intern(&entry.id),
            name: leak(&entry.name),
            group: rusty_air_sdr_core::GROUPS
                .iter()
                .find(|g| **g == entry.group)
                .copied()
                .unwrap_or("Plugins"),
            blurb: leak(&entry.blurb),
            default_frequency: entry.default_frequency,
            sample_rate: entry.sample_rate,
            source_rate: entry.source_rate,
            bandwidth: entry.bandwidth,
            band_center: entry.band_center,
            audio: entry.audio,
            keys: leak(&entry.keys),
        },
        receiver: MAKERS[n],
        generator: None,
    })
}
