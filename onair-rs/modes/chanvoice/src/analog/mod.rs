// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Channelised analog voice: CB, FRS / GMRS, PMR446, amateur FM repeaters, HF voice, MDC-1200, FleetSync and the wireless
//! microphone finder (a port of `core/src/chanvoice`).

pub mod chan;
pub mod ffsk;
pub mod signal;
pub mod plan;
pub mod tones;
