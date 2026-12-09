// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Winlink: LZHUF compression, B2F messages and the B2F protocol, and a Telnet CMS link.

pub mod lzhuf;
#[cfg(test)]
mod vectors;
pub mod b2msg;
pub mod b2f;
