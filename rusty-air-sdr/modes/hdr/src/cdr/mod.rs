// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CDR, China Digital Radio (GY/T 268.1-2013 and GY/T 268.2-2013). Port of `core/src/cdr`.

pub mod ldpc;
mod ldpc_tables;
pub mod mux;
pub mod phy;
pub mod rx;
pub mod txgen;

pub use rx::ID;
