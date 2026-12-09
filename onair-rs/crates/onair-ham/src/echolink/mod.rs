// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! EchoLink: the GSM 06.10 codec, the RTP / RTCP packets, the directory protocol, and a client for one QSO.

pub mod client;
pub mod gsm610;
#[cfg(test)]
mod gsm_vectors;
pub mod proto;
pub mod session;
