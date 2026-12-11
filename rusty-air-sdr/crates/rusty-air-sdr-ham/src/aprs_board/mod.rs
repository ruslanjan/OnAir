// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The APRS board: weather stations (metric values and a 24 h history),
//! messages, acks and bulletins (APRS101 chapters 12 and 14), and the last
//! position of each station. It reads the decodes of the `aprs` mode (the
//! TNC2 line in the summary) and parses the information field again with
//! `rusty_air_sdr_ax25::aprs`. Port of `core/src/packet/aprs_board.cpp`.

use rusty_air_sdr_ax25::aprs::{self as ax, Info, T_MESSAGE};
use rusty_air_sdr_ax25::arena::{Arena, Span};
use rusty_air_sdr_core::Decode;
use std::collections::BTreeMap;

mod board;

pub use board::{addressee_kind, compass, is_for_call, split_tnc2, thread_key, wx_add};

/// One weather report, metric. NaN: not sent.
#[derive(Debug, Clone, Copy)]
pub struct AprsWx {
    pub time_sec: f64,
    pub temp_c: f32,
    pub wind_dir_deg: f32,
    pub wind_kmh: f32,
    pub gust_kmh: f32,
    pub rain_1h_mm: f32,
    pub rain_24h_mm: f32,
    pub rain_midnight_mm: f32,
    pub humidity_pct: f32,
    pub pressure_hpa: f32,
}

type WxField = fn(&mut AprsWx) -> &mut f32;
const WX_FIELDS: [WxField; 9] = [
    |w| &mut w.temp_c,
    |w| &mut w.wind_dir_deg,
    |w| &mut w.wind_kmh,
    |w| &mut w.gust_kmh,
    |w| &mut w.rain_1h_mm,
    |w| &mut w.rain_24h_mm,
    |w| &mut w.rain_midnight_mm,
    |w| &mut w.humidity_pct,
    |w| &mut w.pressure_hpa,
];

/// The history keeps 24 h, one point per 5 minutes at most.
pub const WX_HISTORY_SEC: f64 = 24.0 * 3600.0;
pub const WX_STEP_SEC: f64 = 300.0;

// ---- messages ----

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AprsMsgKind {
    Message,
    Bulletin,
    Announcement,
    GroupBulletin,
    Nws,
}

#[derive(Debug, Clone, PartialEq)]
pub struct AprsMessage {
    pub time_sec: f64,
    pub last_sec: f64,
    pub from: String,
    pub to: String,
    pub text: String,
    pub msg_no: String,
    pub kind: AprsMsgKind,
    pub acked: bool,
    pub rejected: bool,
    pub to_me: bool,
    pub from_me: bool,
    pub copies: u32,
}

/// One message packet as the board needs it.
#[derive(Debug, Clone, Default)]
pub struct MsgInfo {
    pub addressee: String,
    pub text: String,
    pub msg_no: String,
    pub is_ack: bool,
    pub is_rej: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Added {
    No,
    New,
    Again,
    Ack,
}

#[derive(Debug, Clone)]
pub struct AprsMessageLog {
    list: Vec<AprsMessage>,
    my: String,
    max: usize,
}

// ---- the board ----

/// One station heard.
#[derive(Debug, Clone, Default)]
pub struct AprsStation {
    pub call: String,
    pub last_sec: f64,
    pub packets: u32,
    pub position: Option<(f64, f64)>,
    pub symbol: String,
    pub comment: String,
    pub wx: Option<AprsWx>,
    pub wx_hist: Vec<AprsWx>,
}

/// Most stations kept (the oldest leave first).
pub const MAX_STATIONS: usize = 2000;

/// Stations, weather and messages from APRS decodes.
#[derive(Debug, Clone, Default)]
pub struct AprsBoard {
    pub stations: BTreeMap<String, AprsStation>,
    pub messages: AprsMessageLog,
    pub packets: u64,
}

#[cfg(test)]
mod tests;
