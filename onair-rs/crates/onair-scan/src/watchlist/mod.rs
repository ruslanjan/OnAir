// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Watchlists and alerts (C++ `watchlist/watchlist.cpp`): lists of
//! aircraft, ships, APRS call signs, frequencies and words. A decode event
//! that matches an entry raises an alert. Alerts are rate limited, a repeat
//! of the same entry and station is silent for a cooldown, and quiet hours
//! mute them.
//!
//! The push requests (ntfy, Telegram, a webhook) are built here; the
//! tokens never go into the history or a status line. Sending them needs
//! the HTTP client of the net package: until then the panel shows the
//! alert and says that the push was not sent.

use crate::automation::WebRequest;
use crate::event::Event;
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet, VecDeque};

mod matching;
mod plane_alert;
mod watcher;

use matching::{ascii_line, chars_ok, first_of, token_ok, url_ok};
pub use matching::{freq_range, in_quiet_hours, match_list, norm_id};
pub use plane_alert::{
    PlaneAlertEntry, is_plane_alert_list, parse_plane_alert, plane_alert_lists,
    replace_plane_alert_lists,
};
pub use watcher::{
    build_ntfy, build_telegram, build_webhook, from_json, join_values, split_values, to_json,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Kind {
    #[default]
    Aircraft,
    Ship,
    Aprs,
    Frequency,
    Words,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct List {
    pub id: String,
    pub name: String,
    pub kind: Kind,
    pub enabled: bool,
    /// aircraft: hex, registration, call sign; ship: MMSI or name; aprs:
    /// call sign (no SSID: any SSID); frequency: "162.025" (MHz),
    /// "162025 kHz", "144-146" (MHz range); words: a word or phrase. A
    /// trailing `*` is a prefix.
    pub values: Vec<String>,
    /// Frequency entries: how far from the frequency still counts.
    pub tol_hz: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Channels {
    pub notify: bool,
    pub ntfy: bool,
    pub ntfy_server: String,
    pub ntfy_topic: String,
    pub ntfy_token: String,
    pub telegram: bool,
    pub telegram_token: String,
    pub telegram_chat: String,
    pub webhook: bool,
    pub webhook_url: String,
    pub webhook_token: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Settings {
    pub enabled: bool,
    pub ch: Channels,
    /// All alerts together; 0: no limit.
    pub max_per_hour: u32,
    /// The same entry and station again: at most this often.
    pub cooldown_s: f64,
    pub quiet_on: bool,
    /// Minutes after midnight, local time.
    pub quiet_start_min: u32,
    pub quiet_end_min: u32,
    pub tz_offset_s: i32,
}

/// One alert (delivered or not).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Hit {
    pub time: f64,
    pub list: String,
    pub kind: String,
    pub matched: String,
    pub event_type: String,
    pub mode: String,
    /// Who: hex, MMSI, call sign.
    pub ident: String,
    pub summary: String,
    pub delivered: bool,
    /// Not delivered: "quiet hours", "rate limit".
    pub why: String,
}

/// An alert to deliver: the notification text and the push requests.
#[derive(Debug, Clone, PartialEq)]
pub struct Alert {
    pub hit: Hit,
    pub title: String,
    pub body: String,
    pub requests: Vec<WebRequest>,
    /// Push channels that are on but set up wrongly (no tokens in the text).
    pub errors: Vec<String>,
}

/// The matcher with its limits.
#[derive(Debug, Clone, Default)]
pub struct Watcher {
    pub lists: Vec<List>,
    pub settings: Settings,
    last_alert: HashMap<String, f64>,
    send_times: VecDeque<f64>,
    history: VecDeque<Hit>,
    sent: u64,
}

const HISTORY_MAX: usize = 300;

#[cfg(test)]
mod plane_alert_tests;
#[cfg(test)]
mod tests;
