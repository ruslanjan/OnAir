// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Refresh of the SatNOGS DB lists (port of the download in
//! `app/panels/satnogs_ui.cpp`). Only on the user's click. The two lists
//! come from the public SatNOGS DB (db.satnogs.org), read only: nothing is
//! sent but the request. No RustyAirSDR server is used. A list replaces the kept
//! one only when both lists parse.

use crate::satnogs::{MAX_FILE, parse_satellites, parse_transmitters};
use crate::tiles::http_get_limited;
use std::path::Path;
use std::time::Duration;

pub const TX_URL: &str = "https://db.satnogs.org/api/transmitters/?format=json";
pub const SAT_URL: &str = "https://db.satnogs.org/api/satellites/?format=json";
/// The age after which the window says that the lists are old.
pub const MAX_AGE_SEC: f64 = 24.0 * 3600.0;
const TIMEOUT: Duration = Duration::from_secs(120);

/// True when lists fetched at `fetched_sec` must be refreshed at `now_sec`
/// (Unix seconds; 0 = never fetched).
pub fn cache_stale(now_sec: f64, fetched_sec: f64) -> bool {
    fetched_sec <= 0.0 || fetched_sec > now_sec || now_sec - fetched_sec >= MAX_AGE_SEC
}

/// The user agent of the list request.
pub fn user_agent() -> String {
    format!(
        "{}/{} (SatNOGS DB read-only list; +{})",
        rusty_air_sdr_core::FORK_NAME,
        env!("CARGO_PKG_VERSION"),
        rusty_air_sdr_core::FORK_URL
    )
}

/// HTTPS GET of one list.
pub fn get(url: &str) -> Result<Vec<u8>, String> {
    http_get_limited(url, &user_agent(), TIMEOUT, MAX_FILE as u64)
}

fn save(path: &Path, data: &str) -> Result<(), String> {
    let tmp = path.with_extension("part");
    std::fs::write(&tmp, data)
        .and_then(|()| std::fs::rename(&tmp, path))
        .map_err(|e| {
            let _ = std::fs::remove_file(&tmp);
            format!("could not save the lists: {e}")
        })
}

/// Get the two lists with `get` and keep them in `dir` as
/// `satellites.json` and `transmitters.json`. The kept lists stay as they
/// were when a download fails or an answer is not a SatNOGS list.
/// Returns the number of transmitters.
pub fn refresh(dir: &Path, get: &dyn Fn(&str) -> Result<Vec<u8>, String>) -> Result<usize, String> {
    let text = |url: &str, what: &str| -> Result<String, String> {
        let body = get(url).map_err(|e| format!("could not download the {what} list: {e}"))?;
        String::from_utf8(body).map_err(|_| format!("the {what} list is not text"))
    };
    let sats = text(SAT_URL, "satellite")?;
    let txs = text(TX_URL, "transmitter")?;
    let names = parse_satellites(&sats);
    let n = parse_transmitters(&txs, &names).map_or(0, |v| v.len());
    if names.is_empty() || n == 0 {
        return Err("the answer was not a SatNOGS list".into());
    }
    std::fs::create_dir_all(dir).map_err(|e| format!("could not save the lists: {e}"))?;
    save(&dir.join("satellites.json"), &sats)?;
    save(&dir.join("transmitters.json"), &txs)?;
    Ok(n)
}

#[cfg(test)]
mod tests {
    use super::*;

    const SATS: &str = r#"[{"norad_cat_id":25544,"name":"ISS"}]"#;
    const TXS: &str = r#"[{"uuid":"a","alive":true,"status":"active","mode":"FM","norad_cat_id":25544,"downlink_low":437800000}]"#;

    fn dir(name: &str) -> std::path::PathBuf {
        let d = std::env::temp_dir().join(format!("rusty_air_sdr_satnogs_fetch_{name}_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        d
    }

    #[test]
    fn refresh_keeps_good_lists_only() {
        let d = dir("good");
        let ok = |u: &str| Ok(if u == SAT_URL { SATS } else { TXS }.as_bytes().to_vec());
        assert_eq!(refresh(&d, &ok), Ok(1));
        assert_eq!(std::fs::read_to_string(d.join("transmitters.json")).unwrap(), TXS);
        assert!(!d.join("transmitters.part").exists());
        // An answer that is not a list (an error page) does not replace the kept lists.
        let page = |_: &str| Ok(b"<html>busy</html>".to_vec());
        assert_eq!(refresh(&d, &page), Err("the answer was not a SatNOGS list".into()));
        let fail = |u: &str| if u == SAT_URL { Ok(SATS.as_bytes().to_vec()) } else { Err("HTTP 503".to_string()) };
        assert_eq!(refresh(&d, &fail), Err("could not download the transmitter list: HTTP 503".into()));
        assert_eq!(std::fs::read_to_string(d.join("satellites.json")).unwrap(), SATS);
        let _ = std::fs::remove_dir_all(d);
    }

    #[test]
    fn stale_after_a_day_and_only_satnogs_addresses() {
        assert!(cache_stale(1000.0, 0.0));
        assert!(cache_stale(1000.0, 2000.0));
        assert!(!cache_stale(100_000.0, 100_000.0 - 3600.0));
        assert!(cache_stale(100_000.0, 100_000.0 - MAX_AGE_SEC));
        for u in [TX_URL, SAT_URL] {
            assert!(u.starts_with("https://db.satnogs.org/api/"));
        }
        assert!(user_agent().starts_with(rusty_air_sdr_core::FORK_NAME));
    }
}
