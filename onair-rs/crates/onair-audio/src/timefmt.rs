// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! UTC clock text for file names and metadata (no time zone database: file
//! names use UTC, which also sorts well across a change of summer time).

use std::time::{SystemTime, UNIX_EPOCH};

/// A broken-down UTC time.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Utc {
    pub year: i64,
    pub month: u32,
    pub day: u32,
    pub hour: u32,
    pub minute: u32,
    pub second: u32,
}

impl Utc {
    /// From seconds since the Unix epoch (negative values are allowed).
    pub fn from_unix(t: i64) -> Utc {
        let days = t.div_euclid(86_400);
        let secs = t.rem_euclid(86_400);
        // H. Hinnant, "chrono-Compatible Low-Level Date Algorithms" (civil_from_days)
        let z = days + 719_468;
        let era = z.div_euclid(146_097);
        let doe = z.rem_euclid(146_097);
        let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
        let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
        let mp = (5 * doy + 2) / 153;
        let day = (doy - (153 * mp + 2) / 5 + 1) as u32;
        let month = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
        let year = yoe + era * 400 + i64::from(month <= 2);
        Utc {
            year,
            month,
            day,
            hour: (secs / 3600) as u32,
            minute: (secs / 60 % 60) as u32,
            second: (secs % 60) as u32,
        }
    }

    pub fn from_system(t: SystemTime) -> Utc {
        let s = match t.duration_since(UNIX_EPOCH) {
            Ok(d) => d.as_secs() as i64,
            Err(e) => -(e.duration().as_secs() as i64),
        };
        Utc::from_unix(s)
    }

    pub fn now() -> Utc {
        Utc::from_system(SystemTime::now())
    }

    /// "20261017"
    pub fn date_compact(&self) -> String {
        format!("{:04}{:02}{:02}", self.year, self.month, self.day)
    }
    /// "101500"
    pub fn time_compact(&self) -> String {
        format!("{:02}{:02}{:02}", self.hour, self.minute, self.second)
    }
    /// "20261017-101500"
    pub fn stamp(&self) -> String {
        format!("{}-{}", self.date_compact(), self.time_compact())
    }
    /// "2026-10-17"
    pub fn date_iso(&self) -> String {
        format!("{:04}-{:02}-{:02}", self.year, self.month, self.day)
    }
    /// "2026-10-17T10:15:00Z" (SigMF core:datetime)
    pub fn iso(&self) -> String {
        format!(
            "{}T{:02}:{:02}:{:02}Z",
            self.date_iso(),
            self.hour,
            self.minute,
            self.second
        )
    }
    /// "2026-10-17 10:15:00"
    pub fn text(&self) -> String {
        format!(
            "{} {:02}:{:02}:{:02}",
            self.date_iso(),
            self.hour,
            self.minute,
            self.second
        )
    }
}

/// Seconds since the Unix epoch now.
pub fn unix_now() -> i64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs() as i64)
        .unwrap_or(0)
}

/// A mode id as a file-name part: letters and digits, the rest '-'.
pub fn safe_id(id: &str, empty: &str) -> String {
    let s: String = id
        .chars()
        .map(|c| if c.is_ascii_alphanumeric() { c } else { '-' })
        .collect();
    if s.is_empty() { empty.to_owned() } else { s }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn known_dates() {
        assert_eq!(Utc::from_unix(0).iso(), "1970-01-01T00:00:00Z");
        assert_eq!(Utc::from_unix(951_782_400).iso(), "2000-02-29T00:00:00Z");
        assert_eq!(Utc::from_unix(1_792_232_100).stamp(), "20261017-101500");
        assert_eq!(Utc::from_unix(-1).iso(), "1969-12-31T23:59:59Z");
    }

    #[test]
    fn ids() {
        assert_eq!(safe_id("dmr_t2/x", "iq"), "dmr-t2-x");
        assert_eq!(safe_id("", "iq"), "iq");
    }
}
