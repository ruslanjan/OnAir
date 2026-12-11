// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The stations heard by the own decoders (the Spots page): one row per
//! call and band, newest first. Port of `SpotList` of
//! `core/src/ham/ham_ops.cpp`. Nothing comes from the network.

/// One station heard.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Heard {
    pub call: String,
    pub grid: String,
    pub band: String,
    pub mode: String,
    pub last_msg: String,
    pub last_utc: f64,
    /// Audio frequency of the last decode, Hz.
    pub hz: f64,
    pub dial_hz: f64,
    pub snr: i32,
    pub best_snr: i32,
    pub count: u32,
    /// The last message was a CQ.
    pub cq: bool,
}

/// The most rows kept.
pub const MAX_HEARD: usize = 2000;

/// The list, newest first.
#[derive(Debug, Clone, Default)]
pub struct HeardList {
    rows: Vec<Heard>,
}

/// One decode, for [`HeardList::heard`].
#[derive(Debug, Clone, Default)]
pub struct HeardDecode<'a> {
    pub call: &'a str,
    pub grid: &'a str,
    pub band: &'a str,
    pub mode: &'a str,
    pub utc: f64,
    pub dial_hz: f64,
    pub hz: f64,
    pub snr: i32,
    pub cq: bool,
    pub msg: &'a str,
}

impl HeardList {
    /// A decode of a station: its row moves to the top.
    pub fn heard(&mut self, d: &HeardDecode<'_>) {
        if d.call.is_empty() || d.call.starts_with('<') {
            return;
        }
        let mut h = match self
            .rows
            .iter()
            .position(|r| r.call == d.call && r.band == d.band)
        {
            Some(i) => self.rows.remove(i),
            None => Heard {
                best_snr: i32::MIN,
                ..Heard::default()
            },
        };
        h.call = d.call.into();
        h.band = d.band.into();
        h.mode = d.mode.into();
        if !d.grid.is_empty() {
            h.grid = d.grid.into();
        }
        h.last_utc = h.last_utc.max(d.utc);
        h.dial_hz = d.dial_hz;
        h.hz = d.hz;
        h.snr = d.snr;
        h.best_snr = h.best_snr.max(d.snr);
        h.count = h.count.saturating_add(1);
        h.cq = d.cq;
        h.last_msg = d.msg.into();
        self.rows.insert(0, h);
        self.rows.truncate(MAX_HEARD);
    }

    /// Remove the rows older than `max_age` seconds.
    pub fn expire(&mut self, now: f64, max_age: f64) {
        self.rows.retain(|r| now - r.last_utc <= max_age);
    }

    pub fn rows(&self) -> &[Heard] {
        &self.rows
    }

    pub fn clear(&mut self) {
        self.rows.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn d<'a>(call: &'a str, band: &'a str, utc: f64, snr: i32) -> HeardDecode<'a> {
        HeardDecode {
            call,
            band,
            mode: "FT8",
            utc,
            snr,
            msg: "CQ",
            ..Default::default()
        }
    }

    #[test]
    fn newest_first_one_row_per_call_and_band() {
        let mut l = HeardList::default();
        l.heard(&d("K1ABC", "20m", 10.0, -5));
        l.heard(&d("W9XYZ", "20m", 20.0, -15));
        l.heard(&HeardDecode {
            grid: "FN42",
            ..d("K1ABC", "20m", 30.0, -20)
        });
        l.heard(&d("K1ABC", "40m", 40.0, 0));
        l.heard(&d("", "40m", 40.0, 0));
        l.heard(&d("<...>", "40m", 40.0, 0));
        let r = l.rows();
        assert_eq!(r.len(), 3);
        assert_eq!((r[0].call.as_str(), r[0].band.as_str()), ("K1ABC", "40m"));
        assert_eq!(
            (r[1].call.as_str(), r[1].count, r[1].best_snr, r[1].snr),
            ("K1ABC", 2, -5, -20)
        );
        assert_eq!(r[1].grid, "FN42");
        l.expire(100.0, 70.0);
        assert_eq!(l.rows().len(), 2);
        l.clear();
        assert!(l.rows().is_empty());
    }
}
