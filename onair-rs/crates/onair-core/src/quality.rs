// SPDX-License-Identifier: GPL-3.0-or-later
//! "How well is it decoding": the table a receiver gives for the Receiver
//! tab of the app (the C++ "Why: decoding well" list).
//!
//! It is an ordinary [`TableOut`] with the key [`QUALITY_KEY`], two columns
//! (item, value) and the verdict as its title. The app shows it in the
//! Receiver tab, not with the other tables. A receiver sends it again when
//! the numbers change (about twice a second is enough).

use crate::TableOut;

/// The key of the quality table.
pub const QUALITY_KEY: &str = "quality";

/// The verdicts, from good to bad. The app colours them by this text.
pub const DECODING_WELL: &str = "decoding well";
pub const DECODING_ERRORS: &str = "decoding with errors";
pub const NOT_DECODING: &str = "not decoding";

/// The quality table from a verdict and (item, value) rows.
pub fn quality_table(verdict: &str, rows: Vec<(&str, String)>) -> TableOut {
    TableOut {
        key: QUALITY_KEY.into(),
        title: verdict.into(),
        columns: vec!["Item".into(), "Value".into()],
        rows: rows
            .into_iter()
            .map(|(k, v)| vec![k.to_owned(), v])
            .collect(),
    }
}

/// The verdict from the lock and the share of bad frames or bits (0 ..= 1).
pub fn verdict(locked: bool, bad_share: f64) -> &'static str {
    if !locked {
        NOT_DECODING
    } else if bad_share.is_finite() && bad_share <= 0.02 {
        DECODING_WELL
    } else {
        DECODING_ERRORS
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table_and_verdict() {
        let t = quality_table(DECODING_WELL, vec![("frames", "104".into())]);
        assert_eq!(
            (t.key.as_str(), t.title.as_str(), t.rows.len()),
            (QUALITY_KEY, DECODING_WELL, 1)
        );
        assert_eq!(t.rows[0], ["frames", "104"]);
        assert_eq!(verdict(false, 0.0), NOT_DECODING);
        assert_eq!(verdict(true, 0.01), DECODING_WELL);
        assert_eq!(verdict(true, 0.2), DECODING_ERRORS);
        assert_eq!(verdict(true, f64::NAN), DECODING_ERRORS);
    }
}
