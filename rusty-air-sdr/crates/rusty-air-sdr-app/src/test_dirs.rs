// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests never read or write the user's data: the data folder and the
//! folder of the test file dialog are empty temp folders of the test run
//! (unless the run gives its own, as the UI audit does).

use std::sync::Once;

/// Set both folders once per test run; every app of a test calls this.
pub fn isolate() {
    static ONCE: Once = Once::new();
    ONCE.call_once(|| {
        let root = std::env::temp_dir().join(format!("rusty-air-sdr-tests-{}", std::process::id()));
        for (var, sub) in [(rusty_air_sdr_store::DATA_DIR_ENV, "data"), (crate::filedlg::FILES_DIR_ENV, "files")] {
            if std::env::var_os(var).is_none_or(|v| v.is_empty()) {
                let d = root.join(sub);
                let _ = std::fs::create_dir_all(&d);
                // SAFETY: set once, before the first app of the run is made
                unsafe { std::env::set_var(var, &d) };
            }
        }
    });
}
