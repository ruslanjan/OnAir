// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The channel plan.

use super::*;

// ---- the channel plan ----

#[derive(Clone, Debug)]
pub struct Channel {
    pub label: String,
    pub hz: f64,
    pub band: u32,
    pub sky: bool,
    pub data_only: bool,
    pub calling: bool,
}

/// Every channel of the plan (351 MHz registered, 467 / 465 MHz and 154 MHz licensed, the relay pairs).
pub fn plan() -> &'static [Channel] {
    static P: OnceLock<Vec<Channel>> = OnceLock::new();
    P.get_or_init(|| {
        let mut v = Vec::new();
        let mut add = |label: String, hz: f64, band: u32, sky: bool, data: bool, calling: bool| {
            v.push(Channel {
                label,
                hz,
                band,
                sky,
                data_only: data,
                calling,
            })
        };
        for n in 1..=82 {
            let hz = if n <= 70 {
                351.2e6 + (n - 1) as f64 * 6250.0
            } else {
                351.03125e6 + (n - 71) as f64 * 6250.0
            };
            add(format!("351 MHz ch {n}"), hz, 351, false, false, n == 15);
        }
        for n in 1..=5 {
            add(
                format!("351 MHz S{n}"),
                351.16875e6 + (n - 1) as f64 * 6250.0,
                351,
                true,
                false,
                false,
            );
        }
        for n in 6..=15 {
            add(
                format!("351 MHz S{n}"),
                351.10625e6 + (n - 6) as f64 * 6250.0,
                351,
                true,
                false,
                false,
            );
        }
        for n in 1..=75 {
            let hz = if n <= 65 {
                467.0e6 + (n - 1) as f64 * 6250.0
            } else {
                465.096875e6 + (n - 66) as f64 * 6250.0
            };
            add(format!("467 MHz ch {n}"), hz, 467, false, false, false);
        }
        for n in 1..=28 {
            let l = if n >= 20 {
                format!("154 MHz ch {n} (data)")
            } else {
                format!("154 MHz ch {n}")
            };
            add(
                l,
                154.44375e6 + (n - 1) as f64 * 6250.0,
                154,
                false,
                n >= 20,
                false,
            );
        }
        for n in 1..=10 {
            add(
                format!("relay D{n} input"),
                465.034375e6 + (n - 1) as f64 * 6250.0,
                467,
                false,
                false,
                false,
            );
            add(
                format!("relay D{n} output"),
                468.796875e6 + (n - 1) as f64 * 6250.0,
                468,
                false,
                false,
                false,
            );
        }
        v
    })
}

/// The plan channel within 1.5 kHz of `hz`.
pub fn find_channel(hz: f64) -> Option<&'static Channel> {
    let mut best = None;
    let mut bd = 1500.0;
    for c in plan() {
        let d = (c.hz - hz).abs();
        if d <= bd {
            bd = d;
            best = Some(c);
        }
    }
    best
}
