// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl BoxSum {
    pub(super) fn new(n: usize) -> BoxSum {
        BoxSum {
            r: vec![Complex64::new(0.0, 0.0); n],
            s: Complex64::new(0.0, 0.0),
            i: 0,
            wraps: 0,
        }
    }
    pub(super) fn push(&mut self, v: Complex64) -> Complex64 {
        self.s += v - self.r[self.i];
        self.r[self.i] = v;
        self.i += 1;
        if self.i == self.r.len() {
            self.i = 0;
            self.wraps += 1;
            if self.wraps >= 64 {
                // no drift
                self.wraps = 0;
                self.s = self.r.iter().sum();
            }
        }
        self.s
    }
}

pub(super) fn sym_char(s: u8, st: Station) -> char {
    match s {
        SMARK => 'M',
        SNONE => '-',
        SUNKNOWN => '?',
        _ if matches!(st, Station::Msf | Station::Bpc) => (b'0' + (s & 3)) as char,
        _ => (b'0' + (s & 1)) as char,
    }
}

impl Default for TimeRx {
    fn default() -> Self {
        Self::new()
    }
}
