// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Default for Settings {
    fn default() -> Self {
        Settings {
            order: Order::Auto,
            baud: 0.0,
            alpha: -2.0,
            span_hz: 0.0,
            snap: true,
            diff: Diff::None,
            scr: Scrambler::None,
            sync: "1ACFFC1D".into(),
            invert: false,
            follow: true,
        }
    }
}

impl Hist {
    pub(super) fn push(&mut self, x: &[Cf]) {
        self.v.extend_from_slice(x);
        if self.cap > 0 && self.v.len() > self.cap + self.cap / 4 {
            let d = self.v.len() - self.cap;
            self.v.drain(..d);
        }
    }
    pub(super) fn tail(&self) -> &[Cf] {
        let n = if self.cap > 0 {
            self.v.len().min(self.cap)
        } else {
            self.v.len()
        };
        &self.v[self.v.len() - n..]
    }
    pub(super) fn clear(&mut self) {
        self.v.clear();
    }
}
