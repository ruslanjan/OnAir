// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The signal under the pointer: its edges in the spectrum, for
//! "Identify signal" (the C++ app marks the region in the same way).

use std::ops::Range;

/// A signal must be this far above the noise floor, dB.
const ABOVE_FLOOR_DB: f32 = 6.0;
/// The search for an edge goes over a dip of this many bins.
const GAP_BINS: usize = 3;

/// The bins of the signal at `bin`: from `bin` to both sides while the
/// level is over the floor (`floor` dB) by [`ABOVE_FLOOR_DB`]; short dips
/// do not end it. The signal can start up to `reach` bins beside `bin` (the
/// pointer is seldom exact). None when there is only noise there.
pub fn signal_bins(spec: &[f32], bin: usize, floor: f32, reach: usize) -> Option<Range<usize>> {
    let n = spec.len();
    if n == 0 || !floor.is_finite() {
        return None;
    }
    let bin = bin.min(n - 1);
    let over = |i: usize| spec[i].is_finite() && spec[i] >= floor + ABOVE_FLOOR_DB;
    // the nearest bin over the threshold, at most `reach` away
    let start = (0..=reach).find_map(|d| {
        let (a, b) = (bin.checked_sub(d), bin + d);
        a.filter(|&i| over(i))
            .or_else(|| (b < n && over(b)).then_some(b))
    })?;
    let (mut lo, mut hi) = (start, start);
    let mut gap = 0;
    for i in (0..start).rev() {
        if over(i) {
            lo = i;
            gap = 0;
        } else {
            gap += 1;
            if gap > GAP_BINS {
                break;
            }
        }
    }
    gap = 0;
    for i in start + 1..n {
        if over(i) {
            hi = i;
            gap = 0;
        } else {
            gap += 1;
            if gap > GAP_BINS {
                break;
            }
        }
    }
    Some(lo..hi + 1)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn finds_the_edges() {
        let mut s = vec![-100.0f32; 200];
        for v in &mut s[50..80] {
            *v = -60.0;
        }
        s[60] = -99.0; // a dip of one bin
        assert_eq!(signal_bins(&s, 65, -100.0, 4), Some(50..80));
        // the pointer is 3 bins beside the signal
        assert_eq!(signal_bins(&s, 47, -100.0, 4), Some(50..80));
        assert_eq!(signal_bins(&s, 82, -100.0, 4), Some(50..80));
        // only noise
        assert_eq!(signal_bins(&s, 150, -100.0, 4), None);
        assert_eq!(signal_bins(&[], 0, -100.0, 4), None);
        assert_eq!(signal_bins(&s, 9999, f32::NAN, 4), None);
        // a signal at the edge of the band
        for v in &mut s[190..] {
            *v = -50.0;
        }
        assert_eq!(signal_bins(&s, 199, -100.0, 0), Some(190..200));
    }
}
