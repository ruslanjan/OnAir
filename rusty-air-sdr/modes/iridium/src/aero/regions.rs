// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The carriers in one spectrum of the band search.

use super::Region;

/// A stretch above the floor that is wider than this is no carrier.
const MAX_WIDTH_HZ: f64 = 40000.0;

/// The carriers in `s` (power per bin, the lowest frequency first, `bin` Hz apart, the middle bin at 0 Hz): the
/// stretches of the bins allowed by `ok` that are more than 3 dB above `floor`.
///
/// A stretch that is too wide for a carrier is looked into again with the floor inside it (its median), and so on.
/// That is the case of a recording narrower than the input (a 48 kHz file played into the 1.2 MHz of the mode): its
/// own noise stands as a block far above the empty rest of the band, the carrier stands on that block, and around
/// both lie the skirts of the search's window.
pub(super) fn find(s: &[f32], ok: &[bool], floor: f32, bin: f64) -> Vec<Region> {
    let mut regs = Vec::new();
    let mut todo: Vec<(usize, usize, f32)> = stretches(s, ok, floor, 0, s.len())
        .into_iter()
        .map(|(a, b)| (a, b, floor))
        .collect();
    todo.reverse();
    // every look inside keeps less than half of the bins, so this ends by itself
    while let Some((a, b, floor)) = todo.pop() {
        if ((b - a + 1) as f64 * bin) < MAX_WIDTH_HZ {
            regs.extend(region(s, a, b, floor, bin));
            continue;
        }
        let mut inside: Vec<f32> = s[a..=b].to_vec();
        let mid = inside.len() / 2;
        inside.select_nth_unstable_by(mid, |x, y| x.total_cmp(y));
        let local = inside[mid];
        if local > floor {
            todo.extend(
                stretches(s, ok, local, a, b + 1)
                    .into_iter()
                    .rev()
                    .map(|(a, b)| (a, b, local)),
            );
        }
    }
    regs
}

/// First and last bin of each stretch above twice the floor in `from..to`; a gap of up to two bins does not end it.
fn stretches(s: &[f32], ok: &[bool], floor: f32, from: usize, to: usize) -> Vec<(usize, usize)> {
    let thr = floor * 2.0;
    let mut out = Vec::new();
    let mut j = from;
    while j < to {
        if !ok[j] || s[j] <= thr {
            j += 1;
            continue;
        }
        let (a, mut b, mut gap) = (j, j, 0);
        let mut k = j + 1;
        while k < to && ok[k] && (s[k] > thr || gap < 2) {
            if s[k] > thr {
                b = k;
                gap = 0;
            } else {
                gap += 1;
            }
            k += 1;
        }
        out.push((a, b));
        j = b + 1;
    }
    out
}

fn region(s: &[f32], a: usize, b: usize, floor: f32, bin: f64) -> Option<Region> {
    let f_of = |j: usize| (j as f64 - (s.len() / 2) as f64) * bin;
    let (mut ws, mut fs, mut peak) = (0f64, 0f64, 0f64);
    for q in a..=b {
        let w = (s[q] as f64 - floor as f64).max(0.0);
        ws += w;
        fs += w * f_of(q);
        peak = peak.max(s[q] as f64);
    }
    (ws > 0.0).then(|| Region {
        freq: fs / ws,
        width: (b - a + 1) as f64 * bin,
        peak_db: 10.0 * (peak / floor as f64).log10(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    const N: usize = 8192;
    const BIN: f64 = 1.2e6 / N as f64;

    fn spectrum(parts: &[(f64, f64, f32)]) -> Vec<f32> {
        let mut s = vec![1e-9f32; N];
        for &(centre, width, level) in parts {
            for (j, v) in s.iter_mut().enumerate() {
                if ((j as f64 - (N / 2) as f64) * BIN - centre).abs() <= width / 2.0 {
                    *v = level;
                }
            }
        }
        s
    }

    #[test]
    fn a_carrier_on_the_noise_of_a_narrow_recording() {
        // the noise of a 48 kHz recording 60 dB above the empty band, a 10.5 kbit/s carrier 30 dB above that noise
        let s = spectrum(&[(0.0, 48000.0, 1e-3), (2000.0, 12000.0, 1.0)]);
        let r = find(&s, &vec![true; N], 1e-9, BIN);
        assert_eq!(r.len(), 1, "{r:?}");
        assert!(
            (r[0].freq - 2000.0).abs() < 200.0 && (r[0].width - 12000.0).abs() < 600.0,
            "{r:?}"
        );
        assert!((r[0].peak_db - 30.0).abs() < 0.5, "{r:?}");
        // the noise alone is no carrier
        assert!(
            find(
                &spectrum(&[(0.0, 48000.0, 1e-3)]),
                &vec![true; N],
                1e-9,
                BIN
            )
            .is_empty()
        );
    }

    #[test]
    fn carriers_on_the_floor_of_the_band() {
        let s = spectrum(&[
            (-200e3, 12000.0, 1e-6),
            (150e3, 1500.0, 1e-7),
            (300e3, 60000.0, 1e-7),
        ]);
        let r = find(&s, &vec![true; N], 1e-9, BIN);
        assert_eq!(r.len(), 2, "{r:?}");
        assert!(
            (r[0].freq + 200e3).abs() < 200.0 && (r[0].peak_db - 30.0).abs() < 0.5,
            "{r:?}"
        );
        assert!(
            (r[1].freq - 150e3).abs() < 200.0 && (r[1].width - 1500.0).abs() < 300.0,
            "{r:?}"
        );
    }
}
