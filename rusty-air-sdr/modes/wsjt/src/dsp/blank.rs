// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Limits static crashes. On LF and MF most of the noise power can sit in a few percent of the samples (lightning),
//! and a signal far below the noise is only found once those samples are held down.

use std::borrow::Cow;

/// Samples beyond this many standard deviations of the quiet part of the noise are limited to it. Steady noise has
/// 0.3 % of its samples out there, and a lone strong tone none (its peak is 1.4 of them).
const LIMIT_SIGMAS: f32 = 3.0;
/// Below this share of power above the limit the samples are left as they are (steady noise: 3 %).
const MIN_POWER_SHARE: f64 = 0.10;

/// The samples with the impulses limited, or the same samples when there are none to speak of.
pub fn limit_impulses(x: &[f32]) -> Cow<'_, [f32]> {
    if x.len() < 1000 {
        return Cow::Borrowed(x);
    }
    let step = (x.len() / 200_000).max(1);
    let mut mags: Vec<f32> = x.iter().step_by(step).map(|v| v.abs()).collect();
    let mid = mags.len() / 2;
    let (_, med, _) = mags.select_nth_unstable_by(mid, f32::total_cmp);
    let lim = LIMIT_SIGMAS * *med / 0.6745;
    if lim <= 0.0 {
        return Cow::Borrowed(x);
    }
    let (mut all, mut over) = (0f64, 0f64);
    for &v in x {
        let p = f64::from(v) * f64::from(v);
        all += p;
        if v.abs() > lim {
            over += p;
        }
    }
    if over < MIN_POWER_SHARE * all {
        return Cow::Borrowed(x);
    }
    Cow::Owned(x.iter().map(|v| v.clamp(-lim, lim)).collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_crashes_are_limited() {
        // a tone alone, and a tone with noise-like wobble: untouched
        let tone: Vec<f32> = (0..48_000).map(|i| (i as f32 * 0.3).sin()).collect();
        assert!(matches!(limit_impulses(&tone), Cow::Borrowed(_)));
        let mut s = 1u32;
        let mut rnd = move || {
            s = s.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (s >> 8) as f32 / 8_388_608.0 - 1.0
        };
        let noise: Vec<f32> = (0..48_000)
            .map(|_| (0..12).map(|_| rnd()).sum::<f32>())
            .collect();
        assert!(matches!(limit_impulses(&noise), Cow::Borrowed(_)));
        // the same noise with a crash every 500 samples: the crashes come down to the limit
        let mut crashes = noise.clone();
        for v in crashes.iter_mut().step_by(500) {
            *v = 400.0;
        }
        let out = limit_impulses(&crashes);
        assert!(matches!(out, Cow::Owned(_)));
        let peak = out.iter().fold(0f32, |a, v| a.max(v.abs()));
        assert!(peak < 8.0, "{peak}");
    }
}
