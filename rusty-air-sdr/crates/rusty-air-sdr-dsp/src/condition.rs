// SPDX-License-Identifier: GPL-3.0-or-later
//! The first pass over a source block: one loop that makes the samples
//! finite, measures the peak and removes the DC spike.
//!
//! After [`condition`] a block holds only finite values. The blocks that
//! follow at the full rate ([`crate::Channelizer`], the spectrum) rely on
//! this and do not test each sample again.

use rusty_air_sdr_core::Complex32;

/// Samples for each update of the DC mean. The loop over one group has no
/// dependency between samples, so the compiler can use vector instructions.
const GROUP: usize = 8;
/// Weight of one sample in the DC mean: the time constant is 2^15 samples
/// (about 14 ms at 2.4 MS/s), so only a few hertz around 0 Hz are removed.
const K: f32 = 1.0 / 32768.0;

/// One sample: `(clean - dc, clean, peak)`. A bad sample becomes `dc`, thus
/// zero after the subtraction, and has no effect on the mean or the peak.
#[inline(always)]
fn one(s: Complex32, dc: Complex32) -> (Complex32, Complex32, f32) {
    let (ar, ai) = (s.re.abs(), s.im.abs());
    let ok = (ar < f32::INFINITY) & (ai < f32::INFINITY);
    let v = if ok { s } else { dc };
    let a = if ar > ai { ar } else { ai };
    (v - dc, v, if ok { a } else { 0.0 })
}

/// Make a source block clean, in one pass:
///
/// * a sample that is not finite becomes zero,
/// * the result is the highest |I| or |Q| of the finite input samples
///   (before the DC removal),
/// * with `dc`, the running mean in `dc` is updated and removed (a
///   one-pole filter; the mean moves one time for each group of 8 samples).
///
/// The output is always finite when `dc` is finite. A `dc` that is not
/// finite starts again at zero.
pub fn condition(block: &mut [Complex32], dc: Option<&mut Complex32>) -> f32 {
    let mut zero = Complex32::default();
    let track = dc.is_some();
    let dc = dc.unwrap_or(&mut zero);
    if !(dc.re.is_finite() && dc.im.is_finite()) {
        *dc = Complex32::default();
    }
    let mut peaks = [0.0f32; GROUP];
    let mut groups = block.chunks_exact_mut(GROUP);
    for g in &mut groups {
        let d = *dc;
        let mut sum = [Complex32::default(); GROUP];
        for i in 0..GROUP {
            let (y, v, a) = one(g[i], d);
            g[i] = y;
            sum[i] = v;
            peaks[i] = if a > peaks[i] { a } else { peaks[i] };
        }
        if track {
            let s = (sum[0] + sum[1]) + (sum[2] + sum[3]) + ((sum[4] + sum[5]) + (sum[6] + sum[7]));
            *dc += (s - d * GROUP as f32) * K;
        }
    }
    let mut peak = peaks.iter().fold(0.0f32, |m, &p| m.max(p));
    for s in groups.into_remainder() {
        let d = *dc;
        let (y, v, a) = one(*s, d);
        *s = y;
        peak = peak.max(a);
        if track {
            *dc += (v - d) * K;
        }
    }
    peak
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn peak_of_a_block_and_bad_samples_become_zero() {
        let mut v = vec![
            Complex32::new(0.1, -0.5),
            Complex32::new(f32::NAN, 0.9),
            Complex32::new(0.3, 0.0),
            Complex32::new(f32::INFINITY, f32::NEG_INFINITY),
        ];
        assert_eq!(condition(&mut v, None), 0.5);
        assert_eq!(v[0], Complex32::new(0.1, -0.5));
        assert_eq!(v[1], Complex32::default());
        assert_eq!(v[3], Complex32::default());
        assert_eq!(condition(&mut [], None), 0.0);
        // the same with a block longer than one group
        let mut long = vec![Complex32::new(0.25, -0.125); 37];
        long[5] = Complex32::new(0.0, f32::NAN);
        long[20] = Complex32::new(-0.75, 0.0);
        long[36] = Complex32::new(0.0, 0.8);
        assert_eq!(condition(&mut long, None), 0.8);
        assert_eq!(long[5], Complex32::default());
        assert!(long.iter().all(|s| s.re.is_finite() && s.im.is_finite()));
    }

    #[test]
    fn dc_spike_is_removed_and_tone_kept() {
        let mut dc = Complex32::default();
        let n = 400_003;
        let mut v: Vec<Complex32> = (0..n)
            .map(|i| {
                let ph = 2.0 * std::f32::consts::PI * 0.01 * i as f32;
                Complex32::new(0.4 + ph.cos(), 0.4 + ph.sin())
            })
            .collect();
        let mut peak = 0.0f32;
        for b in v.chunks_mut(24_001) {
            peak = peak.max(condition(b, Some(&mut dc)));
        }
        assert!((peak - 1.4).abs() < 0.01, "peak {peak}");
        assert!((dc - Complex32::new(0.4, 0.4)).norm() < 0.01, "dc {dc}");
        let tail = &v[n - 100_000..];
        let mean = tail.iter().sum::<Complex32>() / tail.len() as f32;
        assert!(mean.norm() < 0.01, "mean {mean}");
        let p = tail.iter().map(|s| s.norm_sqr()).sum::<f32>() / tail.len() as f32;
        assert!((p - 1.0).abs() < 0.05, "power {p}");
    }

    #[test]
    fn bad_samples_do_not_move_the_mean() {
        let mut dc = Complex32::new(0.25, -0.25);
        let mut bad = vec![Complex32::new(f32::NAN, 1.0); 100];
        assert_eq!(condition(&mut bad, Some(&mut dc)), 0.0);
        assert_eq!(dc, Complex32::new(0.25, -0.25));
        assert!(bad.iter().all(|s| *s == Complex32::default()));
        let mut dc = Complex32::new(f32::NAN, 0.0);
        let mut x = [Complex32::new(1.0, 1.0)];
        condition(&mut x, Some(&mut dc));
        assert!(dc.re.is_finite() && x[0].re.is_finite());
    }
}
