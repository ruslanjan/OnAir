// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The preview of what will be sent (port of `app/panels/tx_preview.cpp` and `tx_step_send.cpp`): a short
//! piece of the signal is made in memory (or taken from the running session's tap) and turned into a spectrum,
//! waterfall rows, constellation points and the level readouts (peak, RMS, occupied bandwidth).

use crate::measure::{self, level, obw_below_peak_hz, obw_hz, welch_psd};
use crate::payload::Payload;
use rusty_air_sdr_core::Complex32;
use rustfft::FftPlanner;
use rustfft::num_complex::Complex32 as C32;

/// The most samples a preview makes.
pub const MAX_SAMPLES: usize = 1 << 21;
/// Bins of the spectrum and of a waterfall row.
pub const BINS: usize = 512;
/// Rows of the waterfall.
pub const ROWS: usize = 96;
/// Points of the constellation.
pub const POINTS: usize = 2048;

/// What the preview panes show.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Preview {
    pub rate_hz: f64,
    pub seconds: f64,
    /// (Hz from the centre, dB of full scale) for each bin.
    pub spectrum: Vec<[f64; 2]>,
    /// Rows of [`BINS`] values in dB, the oldest first.
    pub waterfall: Vec<Vec<f32>>,
    /// IQ points (full scale 1).
    pub constellation: Vec<[f32; 2]>,
    pub peak_dbfs: f64,
    pub rms_dbfs: f64,
    pub papr_db: f64,
    /// 99 % of the power.
    pub obw_hz: f64,
    /// Between the points 26 dB below the peak.
    pub obw26_hz: f64,
    pub centre_hz: f64,
    /// The peaks reach full scale: the limiter of the output stage rounds them.
    pub clipping: bool,
}

/// Make at most `seconds` of a payload (at its own rate). Stops when the payload ends.
pub fn render(p: &mut dyn Payload, seconds: f64) -> Vec<Complex32> {
    let max = ((seconds.max(0.0) * p.sample_rate()) as usize).min(MAX_SAMPLES);
    let mut v = Vec::with_capacity(max);
    let mut buf = vec![Complex32::default(); 8192];
    while v.len() < max {
        let want = (max - v.len()).min(buf.len());
        let n = p.fill(&mut buf[..want]);
        v.extend_from_slice(&buf[..n]);
        if n < want {
            break;
        }
    }
    v
}

fn db(x: f64) -> f64 {
    if x > 1e-20 { 10.0 * x.log10() } else { -200.0 }
}

/// The waterfall rows of `x`: [`ROWS`] rows at most, evenly over the samples.
pub fn waterfall(x: &[Complex32]) -> Vec<Vec<f32>> {
    if x.len() < BINS {
        return Vec::new();
    }
    let fft = FftPlanner::<f32>::new().plan_fft_forward(BINS);
    let win: Vec<f32> = (0..BINS)
        .map(|i| 0.5 - 0.5 * (2.0 * std::f32::consts::PI * i as f32 / BINS as f32).cos())
        .collect();
    let rows = (x.len() / BINS).min(ROWS);
    let step = (x.len() - BINS) / rows.max(2).saturating_sub(1).max(1);
    let norm = (BINS as f32 * 0.5).powi(2);
    let mut buf = vec![C32::default(); BINS];
    (0..rows)
        .map(|r| {
            let s = &x[(r * step).min(x.len() - BINS)..][..BINS];
            for (k, b) in buf.iter_mut().enumerate() {
                *b = C32::new(s[k].re * win[k], s[k].im * win[k]);
            }
            fft.process(&mut buf);
            (0..BINS)
                .map(|k| db(f64::from(buf[(k + BINS / 2) % BINS].norm_sqr() / norm)) as f32)
                .collect()
        })
        .collect()
}

/// The readouts and panes of the samples `x` at `rate_hz`.
pub fn analyse(x: &[Complex32], rate_hz: f64) -> Preview {
    let mut p = Preview {
        rate_hz,
        seconds: x.len() as f64 / rate_hz.max(1.0),
        ..Preview::default()
    };
    let (pk, rms) = level(x);
    p.peak_dbfs = 20.0 * f64::from(pk).max(1e-10).log10();
    p.rms_dbfs = 20.0 * f64::from(rms).max(1e-10).log10();
    p.clipping = pk >= 0.999;
    if x.len() < 16 {
        return p;
    }
    p.papr_db = measure::papr(x).papr_db;
    let psd = welch_psd(x, rate_hz, BINS, 256);
    if !psd.is_empty() {
        p.obw_hz = obw_hz(&psd, 0.99);
        p.obw26_hz = obw_below_peak_hz(&psd, 26.0, 0.0);
        p.centre_hz = measure::centroid_hz(&psd);
        // the density of a bin as dB of full scale
        p.spectrum = (0..psd.pw.len())
            .map(|k| [psd.freq_of(k), db(psd.pw[k])])
            .collect();
    }
    p.waterfall = waterfall(x);
    let step = (x.len() / POINTS).max(1);
    p.constellation = x
        .iter()
        .step_by(step)
        .take(POINTS)
        .map(|c| [c.re, c.im])
        .collect();
    p
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::payload::Carrier;
    use crate::voice::{AudioSource, Modulation, VoicePayload};

    #[test]
    fn tone_preview_has_its_level_and_width() {
        let mut v = VoicePayload::new(
            Modulation::Usb,
            AudioSource::Tone {
                hz: 1000.0,
                level: 1.0,
            },
            None,
        );
        let x = render(&mut v, 1.0);
        assert_eq!(x.len(), 48_000);
        let p = analyse(&x, 48_000.0);
        assert!(p.peak_dbfs < 0.0 && p.peak_dbfs > -12.0, "{}", p.peak_dbfs);
        assert!(p.rms_dbfs <= p.peak_dbfs);
        assert!(p.obw_hz < 500.0, "{}", p.obw_hz);
        assert!((p.centre_hz - 1000.0).abs() < 100.0, "{}", p.centre_hz);
        assert_eq!(p.spectrum.len(), BINS);
        let best = p
            .spectrum
            .iter()
            .max_by(|a, b| a[1].total_cmp(&b[1]))
            .unwrap();
        assert!((best[0] - 1000.0).abs() < 200.0);
        assert_eq!(p.waterfall.len(), (48_000 / BINS).min(ROWS));
        assert_eq!(p.waterfall[0].len(), BINS);
        assert_eq!(p.constellation.len(), POINTS);
        assert!(!p.clipping);
    }

    #[test]
    fn carrier_clips_and_short_input_is_safe() {
        let mut c = Carrier {
            rate: 1000.0,
            level: 1.0,
        };
        let x = render(&mut c, 0.5);
        let p = analyse(&x, 1000.0);
        assert!(p.clipping);
        assert!(p.obw_hz < 20.0);
        let e = analyse(&[], 1000.0);
        assert!(e.spectrum.is_empty() && e.waterfall.is_empty() && e.peak_dbfs < -150.0);
        assert!(waterfall(&x[..10]).is_empty());
    }
}
