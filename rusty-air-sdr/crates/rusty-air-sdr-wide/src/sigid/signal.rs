// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The one way to name a signal of a radio's span, for every caller: the
//! identifier panel ("Tuned channel", "All signals", "Strongest signal", a
//! selection on the spectrum) and the Sweep tab's "name new signals".
//!
//! They used to differ: "All signals" ran two decoders per signal and
//! padded the region by 10 %, the scan measured 0.6 s in a fixed window of
//! +-6 kHz or more and ran no decoder at all, and only "Tuned channel"
//! looked up the signal's own edges and let four decoders prove it. A
//! signal the receiver named right came out wrong in the scan.
//!
//! Here also: a plain carrier that is the radio itself, its DC offset at the
//! centre or a harmonic of its reference clock, is named as such and not as
//! "Meteor scatter / VOR / ILS".

use super::*;

/// The reference clocks of common radios, Hz, and who uses them.
const CLOCKS: &[(f64, &str)] = &[
    (28.8e6, "RTL-SDR"),
    // before 24/25/26 MHz: a HackRF showed spurs at 130, 140, 150, 390,
    // 420, 870 MHz ... (130 is also 5 x 26 MHz)
    (10e6, "HackRF"),
    (24e6, "SDRplay"),
    (25e6, "Airspy"),
    (26e6, "a 26 MHz TCXO"),
];

/// How far a clock harmonic may lie from n x the clock (the radio's own
/// spur moves with its tuning error, so it shows almost exactly; a
/// frequency correction set in the app moves it a little).
const CLOCK_PPM: f64 = 3.0;

/// The lowest rate a region is brought to (the narrow receivers that its
/// decoders need take up to 4x the rate they are fed).
const NARROW_RATE: f64 = 96e3;

/// Name the signal between `lo_hz` and `hi_hz` (from the samples' centre,
/// `rf_hz`; lo == hi: the strongest), with the decoders of the best
/// candidates as proof.
pub fn identify_region(x: &[Complex32], fs: f64, rf_hz: f64, lo_hz: f64, hi_hz: f64) -> IdResult {
    // a narrow region of a wide span: brought to baseband first. The
    // identifier and its decoders keep 4 Mi samples, 0.4 s at the 10 MS/s
    // of a HackRF: a 2 s capture was cut to that, narrow carriers came out
    // "too short a capture" and the decoders read nothing
    let c = 0.5 * (lo_hz + hi_hz);
    let out = (3.0 * (hi_hz - lo_hz)).max(NARROW_RATE);
    if hi_hz > lo_hz && out <= 0.5 * fs {
        let mut m = Vec::new();
        rusty_air_sdr_dsp::Mixer::new(fs, -c).process(x, &mut m);
        let mut y = Vec::new();
        rusty_air_sdr_dsp::Resampler::new(fs, out).process(&m, &mut y);
        let o = Options {
            rf_hz: rf_hz + c,
            lo_hz: lo_hz - c,
            hi_hz: hi_hz - c,
        };
        let mut r = identify_verified(&y, out, &o, MAX_TRIES);
        // from the span's centre again (the centre spike is found there)
        r.f.centre_hz += c;
        explain_carrier(&mut r, fs);
        return r;
    }
    let o = Options {
        rf_hz,
        lo_hz,
        hi_hz,
    };
    let mut r = identify_verified(x, fs, &o, MAX_TRIES);
    explain_carrier(&mut r, fs);
    r
}

/// Name a signal that [`find_regions`] or [`region_at`] found: its region
/// with a margin for the skirts.
pub fn identify_signal(x: &[Complex32], fs: f64, rf_hz: f64, reg: &Region) -> IdResult {
    let pad = (reg.bw_hz * 0.15).max(fs / 4096.0 * 2.0);
    identify_region(x, fs, rf_hz, reg.lo_hz - pad, reg.hi_hz + pad)
}

/// Name the signal at `hz` (a click, the tuned channel, a scan hit). The
/// width of a mode or of a hit is not the signal's (a 25 kHz carrier
/// under a 12.5 kHz mode is measured whole): the signal's own edges are
/// looked up, `width_hz` is used only when nothing stands out there.
pub fn identify_at(
    x: &[Complex32],
    fs: f64,
    rf_hz: f64,
    hz: f64,
    width_hz: f64,
) -> (Region, IdResult) {
    let reg = region_at(x, fs, hz, width_hz.max(fs / 4096.0 * 8.0));
    let r = identify_signal(x, fs, rf_hz, &reg);
    (reg, r)
}

/// Name every signal of the span (the strongest `max_n` that `keep` lets
/// through), each the same way as [`identify_at`].
pub fn identify_all(
    x: &[Complex32],
    fs: f64,
    rf_hz: f64,
    max_n: usize,
    keep: impl Fn(&Region) -> bool,
) -> Vec<(Region, IdResult)> {
    find_regions(x, fs, max_n, 8.0)
        .into_iter()
        .filter(|r| keep(r))
        .map(|reg| {
            let r = identify_signal(x, fs, rf_hz, &reg);
            (reg, r)
        })
        .collect()
}

/// A narrow plain carrier that the radio makes itself goes on top, with
/// why: at the very centre it is the DC offset, on n x a common reference
/// clock it is a harmonic of the clock. The candidates of the table stay
/// below it.
fn explain_carrier(r: &mut IdResult, fs: f64) {
    let f = &r.f;
    // a spur with some phase noise on it is not always measured as a plain
    // carrier (a HackRF's 410, 430, 450, 470 MHz read "GMSK / MSK, 469 Hz
    // wide", its 150 MHz pi/4-DQPSK): narrow, steady and decoded by
    // nothing counts too, but on a clock harmonic only within 1 ppm
    let plain = f.module == Mod::Carrier;
    let decoded = r.cands.iter().any(|c| c.decodes.is_some_and(|n| n > 0));
    let steady = f.obw_hz <= 1000.0 && f.duty >= 0.97 && !decoded;
    if !f.valid || f.obw_hz > 2000.0 || !(plain || steady) {
        return;
    }
    let (name, evidence) = if f.centre_hz.abs() <= (fs / 4096.0).max(50.0) {
        (
            "Radio DC offset (centre spike)".to_string(),
            vec![
                format!(
                    "a plain carrier {:.0} Hz from the centre of the span",
                    f.centre_hz
                ),
                "most radios show their own spike there; tune a little beside the signal you want"
                    .into(),
            ],
        )
    } else if let Some((n, clock, who, ppm)) =
        clock_harmonic(f.rf_hz).filter(|h| plain || h.3.abs() <= 1.0)
    {
        (
            format!("Radio clock spur ({n} x {} MHz)", clock / 1e6),
            vec![
                format!(
                    "a plain carrier at {:.4} MHz, {ppm:+.1} ppm from {n} x {} MHz, the reference clock of {who}",
                    f.rf_hz / 1e6,
                    clock / 1e6
                ),
                "not on the air: it stays at the same frequency when the radio tunes".into(),
            ],
        )
    } else {
        return;
    };
    let top = r.cands.first().map_or(0.0, |c| c.score);
    r.cands.insert(
        0,
        Candidate {
            name,
            family: "Radio artefact".into(),
            score: (top + 40.0).min(100.0),
            evidence,
            why: "made by the radio, not received".into(),
            ..Candidate::default()
        },
    );
    calibrate(r);
    r.headline = headline(r);
}

/// The harmonic of a common reference clock at `rf_hz`: (n, clock, who
/// uses it, error in ppm).
fn clock_harmonic(rf_hz: f64) -> Option<(u32, f64, &'static str, f64)> {
    CLOCKS.iter().find_map(|&(clock, who)| {
        let n = (rf_hz / clock).round();
        if n < 1.0 {
            return None;
        }
        let ppm = (rf_hz / (n * clock) - 1.0) * 1e6;
        (ppm.abs() <= CLOCK_PPM).then_some((n as u32, clock, who, ppm))
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sigid::tests::noise;

    fn tone(x: &mut [Complex32], fs: f64, hz: f64, amp: f32) {
        for (i, v) in x.iter_mut().enumerate() {
            let ph = 2.0 * PI * hz * i as f64 / fs;
            *v += Complex32::new(amp * ph.cos() as f32, amp * ph.sin() as f32);
        }
    }

    #[test]
    fn a_clock_harmonic_is_found_within_a_few_ppm() {
        // 15 x 28.8 MHz, as an RTL-SDR showed it (431.993802 MHz + 6354 Hz)
        let (n, clock, who, ppm) = clock_harmonic(432_000_156.0).unwrap();
        assert_eq!((n, clock, who), (15, 28.8e6, "RTL-SDR"));
        assert!(ppm.abs() < 1.0, "{ppm}");
        assert!(clock_harmonic(428.85e6).is_none());
        assert!(clock_harmonic(431.99e6).is_none());
    }

    #[test]
    fn the_centre_spike_and_a_clock_spur_are_named_as_the_radio() {
        let fs = 240e3;
        let mut x = noise(1 << 19, 0.01, 3);
        tone(&mut x, fs, 0.0, 0.3);
        tone(&mut x, fs, 6354.0, 0.3);
        tone(&mut x, fs, -40e3, 0.3);
        let rf = 431_993_802.0;
        let (_, dc) = identify_at(&x, fs, rf, 0.0, 12.5e3);
        assert!(
            dc.cands
                .first()
                .is_some_and(|c| c.name.contains("DC offset")),
            "{} {:?}",
            dc.headline,
            dc.f.module
        );
        assert_eq!(dc.verdict, Verdict::Likely, "{}", dc.headline);
        let (_, spur) = identify_at(&x, fs, rf, 6354.0, 12.5e3);
        assert!(
            spur.cands[0].name.contains("15 x 28.8 MHz"),
            "{}",
            spur.headline
        );
        // a carrier on no clock harmonic keeps the table's names
        let (_, other) = identify_at(&x, fs, rf, -40e3, 12.5e3);
        assert!(
            other
                .cands
                .first()
                .is_none_or(|c| c.family != "Radio artefact"),
            "{}",
            other.headline
        );
    }

    #[test]
    fn signals_inside_a_narrower_radio_filter_are_found_one_by_one() {
        // 5 MS/s with the radio's filter 3.6 MHz wide: the edges are 17 dB
        // under the passband; the floor was taken there and the whole
        // passband came out as one signal
        let fs = 5e6;
        let n = 1 << 20;
        let mut x = noise(n, 0.02, 5);
        let mut f = x.clone();
        FftPlanner::new().plan_fft_forward(n).process(&mut f);
        for (k, v) in f.iter_mut().enumerate() {
            let hz = if k < n / 2 {
                k as f64
            } else {
                k as f64 - n as f64
            } * fs
                / n as f64;
            if hz.abs() > 1.8e6 {
                *v *= 0.14;
            }
        }
        FftPlanner::new().plan_fft_inverse(n).process(&mut f);
        x = f.iter().map(|v| v / n as f32).collect();
        for hz in [-1.2e6, -300e3, 700e3, 1.5e6] {
            tone(&mut x, fs, hz, 0.02);
        }
        let regs = find_regions(&x, fs, 12, 8.0);
        assert!(regs.len() >= 4, "{regs:?}");
        assert!(regs.iter().all(|r| r.bw_hz < 50e3), "{regs:?}");
    }

    #[test]
    fn hackrf_spurs_in_a_10_msps_span_are_named_as_the_radio() {
        // a 2 s capture at 10 MS/s: the centre spike (blank before: the
        // capture was cut to 0.4 s) and a 13 x 10 MHz spur with phase
        // noise on it (read "GMSK / MSK" before)
        let fs = 10e6;
        let mut x = noise(20_000_000, 0.02, 7);
        tone(&mut x, fs, 0.0, 0.3);
        let mut ph = 0.0f64;
        let mut seed = 99u64;
        for (i, v) in x.iter_mut().enumerate() {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            ph += ((seed >> 11) as f64 / (1u64 << 53) as f64 - 0.5) * 0.004;
            let a = 2.0 * PI * -1e6 * i as f64 / fs + ph;
            *v += Complex32::new(0.04 * a.cos() as f32, 0.04 * a.sin() as f32);
        }
        let rf = 131e6;
        let all = identify_all(&x, fs, rf, 12, |_| true);
        let name = |hz: f64| {
            all.iter()
                .find(|(r, _)| (r.centre_hz - hz).abs() < 5e3)
                .and_then(|(_, r)| r.cands.first().map(|c| c.name.clone()))
                .unwrap_or_default()
        };
        assert!(name(0.0).contains("DC offset"), "{}", name(0.0));
        assert!(name(-1e6).contains("13 x 10 MHz"), "{}", name(-1e6));
    }
}
