// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The DC spike modes (finding F27): a carrier exactly on the centre the
//! user chose.

use super::*;
use crate::DcMode;

const ON_AIR: Hz = 145.5e6;

/// A radio: a carrier at `ON_AIR` Hz, seen at its offset from the radio's
/// own centre, plus a DC spike of the radio at that centre.
struct Radio {
    center: Hz,
    n: u64,
    /// Refuse each frequency near `ON_AIR` but `ON_AIR` itself.
    refuse_beside: bool,
}

impl Source for Radio {
    fn sample_rate(&self) -> f64 {
        RATE
    }
    fn center_frequency(&self) -> Hz {
        self.center
    }
    fn set_center_frequency(&mut self, f: Hz) -> Result<Hz> {
        if self.refuse_beside && f != ON_AIR && (f - ON_AIR).abs() < 1e6 {
            return Err(rusty_air_sdr_core::Error::Device("refused".into()));
        }
        self.center = f;
        Ok(f)
    }
    fn set_gain(&mut self, _db: Option<f32>) -> Result<()> {
        Ok(())
    }
    fn read(&mut self, out: &mut [Complex32]) -> Result<usize> {
        let f = ON_AIR - self.center;
        for o in out.iter_mut() {
            let p = std::f64::consts::TAU * f * self.n as f64 / RATE;
            *o = Complex32::new(0.5 * p.cos() as f32 + 0.2, 0.5 * p.sin() as f32);
            self.n += 1;
        }
        Ok(out.len())
    }
    fn is_realtime(&self) -> bool {
        false
    }
    fn describe(&self) -> String {
        "radio".into()
    }
}

fn radio_engine() -> Engine {
    radio_engine_with(false)
}

fn radio_engine_with(refuse_beside: bool) -> Engine {
    let (mut f, _) = factories(tone_src(0.0), 0, None);
    f.open_source = Box::new(move |_k: &SourceKind, _r: &crate::deps::OpenRequest| {
        Ok(Box::new(Radio {
            center: 0.0,
            n: 0,
            refuse_beside,
        }) as Box<dyn Source>)
    });
    let mut c = cfg(ModeId("nfm"), 0.0, false);
    c.source = SourceKind::Device {
        driver: "fake".into(),
        args: String::new(),
    };
    let e = Engine::spawn_with(c, true, f);
    assert!(e.send(Command::SetCenter(ON_AIR)));
    e
}

/// The spectrum level at the centre (the middle bin).
fn centre_db(s: &crate::Snapshot) -> f32 {
    s.spectrum[s.spectrum.len() / 2]
}

#[test]
fn tune_beside_keeps_a_carrier_on_the_centre() {
    let e = radio_engine();
    let s = wait_for(&e, 10.0, |s| {
        s.dc_shift != 0.0 && s.spectrum_seq > 30 && s.status.text == "0"
    });
    assert_eq!(s.dc_mode, DcMode::TuneBeside);
    assert!(s.dc_removal);
    // the user still listens at the centre; the radio sits beside it
    assert_eq!(s.center, ON_AIR);
    assert_eq!(s.radio_center, ON_AIR - s.dc_shift);
    assert!(s.dc_shift.abs() >= 12_500.0 / 2.0 + 25_000.0);
    assert!(centre_db(&s) > -10.0, "carrier {} dB", centre_db(&s));
}

#[test]
fn remove_notches_a_carrier_on_the_centre_and_off_keeps_it() {
    let e = radio_engine();
    assert!(e.send(Command::SetDcMode(DcMode::Remove)));
    let s0 = wait_for(&e, 10.0, |s| {
        s.dc_mode == DcMode::Remove && s.spectrum_seq > 5
    });
    let s = wait_for(&e, 10.0, |s| s.spectrum_seq > s0.spectrum_seq + 30);
    assert_eq!(s.dc_shift, 0.0);
    assert_eq!(s.radio_center, ON_AIR);
    assert!(centre_db(&s) < -30.0, "carrier {} dB", centre_db(&s));
    // the old command: off, then on again goes back to tune beside
    assert!(e.send(Command::SetDcRemoval(false)));
    let s = wait_for(&e, 10.0, |s| s.dc_mode == DcMode::Off);
    assert!(!s.dc_removal);
    assert!(e.send(Command::SetDcRemoval(true)));
    wait_for(&e, 10.0, |s| {
        s.dc_mode == DcMode::TuneBeside && s.dc_shift != 0.0
    });
}

#[test]
fn no_shift_when_the_channel_is_clear_of_the_centre() {
    let e = radio_engine();
    assert!(e.send(Command::SetOffset(50_000.0)));
    let s = wait_for(&e, 10.0, |s| s.offset == 50_000.0 && s.spectrum_seq > 10);
    assert_eq!(s.dc_shift, 0.0);
}

#[test]
fn the_wrapped_edge_of_tune_beside_is_blank() {
    let e = radio_engine();
    let s = wait_for(&e, 10.0, |s| s.dc_shift != 0.0 && s.spectrum_seq > 30);
    let n = s.spectrum.len();
    let bin = RATE / n as f64;
    let (lo, hi) = crate::valid_span(RATE, s.dc_shift);
    assert!(hi < RATE / 2.0 - 30_000.0 || lo > -RATE / 2.0 + 30_000.0);
    let freq = |i: usize| (i as f64 - (n / 2) as f64) * bin;
    let wrapped: Vec<f32> = (0..n)
        .filter(|&i| freq(i) < lo || freq(i) > hi)
        .map(|i| s.spectrum[i])
        .collect();
    assert!(wrapped.len() as f64 >= 0.9 * s.dc_shift.abs() / bin);
    let floor = (0..n)
        .filter(|&i| freq(i) >= lo && freq(i) <= hi)
        .map(|i| s.spectrum[i])
        .fold(f32::INFINITY, f32::min);
    assert!(
        wrapped.iter().all(|&v| v == floor),
        "the wrapped edge is flat at the floor"
    );
}

#[test]
fn a_tune_error_goes_back_to_the_centre_without_a_shift() {
    let e = radio_engine_with(true);
    let s = wait_for(&e, 10.0, |s| {
        s.dc_mode == DcMode::Remove && s.spectrum_seq > 10
    });
    assert_eq!(s.dc_shift, 0.0);
    assert_eq!(s.radio_center, ON_AIR);
    assert_eq!(s.center, ON_AIR);
    assert!(s.dc_removal);
    assert!(
        s.error
            .as_deref()
            .is_some_and(|e| e.contains("tune beside")),
        "{:?}",
        s.error
    );
}
