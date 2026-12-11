// SPDX-License-Identifier: GPL-3.0-or-later

//! The finer spectrum of a zoomed plot (`Command::SetSpectrumView`).

use super::*;

#[test]
fn a_zoomed_view_gets_a_finer_spectrum() {
    let (f, _) = factories(tone_src(1000.0), 1, None);
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, false), true, f);
    let s = wait_for(&e, 5.0, |s| s.spectrum_seq > 0);
    assert!(s.detail.is_none(), "the whole band needs no detail");
    assert_eq!(s.spectrum.len(), 1024);

    // 1/16 of the band, from the centre up: 32768 bins for the band
    assert!(e.send(Command::SetSpectrumView(Some((0.5, 0.5625)))));
    let s = wait_for(&e, 10.0, |s| s.detail.is_some());
    let d = s.detail.clone().unwrap();
    assert_eq!(d.fft_size, 32768);
    assert!(d.span.0 <= 0.5 && d.span.1 >= 0.5625, "{:?}", d.span);
    assert!(d.spectrum.len() >= 2048, "{}", d.spectrum.len());
    assert!(d.seq <= s.spectrum_seq);
    assert!(d.rbw_hz < s.spectrum_rbw_hz / 30.0);
    // the tone 1 kHz above the centre is at its place
    let imax = (0..d.spectrum.len()).max_by(|&a, &b| d.spectrum[a].total_cmp(&d.spectrum[b])).unwrap();
    let frac = d.span.0 + (imax as f64 + 0.5) / d.spectrum.len() as f64 * (d.span.1 - d.span.0);
    assert!(((frac - 0.5) * RATE - 1000.0).abs() < 2.0 * RATE / 32768.0, "{frac}");
    // the spectrum of the whole band is as before
    assert_eq!(s.spectrum.len(), 1024);

    // a retune drops it until the new samples fill a frame; the whole band turns it off
    assert!(e.send(Command::SetCenter(123e6)));
    let s = wait_for(&e, 10.0, |s| s.center == 123e6 && s.detail.is_some());
    assert_eq!(s.detail.as_ref().unwrap().fft_size, 32768);
    assert!(e.send(Command::SetSpectrumView(None)));
    wait_for(&e, 5.0, |s| s.detail.is_none());
}
