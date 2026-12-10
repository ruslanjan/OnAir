// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The station search and the fine tuning of FM broadcast (finding F1): a
//! recording with the station 350 kHz below its centre.

use super::*;

const WIDE: f64 = 2.4e6;
const STATION: Hz = -350_000.0;

/// An FM broadcast station (pilot and a 1 kHz tone) at `STATION` Hz, in noise.
struct FmSource {
    realtime: bool,
    n: u64,
    phase: f64,
    rng: u64,
}

impl Source for FmSource {
    fn sample_rate(&self) -> f64 {
        WIDE
    }
    fn center_frequency(&self) -> Hz {
        100e6
    }
    fn set_center_frequency(&mut self, f: Hz) -> Result<Hz> {
        Ok(f)
    }
    fn set_gain(&mut self, _db: Option<f32>) -> Result<()> {
        Ok(())
    }
    fn read(&mut self, out: &mut [Complex32]) -> Result<usize> {
        use std::f64::consts::TAU;
        for o in out.iter_mut() {
            let t = self.n as f64 / WIDE;
            let mpx = 0.09 * (TAU * 19_000.0 * t).sin() + 0.5 * (TAU * 1_000.0 * t).sin();
            self.phase = (self.phase + TAU * (STATION + 75_000.0 * mpx) / WIDE) % TAU;
            self.rng ^= self.rng << 13;
            self.rng ^= self.rng >> 7;
            self.rng ^= self.rng << 17;
            let a = (self.rng & 0xffff) as f32 / 65536.0 - 0.5;
            let b = ((self.rng >> 16) & 0xffff) as f32 / 65536.0 - 0.5;
            *o = Complex32::new(
                0.3 * self.phase.cos() as f32 + 0.05 * a,
                0.3 * self.phase.sin() as f32 + 0.05 * b,
            );
            self.n += 1;
        }
        if self.realtime {
            std::thread::sleep(Duration::from_secs_f64(out.len() as f64 / WIDE));
        }
        Ok(out.len())
    }
    fn is_realtime(&self) -> bool {
        self.realtime
    }
    fn describe(&self) -> String {
        "fm station".into()
    }
}

fn fm_engine(realtime: bool, offset: Hz, search: bool) -> Engine {
    let f = Factories {
        open_source: Box::new(move |_k: &SourceKind, _r: &crate::deps::OpenRequest| {
            Ok(Box::new(FmSource {
                realtime,
                n: 0,
                phase: 0.0,
                rng: 0x9E37_79B9,
            }) as Box<dyn Source>)
        }),
        make_receiver: Box::new(crate::deps::make_receiver),
        rate_follows_mode: |_| false,
        open_audio: Box::new(crate::audio::AudioOut::open),
    };
    let e = Engine::spawn_with(cfg(ModeId("fm"), offset, false), false, f);
    assert!(e.send(Command::SetStationSearch(search)));
    assert!(e.send(Command::Start));
    e
}

#[test]
fn a_recording_finds_the_station_off_its_centre() {
    let e = fm_engine(false, 0.0, true);
    // found by the search, then put on the carrier by the fine tuning
    let s = wait_for(&e, 20.0, |s| {
        s.status.locked && (s.offset - STATION).abs() < 2_500.0
    });
    assert!(s.tune_seq >= 1);
    assert!(s.station_search);
    assert!(s.status.snr_db.is_some_and(|v| v > 20.0), "{:?}", s.status);
}

#[test]
fn a_click_beside_the_station_is_fine_tuned() {
    // the user clicked 20 kHz off: no search, the fine tuning moves it
    let e = fm_engine(false, 0.0, true);
    assert!(e.send(Command::SetOffset(STATION + 20_000.0)));
    wait_for(&e, 20.0, |s| (s.offset - STATION).abs() < 2_500.0);
}

#[test]
fn no_search_on_a_live_radio_or_when_off() {
    for (realtime, search) in [(true, true), (false, false)] {
        let e = fm_engine(realtime, 0.0, search);
        wait_for(&e, 10.0, |s| s.spectrum_seq > 20);
        std::thread::sleep(Duration::from_millis(300));
        let s = e.snapshot();
        assert_eq!(s.offset, 0.0, "realtime {realtime} search {search}");
        assert_eq!(s.station_search, search);
    }
}
