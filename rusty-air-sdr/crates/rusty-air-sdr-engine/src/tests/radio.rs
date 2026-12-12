// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Radio settings, the rate choice and the audio clean-up commands.

use super::*;
use crate::{AudioProfile, CleanupChoice};
use rusty_air_sdr_core::{Converter, ConverterMode, RadioSettings};

#[test]
fn converter_tunes_the_radio_to_the_if() {
    let (f, _) = factories(tone_src(10_000.0), 1, None);
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, false), true, f);
    assert!(e.send(Command::SetCenter(7.1e6)));
    let r = RadioSettings {
        converter: Converter::from_preset("hamitup"),
        dbm_offset_db: -30.0,
        ..Default::default()
    };
    assert!(e.send(Command::SetRadioSettings(r)));
    let s = wait_for(&e, 5.0, |s| s.radio_center == 132.1e6);
    assert_eq!(s.center, 7.1e6);
    assert_eq!(s.radio.dbm_offset_db, -30.0);
    // a new antenna frequency moves the radio by the same step
    assert!(e.send(Command::SetCenter(14.2e6)));
    wait_for(&e, 5.0, |s| s.center == 14.2e6 && s.radio_center == 139.2e6);
}

#[test]
fn high_side_lnb_mirrors_the_spectrum_back() {
    let (f, _) = factories(tone_src(10_000.0), 1, None);
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, false), true, f);
    wait_for(&e, 5.0, |s| s.status.text == "10000");
    let mut c = Converter::from_preset("custom");
    c.lo_hz = 1000e6;
    c.mode = ConverterMode::HighLo;
    assert!(e.send(Command::SetCenter(900e6)));
    assert!(e.send(Command::SetRadioSettings(RadioSettings {
        converter: c,
        ..Default::default()
    })));
    // a tone 10 kHz above the radio's centre is 10 kHz below at the antenna
    let s = wait_for(&e, 5.0, |s| s.status.text == "-10000");
    assert_eq!(s.radio_center, 100e6);
    assert_eq!(s.center, 900e6);
}

#[test]
fn chosen_rate_and_decimation_reopen_the_radio() {
    let rates = Arc::new(std::sync::Mutex::new(Vec::new()));
    let r2 = rates.clone();
    let (mut f, _) = factories(tone_src(0.0), 1, None);
    f.open_source = Box::new(move |_k: &SourceKind, r: &crate::deps::OpenRequest| {
        r2.lock().unwrap().push(r.rate);
        let mut c = tone_src(0.0);
        c.rate = r.rate;
        Ok(Box::new(FakeSource {
            c,
            n: 0,
            center: 100e6,
        }) as Box<dyn Source>)
    });
    f.rate_follows_mode = crate::deps::rate_follows_mode;
    let mut c = cfg(ModeId("ais"), 0.0, false);
    c.source = SourceKind::RtlUsb { index: 0 };
    let e = Engine::spawn_with(c, true, f);
    let s = wait_for(&e, 5.0, |s| s.sample_rate == 2.4e6);
    assert_eq!(
        (s.auto_rate, s.asked_rate, s.rate_request),
        (2.4e6, 2.4e6, None)
    );
    assert!(s.rate_note.is_none());
    assert!(e.send(Command::SetSampleRate(Some(1.024e6))));
    wait_for(&e, 5.0, |s| s.sample_rate == 1.024e6 && s.running);
    assert!(e.send(Command::SetRadioSettings(RadioSettings {
        decimation: 2,
        ..Default::default()
    })));
    let s = wait_for(&e, 5.0, |s| s.sample_rate == 2.048e6 && s.running);
    assert_eq!(s.rate_request, Some(1.024e6));
    assert!(e.send(Command::SetSampleRate(None)));
    wait_for(&e, 5.0, |s| s.sample_rate == 3.2e6 && s.running);
    assert_eq!(*rates.lock().unwrap(), [2.4e6, 1.024e6, 2.048e6, 3.2e6]);
    // a wideband mode on an RTL-SDR: the fastest steady rate and a note, no error
    assert!(e.send(Command::SetRadioSettings(RadioSettings::default())));
    assert!(e.send(Command::SetMode(ModeId("atsc"))));
    let s = wait_for(&e, 5.0, |s| {
        s.mode == Some(ModeId("atsc")) && s.running && s.sample_rate == 2.4e6
    });
    assert_eq!(s.asked_rate, 2.4e6);
    let note = s.rate_note.clone().unwrap_or_default();
    assert!(note.contains("wants 10.76 Msps"), "{note}");
}

#[test]
fn cleanup_choice_and_settings_reach_the_snapshot() {
    let (f, _) = factories(tone_src(0.0), 1, None);
    let e = Engine::spawn_with(cfg(ModeId("nfm"), 0.0, false), false, f);
    let s = wait_for(&e, 5.0, |s| s.cleanup.profile.is_some());
    assert_eq!(s.cleanup.profile, Some(AudioProfile::Nfm));
    assert!(s.cleanup.automatic && !s.cleanup.settings.master);
    let on = AudioProfile::Ssb.preset().with_master(true);
    assert!(e.send(Command::SetCleanup {
        profile: AudioProfile::Ssb,
        settings: on.clone(),
    }));
    assert!(e.send(Command::SetCleanupChoice {
        mode: ModeId("nfm"),
        choice: CleanupChoice::Profile(AudioProfile::Ssb),
    }));
    let s = wait_for(&e, 5.0, |s| s.cleanup.profile == Some(AudioProfile::Ssb));
    assert!(!s.cleanup.automatic);
    assert_eq!(s.cleanup.settings, on);
    // the mode with no choice of its own keeps its automatic kind
    assert!(e.send(Command::SetMode(ModeId("ais"))));
    let s = wait_for(&e, 5.0, |s| s.mode == Some(ModeId("ais")));
    assert_eq!(s.cleanup.profile, Some(AudioProfile::Off));
    assert!(s.cleanup.automatic);
}

#[test]
fn second_mode_decodes_its_own_channel() {
    // the tone is 10 kHz above the centre (100 MHz); the first mode is at
    // the centre, the second at the tone
    let (f, _) = factories(tone_src(10_000.0), 1, None);
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, false), true, f);
    wait_for(&e, 5.0, |s| s.status.text == "10000");
    assert!(e.send(Command::SetSecondMode(Some(crate::SecondSpec {
        mode: ModeId("ais"),
        freq: 100.01e6,
        audio: false,
    }))));
    let s = wait_for(&e, 5.0, |s| s.second.active && s.second.status.text == "0");
    assert!(s.second.note.is_none());
    assert_eq!(s.status.text, "10000");
    // the decodes of both receivers come out
    let t0 = std::time::Instant::now();
    let mut at_dc = false;
    while !at_dc && t0.elapsed().as_secs() < 5 {
        at_dc = e.take_decodes(1000).iter().any(|d| {
            d.fields
                .iter()
                .any(|(k, v)| k == "freq" && v.parse::<f32>().is_ok_and(|f| f.abs() < 100.0))
        });
        std::thread::sleep(Duration::from_millis(5));
    }
    assert!(at_dc);
    // a frequency out of the band stops it, with a note
    assert!(e.send(Command::SetSecondMode(Some(crate::SecondSpec {
        mode: ModeId("ais"),
        freq: 200e6,
        audio: false,
    }))));
    wait_for(&e, 5.0, |s| {
        !s.second.active && s.second.note.as_deref() == Some("does not fit in the captured band")
    });
    assert!(e.send(Command::SetSecondMode(None)));
    wait_for(&e, 5.0, |s| s.second.spec.is_none());
}

#[test]
fn listening_channels_run_together() {
    // the tone is 10 kHz above the centre (100 MHz): channel 1 sits on it,
    // channel 2 is 70 kHz away (the tone is out of its 96 kHz channel), channel 3 is out of the band
    let (f, _) = factories(tone_src(10_000.0), 1, None);
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, false), true, f);
    wait_for(&e, 5.0, |s| s.status.text == "10000");
    let spec = |id, freq| crate::ListenSpec {
        id,
        mode: ModeId("ais"),
        freq,
        play: false,
        audio_out: None,
    };
    let (tx, rx) = crossbeam_channel::bounded(4);
    let mut one = spec(1, 100.01e6);
    one.audio_out = Some(tx);
    assert!(e.send(Command::SetListen(vec![
        one,
        spec(2, 99.94e6),
        spec(3, 300e6)
    ])));
    let s = wait_for(&e, 5.0, |s| {
        s.listen.len() == 3 && s.listen[0].active && s.listen[1].active && s.listen[0].decodes > 0
    });
    assert_eq!(s.listen[0].status.text, "0");
    assert!(
        s.listen[0].level_db > s.listen[1].level_db + 10.0,
        "{} {}",
        s.listen[0].level_db,
        s.listen[1].level_db
    );
    assert!(!s.listen[2].active);
    assert_eq!(
        s.listen[2].note.as_deref(),
        Some("does not fit in the captured band")
    );
    assert_eq!(s.status.text, "10000");
    // the fake receiver gives no sound: nothing in the recording queue
    assert!(rx.try_recv().is_err());
    // a channel kept by id keeps its decode count; an empty list stops all
    assert!(e.send(Command::SetListen(vec![spec(1, 100.01e6)])));
    let s = wait_for(&e, 5.0, |s| s.listen.len() == 1);
    assert!(s.listen[0].decodes > 0);
    assert!(e.send(Command::SetListen(Vec::new())));
    wait_for(&e, 5.0, |s| s.listen.is_empty());
}
