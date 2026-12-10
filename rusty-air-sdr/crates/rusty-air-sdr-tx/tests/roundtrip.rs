// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The whole transmit chain into an IQ file, read back and decoded by the matching receiver.

use rusty_air_sdr_core::{Complex32, ModeId, Receiver, RxOutput, Source};
use rusty_air_sdr_dsp::{Mixer, Resampler};
use rusty_air_sdr_modes::registry;
use rusty_air_sdr_tx::dtmf::{DtmfQueue, DtmfTiming};
use rusty_air_sdr_tx::voice::{AudioSource, Modulation, VoicePayload, wav_to_voice_rate, write_wav_mono16};
use rusty_air_sdr_tx::{FileFormat, IqFileSink, ModePayload, Payload, SessionConfig, Target, TxSession};
use std::path::PathBuf;
use std::sync::Arc;
use std::time::Duration;

fn tmp(name: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("rusty-air-sdr-tx-rt-{}", std::process::id()));
    std::fs::create_dir_all(&d).unwrap();
    d.join(name)
}

const CENTER: f64 = 145.0e6;

/// Send `payload` for at most `secs` into a SigMF file at `rate` with the signal at `offset`; return the path.
fn send_to_file(
    name: &str,
    payload: Box<dyn Payload>,
    rate: f64,
    offset: f64,
    secs: Option<f64>,
    f: FileFormat,
) -> PathBuf {
    let p = tmp(&format!("{name}{}", f.extension()));
    let sink = IqFileSink::create(&p, f, rate, CENTER, name, false).unwrap();
    let mut s = TxSession::start(
        Box::new(sink),
        payload,
        SessionConfig {
            target: Target::IqFile,
            label: name.into(),
            offset_hz: offset,
            time_limit_s: secs,
            ..SessionConfig::default()
        },
    );
    assert!(
        s.wait(Duration::from_secs(120)),
        "{name}: the session did not end"
    );
    let st = s.stats();
    assert!(st.error.is_none() && st.finished, "{name}: {st:?}");
    p
}

/// Read a file back, bring the signal at `offset` to DC at `out_rate`.
fn read_back(p: &PathBuf, offset: f64, out_rate: f64) -> Vec<Complex32> {
    let mut src =
        rusty_air_sdr_source::IqFileSource::open(p, &rusty_air_sdr_source::FileOptions::default()).unwrap();
    assert_eq!(src.center_frequency(), CENTER);
    let rate = src.sample_rate();
    let mut mix = Mixer::new(rate, -offset);
    let mut rs = Resampler::new(rate, out_rate);
    let mut all = Vec::new();
    let mut buf = vec![Complex32::default(); 65_536];
    let mut out = Vec::new();
    loop {
        match src.read(&mut buf) {
            Ok(0) | Err(_) => break,
            Ok(n) => {
                mix.process_in_place(&mut buf[..n]);
                rs.process(&buf[..n], &mut out);
                all.extend_from_slice(&out);
            }
        }
    }
    all
}

fn decode(rx: &mut dyn Receiver, x: &[Complex32]) -> Vec<String> {
    let mut out = RxOutput::default();
    let mut v = Vec::new();
    for c in x.chunks(4096) {
        out.clear();
        rx.process(c, &mut out);
        v.extend(out.decodes.drain(..).map(|d| d.summary));
    }
    let f = rx.flush();
    v.extend(f.decodes.into_iter().map(|d| d.summary));
    v
}

/// The decodes of the generator straight into the receiver (the baseline).
fn direct(id: ModeId, secs: f64) -> Vec<String> {
    let def = registry::get(id).unwrap();
    let mut g = (def.generator.unwrap())();
    let mut x = vec![Complex32::default(); (secs * def.info.sample_rate) as usize];
    g.generate(&mut x);
    let mut rx = (def.receiver)();
    rx.set_tuning(CENTER, 0.0);
    decode(rx.as_mut(), &x)
}

fn round_trip(id: &'static str, secs: f64, rate: f64, offset: f64) {
    let id = ModeId(id);
    let def = registry::get(id).unwrap_or_else(|| panic!("{id}: not in the registry"));
    let base = direct(id, secs);
    assert!(
        !base.is_empty(),
        "{id}: the generator gives no decode in {secs} s"
    );
    let p = send_to_file(
        id.0,
        Box::new(ModePayload::new(def).unwrap()),
        rate,
        offset,
        Some(secs),
        FileFormat::SigmfCf32,
    );
    let x = read_back(&p, offset, def.info.sample_rate);
    let mut rx = (def.receiver)();
    rx.set_tuning(CENTER + offset, 0.0);
    let got = decode(rx.as_mut(), &x);
    // the fades and the filters may cost the first or the last message
    assert!(
        got.len() + 1 >= base.len() && !got.is_empty(),
        "{id}: {} decodes after TX, {} direct\nTX: {got:?}\ndirect: {base:?}",
        got.len(),
        base.len()
    );
    let common = got.iter().filter(|g| base.contains(g)).count();
    assert!(
        common >= 1,
        "{id}: no decode in common\nTX: {got:?}\ndirect: {base:?}"
    );
    let _ = std::fs::remove_file(&p);
}

#[test]
fn pocsag_decodes_after_tx() {
    round_trip("pocsag", 4.0, 480_000.0, 60_000.0);
}

#[test]
fn aprs_decodes_after_tx() {
    round_trip("aprs", 4.0, 240_000.0, -40_000.0);
}

#[test]
fn ais_decodes_after_tx() {
    round_trip("ais", 3.0, 250_000.0, 25_000.0);
}

#[test]
fn acars_decodes_after_tx() {
    round_trip("acars", 3.0, 240_000.0, 20_000.0);
}

#[test]
fn adsb_decodes_after_tx() {
    let info = registry::info(ModeId("adsb")).unwrap();
    round_trip("adsb", 0.5, info.sample_rate, 0.0);
}

#[test]
fn rtty_decodes_after_tx() {
    // one loop of the test text is about 9 s
    round_trip("rtty", 20.0, 48_000.0, 8_000.0);
}

#[test]
fn psk31_decodes_after_tx() {
    // a decode needs a full line of the test band
    round_trip("psk31", 30.0, 48_000.0, 8_000.0);
}

#[test]
fn dtmf_decodes_in_the_tone_decoder() {
    let q = Arc::new(DtmfQueue::new());
    q.set_timing(DtmfTiming::default());
    assert_eq!(q.push("159#"), 4);
    let p = send_to_file(
        "dtmf",
        Box::new(VoicePayload::dtmf_only(Modulation::Nfm, q)),
        240_000.0,
        30_000.0,
        None,
        FileFormat::SigmfCi16,
    );
    let def = registry::get(ModeId("tones")).unwrap();
    let mut x = read_back(&p, 30_000.0, def.info.sample_rate);
    // an unmodulated carrier after the keys: the decoder reports the keys after 2.5 s of quiet
    x.extend(std::iter::repeat_n(
        Complex32::new(0.5, 0.0),
        (3.0 * def.info.sample_rate) as usize,
    ));
    let mut rx = (def.receiver)();
    rx.set_tuning(CENTER + 30_000.0, 0.0);
    let got = decode(rx.as_mut(), &x);
    assert!(got.iter().any(|s| s == "DTMF 159#"), "{got:?}");
}

#[test]
fn voice_from_a_wav_file() {
    // a 1 kHz tone at 8 kHz in a WAV file, sent as NFM into a WAV IQ file
    let tone: Vec<f32> = (0..8000)
        .map(|i| (2.0 * std::f64::consts::PI * 1000.0 * i as f64 / 8000.0).sin() as f32 * 0.5)
        .collect();
    let audio = wav_to_voice_rate(&write_wav_mono16(&tone, 8000)).unwrap();
    let v = VoicePayload::new(
        Modulation::Nfm,
        AudioSource::Samples {
            audio: Arc::new(audio),
            looped: false,
        },
        None,
    );
    let p = send_to_file(
        "voice",
        Box::new(v),
        192_000.0,
        20_000.0,
        None,
        FileFormat::WavIq16,
    );
    let x = read_back(&p, 20_000.0, 48_000.0);
    assert!((x.len() as i64 - 48_000).abs() < 1000, "{}", x.len());
    let f: Vec<f32> = x
        .windows(2)
        .map(|w| {
            ((w[1] * w[0].conj()).arg() as f64 * 48_000.0 / (2.0 * std::f64::consts::PI)) as f32
        })
        .collect();
    let mid = &f[5000..40_000];
    let a1k = rusty_air_sdr_dsp::goertzel::tone_amplitude(mid, 48_000.0, 1000.0);
    let a2k = rusty_air_sdr_dsp::goertzel::tone_amplitude(mid, 48_000.0, 2000.0);
    // 0.5 of full audio at 5 kHz deviation
    assert!((a1k - 2500.0).abs() < 150.0, "{a1k}");
    assert!(a2k < 100.0, "{a2k}");
}

#[test]
fn time_limit_bounds_the_file() {
    let def = registry::get(ModeId("pocsag")).unwrap();
    let p = send_to_file(
        "limit",
        Box::new(ModePayload::new(def).unwrap()),
        100_000.0,
        0.0,
        Some(1.5),
        FileFormat::RawCf32,
    );
    assert_eq!(std::fs::metadata(&p).unwrap().len(), 150_000 * 8);
}
