// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Engine tests with a fake source (a tone at a known offset) and a fake receiver.

use crate::worker::Factories;
use crate::{Command, DECODE_QUEUE, Engine, EngineConfig};
use onair_core::{
    AudioBlock, Complex32, Decode, Error, Hz, ModeId, Receiver, Result, RxOutput, RxStatus, Source,
    SourceKind,
};
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::{Duration, Instant};

#[derive(Clone)]
struct FakeCfg {
    rate: f64,
    tone: Hz,
    realtime: bool,
    /// Samples before EndOfStream (None = endless).
    len: Option<u64>,
    fail_read: bool,
}

struct FakeSource {
    c: FakeCfg,
    n: u64,
    center: Hz,
}

impl Source for FakeSource {
    fn sample_rate(&self) -> f64 {
        self.c.rate
    }
    fn center_frequency(&self) -> Hz {
        self.center
    }
    fn set_center_frequency(&mut self, f: Hz) -> Result<Hz> {
        self.center = f;
        Ok(f)
    }
    fn set_gain(&mut self, _db: Option<f32>) -> Result<()> {
        Ok(())
    }
    fn read(&mut self, out: &mut [Complex32]) -> Result<usize> {
        if self.c.fail_read {
            return Err(Error::Device("cable pulled".into()));
        }
        let mut k = out.len();
        if let Some(len) = self.c.len {
            if self.n >= len {
                return Err(Error::EndOfStream);
            }
            k = k.min((len - self.n) as usize);
        }
        for o in &mut out[..k] {
            let p = std::f64::consts::TAU * self.c.tone * self.n as f64 / self.c.rate;
            *o = Complex32::new(p.cos() as f32, p.sin() as f32);
            self.n += 1;
        }
        if self.c.realtime {
            std::thread::sleep(Duration::from_secs_f64(k as f64 / self.c.rate));
        }
        Ok(k)
    }
    fn is_realtime(&self) -> bool {
        self.c.realtime
    }
    fn describe(&self) -> String {
        "fake".into()
    }
}

/// Measures the frequency of its input (mean phase step) and sends `per_block`
/// decodes per block with it. Panics on request.
struct FakeRx {
    mode: ModeId,
    per_block: usize,
    freq: f32,
    count: u64,
    panic_now: bool,
}

impl Receiver for FakeRx {
    fn mode(&self) -> ModeId {
        self.mode
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if self.panic_now {
            panic!("fake receiver bug");
        }
        if iq.len() < 64 {
            return;
        }
        let mut acc = Complex32::default();
        for w in iq[32..].windows(2) {
            acc += w[1] * w[0].conj();
        }
        self.freq = acc.arg() / std::f32::consts::TAU * self.mode.sample_rate() as f32;
        for _ in 0..self.per_block {
            self.count += 1;
            out.decodes
                .push(Decode::new(self.mode, format!("n={}", self.count)).field("freq", self.freq));
        }
        if self.mode.has_audio() {
            out.audio = Some(AudioBlock {
                rate: 48_000,
                channels: 1,
                samples: vec![0.0; iq.len()],
            });
        }
    }
    fn status(&self) -> RxStatus {
        RxStatus {
            locked: true,
            text: format!("{:.0}", self.freq),
            decodes: self.count,
            ..RxStatus::default()
        }
    }
    fn reset(&mut self) {}
}

struct Counts {
    opens: AtomicUsize,
}

fn factories(
    src: FakeCfg,
    per_block: usize,
    panic_mode: Option<ModeId>,
) -> (Factories, Arc<Counts>) {
    let counts = Arc::new(Counts {
        opens: AtomicUsize::new(0),
    });
    let c2 = counts.clone();
    let f = Factories {
        open_source: Box::new(move |_k: &SourceKind| {
            c2.opens.fetch_add(1, Ordering::SeqCst);
            Ok(Box::new(FakeSource {
                c: src.clone(),
                n: 0,
                center: 100e6,
            }) as Box<dyn Source>)
        }),
        make_receiver: Box::new(move |mode| {
            Box::new(FakeRx {
                mode,
                per_block,
                freq: 0.0,
                count: 0,
                panic_now: panic_mode == Some(mode),
            }) as Box<dyn Receiver>
        }),
    };
    (f, counts)
}

fn cfg(mode: ModeId, offset: Hz, unpaced: bool) -> EngineConfig {
    EngineConfig {
        source: SourceKind::TestSignal(mode),
        mode,
        offset,
        fft_size: 1024,
        spectrum_fps: 25.0,
        audio: false,
        unpaced,
    }
}

fn wait_for(
    e: &Engine,
    secs: f64,
    mut f: impl FnMut(&crate::Snapshot) -> bool,
) -> Arc<crate::Snapshot> {
    let t0 = Instant::now();
    loop {
        let s = e.snapshot();
        if f(&s) {
            return s;
        }
        assert!(
            t0.elapsed().as_secs_f64() < secs,
            "timed out; last snapshot: {s:?}"
        );
        std::thread::sleep(Duration::from_millis(5));
    }
}

const RATE: f64 = 192_000.0;

fn tone_src(tone: Hz) -> FakeCfg {
    FakeCfg {
        rate: RATE,
        tone,
        realtime: false,
        len: None,
        fail_read: false,
    }
}

#[test]
fn spectrum_peak_at_the_right_bin() {
    // tone at +rate/8 -> bin 512 + 128 of 1024
    let (f, _) = factories(tone_src(RATE / 8.0), 0, None);
    let e = Engine::spawn_with(cfg(ModeId::Ais, 0.0, true), true, f);
    let s = wait_for(&e, 5.0, |s| s.spectrum_seq >= 2 && s.spectrum.len() == 1024);
    let peak = s
        .spectrum
        .iter()
        .enumerate()
        .max_by(|a, b| a.1.total_cmp(b.1))
        .map(|p| p.0);
    assert_eq!(peak, Some(640));
    assert!(s.spectrum[640] > -1.0, "{}", s.spectrum[640]);
    assert_eq!(s.sample_rate, RATE);
    assert!(s.running);
}

#[test]
fn decodes_flow_and_mixer_moves_channel_to_baseband() {
    // tone at +25 kHz, offset +25 kHz: the receiver sees about 0 Hz
    let (f, _) = factories(tone_src(25_000.0), 1, None);
    let e = Engine::spawn_with(cfg(ModeId::Ais, 25_000.0, true), true, f);
    let t0 = Instant::now();
    let mut got = Vec::new();
    while got.len() < 20 && t0.elapsed() < Duration::from_secs(5) {
        got.extend(e.take_decodes(100));
        std::thread::sleep(Duration::from_millis(2));
    }
    assert!(got.len() >= 20);
    let freq: f32 = got[5].fields[0].1.parse().unwrap();
    assert!(freq.abs() < 50.0, "receiver saw {freq} Hz");
    let s = wait_for(&e, 5.0, |s| s.status.decodes > 0);
    assert!(s.status.locked);
}

#[test]
fn commands_work() {
    let (f, _) = factories(tone_src(10_000.0), 1, None);
    let e = Engine::spawn_with(cfg(ModeId::Ais, 0.0, false), false, f);
    assert!(e.is_idle());
    std::thread::sleep(Duration::from_millis(50));
    assert!(!e.snapshot().running);
    assert!(e.send(Command::Start));
    wait_for(&e, 5.0, |s| {
        s.running && s.spectrum_seq > 0 && s.status.text == "10000"
    });
    // the offset moves the tone the receiver sees
    assert!(e.send(Command::SetOffset(4_000.0)));
    wait_for(&e, 5.0, |s| s.offset == 4_000.0 && s.status.text == "6000");
    // the mode change rebuilds the pipeline; the thread lives on
    assert!(e.send(Command::SetMode(ModeId::Nfm)));
    let s = wait_for(&e, 5.0, |s| {
        s.mode == Some(ModeId::Nfm) && s.status.decodes > 0
    });
    assert_eq!(s.status.text, "6000");
    assert!(e.send(Command::SetFftSize(4096)));
    wait_for(&e, 5.0, |s| s.spectrum.len() == 4096);
    assert!(e.send(Command::SetCenter(123e6)));
    wait_for(&e, 5.0, |s| s.center == 123e6);
    assert!(
        e.send(Command::SetVolume(0.3))
            && e.send(Command::SetMute(true))
            && e.send(Command::SetGain(Some(20.0)))
    );
    assert!(e.send(Command::SetSource(SourceKind::TestSignal(ModeId::Nfm))));
    wait_for(&e, 5.0, |s| s.running && s.source == "fake");
    assert!(e.send(Command::Stop));
    wait_for(&e, 5.0, |s| !s.running);
    assert!(e.is_idle());
    assert!(e.send(Command::Start));
    wait_for(&e, 5.0, |s| s.running);
}

#[test]
fn paced_source_runs_at_real_time() {
    let (f, _) = factories(tone_src(0.0), 0, None);
    let e = Engine::spawn_with(cfg(ModeId::Ais, 0.0, false), true, f);
    std::thread::sleep(Duration::from_millis(500));
    let s = e.stream_seconds();
    assert!((0.3..0.7).contains(&s), "{s} s of signal in 0.5 s");
}

#[test]
fn file_end_sets_finished_and_join_returns() {
    let mut src = tone_src(1000.0);
    src.len = Some(RATE as u64); // one second
    let (f, _) = factories(src, 1, None);
    let e = Engine::spawn_with(cfg(ModeId::Ais, 0.0, true), true, f);
    let s = wait_for(&e, 10.0, |s| s.finished);
    assert!(!s.running);
    assert!(s.error.is_none(), "{:?}", s.error);
    assert!((e.stream_seconds() - 1.0).abs() < 1e-6);
    assert!(e.is_idle());
    let t0 = Instant::now();
    e.join();
    assert!(t0.elapsed() < Duration::from_secs(2));
}

#[test]
fn slow_consumer_drops_not_blocks() {
    let (f, _) = factories(tone_src(1000.0), 500, None);
    let e = Engine::spawn_with(cfg(ModeId::Ais, 0.0, true), true, f);
    let s = wait_for(&e, 20.0, |s| s.dropped > 1000);
    let seq = s.spectrum_seq;
    wait_for(&e, 5.0, |s| s.spectrum_seq > seq + 5); // still running
    // (the engine keeps producing while we take, so take at most one queue)
    let d = e.take_decodes(DECODE_QUEUE);
    assert!(d.len() > DECODE_QUEUE / 2, "{}", d.len());
    // the newest ones are kept: numbers go up
    let n = |d: &Decode| d.summary[2..].parse::<u64>().unwrap();
    assert!(n(&d[d.len() - 1]) > n(&d[0]));
    assert!(n(&d[0]) > 1000);
}

#[test]
fn source_error_triggers_retry_with_backoff() {
    let mut src = tone_src(1000.0);
    src.realtime = true;
    src.fail_read = true;
    let (f, counts) = factories(src, 1, None);
    let mut c = cfg(ModeId::Ais, 0.0, true);
    c.source = SourceKind::RtlTcp {
        host: "127.0.0.1".into(),
        port: 1234,
    };
    let e = Engine::spawn_with(c, true, f);
    let s = wait_for(&e, 2.0, |s| s.error.is_some());
    assert!(s.error.as_deref().unwrap_or("").contains("cable pulled"));
    assert!(s.running);
    assert!(!e.is_idle());
    assert_eq!(counts.opens.load(Ordering::SeqCst), 1);
    std::thread::sleep(Duration::from_millis(1300)); // first retry after 1 s
    assert_eq!(counts.opens.load(Ordering::SeqCst), 2);
    std::thread::sleep(Duration::from_millis(1000)); // second after 2 more s: not yet
    assert_eq!(counts.opens.load(Ordering::SeqCst), 2);
    std::thread::sleep(Duration::from_millis(1200));
    assert_eq!(counts.opens.load(Ordering::SeqCst), 3);
    // Stop ends the retries
    assert!(e.send(Command::Stop));
    wait_for(&e, 2.0, |s| !s.running);
    assert!(e.is_idle());
}

#[test]
fn file_open_failure_is_reported_and_idle() {
    let f = Factories {
        open_source: Box::new(|_k: &SourceKind| Err(Error::Format("no such file".into()))),
        make_receiver: Box::new(crate::deps::make_receiver),
    };
    let mut c = cfg(ModeId::Ais, 0.0, true);
    c.source = SourceKind::File {
        path: "/nope.cu8".into(),
        rate: Some(1e6),
        center: None,
        looped: false,
    };
    let e = Engine::spawn_with(c, true, f);
    let s = wait_for(&e, 2.0, |s| s.error.is_some() && !s.running);
    assert!(s.error.as_deref().unwrap_or("").contains("no such file"));
    e.join();
}

#[test]
fn receiver_panic_is_an_error_not_a_crash() {
    let (f, _) = factories(tone_src(1000.0), 1, Some(ModeId::Ais));
    let e = Engine::spawn_with(cfg(ModeId::Ais, 0.0, true), true, f);
    let s = wait_for(&e, 5.0, |s| s.error.is_some());
    assert!(
        s.error
            .as_deref()
            .unwrap_or("")
            .contains("fake receiver bug"),
        "{:?}",
        s.error
    );
    // the thread lives: a mode change gives a working receiver
    assert!(e.send(Command::SetMode(ModeId::Pocsag)));
    wait_for(&e, 5.0, |s| {
        s.mode == Some(ModeId::Pocsag) && s.error.is_none() && s.status.decodes > 0
    });
}

#[test]
fn audio_failure_is_soft() {
    // With a sound device this plays silence; without one (CI), the error goes
    // into the snapshot and the engine keeps decoding.
    let (f, _) = factories(tone_src(1000.0), 1, None);
    let mut c = cfg(ModeId::Nfm, 0.0, false);
    c.audio = true;
    let e = Engine::spawn_with(c, true, f);
    wait_for(&e, 10.0, |s| s.status.decodes > 5);
    assert!(e.send(Command::SetVolume(0.5)));
    let s = e.snapshot();
    assert!(s.running);
    if let Some(err) = &s.error {
        assert!(err.starts_with("audio"), "{err}");
    }
}

#[test]
fn default_factories_run_the_test_signal() {
    let e = Engine::spawn(cfg(ModeId::Ais, 0.0, true), true);
    let s = wait_for(&e, 5.0, |s| s.spectrum_seq > 2);
    assert_eq!(s.sample_rate, ModeId::Ais.sample_rate());
    assert!(s.error.is_none(), "{:?}", s.error);
}

#[test]
fn drop_stops_the_thread() {
    let (f, _) = factories(tone_src(1000.0), 1, None);
    let e = Engine::spawn_with(cfg(ModeId::Ais, 0.0, false), true, f);
    std::thread::sleep(Duration::from_millis(50));
    let t0 = Instant::now();
    drop(e);
    assert!(t0.elapsed() < Duration::from_secs(1));
}
