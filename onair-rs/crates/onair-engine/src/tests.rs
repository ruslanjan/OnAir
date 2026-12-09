// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Engine tests with a fake source (a tone at a known offset) and a fake receiver.

use crate::worker::Factories;
use crate::{Command, DECODE_QUEUE, Engine, EngineConfig};
use onair_core::{
    AudioBlock, Complex32, Decode, Error, Generator, Hz, ModeId, Receiver, Result, RxOutput,
    RxStatus, Source, SourceKind,
};
use onair_modes::registry;
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};

fn info(id: ModeId) -> &'static onair_core::ModeInfo {
    registry::info(id).expect("registered mode")
}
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
        self.freq = acc.arg() / std::f32::consts::TAU * info(self.mode).sample_rate as f32;
        for _ in 0..self.per_block {
            self.count += 1;
            out.decodes
                .push(Decode::new(self.mode, format!("n={}", self.count)).field("freq", self.freq));
        }
        if info(self.mode).audio {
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
    fn flush(&mut self) -> RxOutput {
        let mut o = RxOutput::default();
        o.decodes.push(Decode::new(self.mode, "flushed"));
        o
    }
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
        open_source: Box::new(move |_k: &SourceKind, _m: ModeId| {
            c2.opens.fetch_add(1, Ordering::SeqCst);
            Ok(Box::new(FakeSource {
                c: src.clone(),
                n: 0,
                center: 100e6,
            }) as Box<dyn Source>)
        }),
        make_receiver: Box::new(move |mode| {
            registry::info(mode)?;
            Some(Box::new(FakeRx {
                mode,
                per_block,
                freq: 0.0,
                count: 0,
                panic_now: panic_mode == Some(mode),
            }) as Box<dyn Receiver>)
        }),
        rate_follows_mode: |_| false,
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
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, true), true, f);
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
    let e = Engine::spawn_with(cfg(ModeId("ais"), 25_000.0, true), true, f);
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
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, false), false, f);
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
    assert!(e.send(Command::SetMode(ModeId("nfm"))));
    let s = wait_for(&e, 5.0, |s| {
        s.mode == Some(ModeId("nfm")) && s.status.decodes > 0
    });
    assert_eq!(s.status.text, "6000");
    assert!(e.send(Command::SetFftSize(4096)));
    wait_for(&e, 5.0, |s| s.spectrum.len() == 4096);
    assert!(e.send(Command::SetCenter(123e6)));
    wait_for(&e, 5.0, |s| s.center == 123e6);
    // the radio's controls: the fake source has none, so the engine says so
    let s = wait_for(&e, 5.0, |s| s.adc_peak_db.is_some());
    assert_eq!(s.controls, Some(onair_core::SourceControls::default()));
    assert!(s.dc_removal);
    assert!(e.send(Command::SetDcRemoval(false)));
    wait_for(&e, 5.0, |s| !s.dc_removal && s.adc_peak_db.is_some());
    assert!(e.send(Command::SetBiasTee(true)));
    wait_for(&e, 5.0, |s| {
        s.error
            .as_deref()
            .is_some_and(|t| t.starts_with("antenna power"))
    });
    assert!(e.send(Command::SetDcRemoval(true)));
    assert!(
        e.send(Command::SetVolume(0.3))
            && e.send(Command::SetMute(true))
            && e.send(Command::SetGain(Some(20.0)))
    );
    assert!(e.send(Command::SetSource(SourceKind::TestSignal(ModeId("nfm")))));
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
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, false), true, f);
    std::thread::sleep(Duration::from_millis(500));
    let s = e.stream_seconds();
    assert!((0.3..0.7).contains(&s), "{s} s of signal in 0.5 s");
}

#[test]
fn file_end_sets_finished_and_join_returns() {
    let mut src = tone_src(1000.0);
    src.len = Some(RATE as u64); // one second
    let (f, _) = factories(src, 1, None);
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, true), true, f);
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
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, true), true, f);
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
    let mut c = cfg(ModeId("ais"), 0.0, true);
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
        open_source: Box::new(|_k: &SourceKind, _m: ModeId| {
            Err(Error::Format("no such file".into()))
        }),
        make_receiver: Box::new(|_m| panic!("not called: the source does not open")),
        rate_follows_mode: |_| false,
    };
    let mut c = cfg(ModeId("ais"), 0.0, true);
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
    let (f, _) = factories(tone_src(1000.0), 1, Some(ModeId("ais")));
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, true), true, f);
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
    assert!(e.send(Command::SetMode(ModeId("pocsag"))));
    wait_for(&e, 5.0, |s| {
        s.mode == Some(ModeId("pocsag")) && s.error.is_none() && s.status.decodes > 0
    });
}

#[test]
fn audio_failure_is_soft() {
    // With a sound device this plays silence; without one (CI), the error goes
    // into the snapshot and the engine keeps decoding.
    let (f, _) = factories(tone_src(1000.0), 1, None);
    let mut c = cfg(ModeId("nfm"), 0.0, false);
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

/// A carrier at a quarter of the mode rate, for the real test-signal source.
struct FakeGen {
    mode: ModeId,
    n: u64,
}

impl Generator for FakeGen {
    fn mode(&self) -> ModeId {
        self.mode
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out {
            let p = std::f64::consts::TAU * 0.25 * self.n as f64;
            *o = Complex32::new(0.5 * p.cos() as f32, 0.5 * p.sin() as f32);
            self.n += 1;
        }
    }
}

fn fake_gen(mode: ModeId) -> Result<(Box<dyn Generator>, onair_core::ModeInfo)> {
    Ok((Box::new(FakeGen { mode, n: 0 }), *info(mode)))
}

#[test]
fn real_test_signal_source_with_fake_modes() {
    let (mut f, _) = factories(tone_src(0.0), 1, None);
    f.open_source = Box::new(|k: &SourceKind, _m: ModeId| onair_source::open(k, &fake_gen));
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, true), true, f);
    let rate = info(ModeId("ais")).sample_rate;
    let s = wait_for(&e, 5.0, |s| s.spectrum_seq > 2 && s.status.decodes > 0);
    assert_eq!(s.sample_rate, rate);
    assert!(s.error.is_none(), "{:?}", s.error);
    // the carrier at rate/4 is at bin 512 + 256 of 1024
    let peak = s
        .spectrum
        .iter()
        .enumerate()
        .max_by(|a, b| a.1.total_cmp(b.1))
        .map(|p| p.0);
    assert_eq!(peak, Some(768));
}

#[test]
fn real_file_source_with_fake_receiver() {
    let dir = std::env::temp_dir().join(format!("onair-engine-file-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let p = dir.join("x.cf32");
    // 0.25 s at 192 kS/s: a tone at +20 kHz
    let n = (RATE / 4.0) as usize;
    let mut b = Vec::with_capacity(8 * n);
    for i in 0..n {
        let ph = std::f64::consts::TAU * 20_000.0 * i as f64 / RATE;
        b.extend_from_slice(&(ph.cos() as f32).to_le_bytes());
        b.extend_from_slice(&(ph.sin() as f32).to_le_bytes());
    }
    std::fs::write(&p, &b).unwrap();
    let (mut f, _) = factories(tone_src(0.0), 1, None);
    f.open_source = Box::new(crate::deps::open_source);
    let mut c = cfg(ModeId("ais"), 20_000.0, true);
    c.source = SourceKind::File {
        path: p.to_string_lossy().into_owned(),
        rate: Some(RATE),
        center: Some(162e6),
        looped: false,
    };
    let e = Engine::spawn_with(c, true, f);
    let s = wait_for(&e, 10.0, |s| s.finished);
    assert!(s.error.is_none(), "{:?}", s.error);
    assert_eq!(s.center, 162e6);
    assert!((e.stream_seconds() - 0.25).abs() < 1e-6);
    let ds = e.take_decodes(1000);
    let freq: f32 = ds[ds.len() / 2].fields[0].1.parse().unwrap();
    assert!(freq.abs() < 50.0, "receiver saw {freq} Hz");
    std::fs::remove_dir_all(&dir).ok();
}

#[test]
fn receiver_constructor_panic_is_reported() {
    let (mut f, _) = factories(tone_src(1000.0), 1, None);
    f.make_receiver = Box::new(|m| {
        if m == ModeId("ais") {
            todo!()
        }
        Some(Box::new(FakeRx {
            mode: m,
            per_block: 1,
            freq: 0.0,
            count: 0,
            panic_now: false,
        }) as Box<dyn Receiver>)
    });
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, true), true, f);
    let s = wait_for(&e, 5.0, |s| s.error.is_some() && s.spectrum_seq > 2);
    assert_eq!(s.error.as_deref(), Some("AIS: mode not available yet"));
    assert!(s.running, "the spectrum keeps running");
    // another mode works
    assert!(e.send(Command::SetMode(ModeId("nfm"))));
    wait_for(&e, 5.0, |s| s.error.is_none() && s.status.decodes > 0);
}

#[test]
fn generator_constructor_panic_is_reported() {
    let (mut f, _) = factories(tone_src(1000.0), 1, None);
    f.open_source = Box::new(|k: &SourceKind, _m: ModeId| {
        onair_source::open(k, &|_m: ModeId| -> Result<(
            Box<dyn Generator>,
            onair_core::ModeInfo,
        )> { todo!() })
    });
    let e = Engine::spawn_with(cfg(ModeId("adsb"), 0.0, true), true, f);
    let s = wait_for(&e, 5.0, |s| s.error.is_some() && !s.running);
    assert_eq!(
        s.error.as_deref(),
        Some("source: ADS-B: mode not available yet"),
        "{s:?}"
    );
    e.join();
}

#[test]
fn radio_rate_follows_the_mode() {
    let modes = Arc::new(std::sync::Mutex::new(Vec::new()));
    let m2 = modes.clone();
    let (mut f, _) = factories(tone_src(0.0), 1, None);
    f.open_source = Box::new(move |_k: &SourceKind, m: ModeId| {
        m2.lock().unwrap().push(m);
        let mut c = tone_src(0.0);
        c.rate = info(m).source_rate;
        Ok(Box::new(FakeSource {
            c,
            n: 0,
            center: 100e6,
        }) as Box<dyn Source>)
    });
    f.rate_follows_mode = crate::deps::rate_follows_mode;
    let mut c = cfg(ModeId("ais"), 0.0, false);
    c.source = SourceKind::RtlTcp {
        host: "127.0.0.1".into(),
        port: 1234,
    };
    let e = Engine::spawn_with(c, true, f);
    wait_for(&e, 5.0, |s| s.sample_rate == 2.4e6);
    // same source rate: no reopen
    assert!(e.send(Command::SetMode(ModeId("nfm"))));
    wait_for(&e, 5.0, |s| {
        s.mode == Some(ModeId("nfm")) && s.status.decodes > 0
    });
    assert_eq!(*modes.lock().unwrap(), [ModeId("ais")]);
    // ADS-B wants 2 MS/s: the radio is reopened at that rate
    assert!(e.send(Command::SetMode(ModeId("adsb"))));
    wait_for(&e, 5.0, |s| s.sample_rate == 2e6 && s.running);
    assert_eq!(*modes.lock().unwrap(), [ModeId("ais"), ModeId("adsb")]);
}

/// Release-mode CPU check: `cargo test --release -p onair-engine cpu_load -- --ignored --nocapture`.
/// A 2.4 MS/s source and an idle receiver, unpaced: signal seconds per wall second.
#[test]
#[ignore]
fn cpu_load_at_2_4_msps() {
    for mode in [ModeId("nfm"), ModeId("fm"), ModeId("adsb")] {
        let mut src = tone_src(30_000.0);
        src.rate = 2.4e6;
        let (f, _) = factories(src, 0, None);
        let e = Engine::spawn_with(cfg(mode, 100_000.0, true), true, f);
        let t0 = Instant::now();
        std::thread::sleep(Duration::from_secs(3));
        let (sig, wall) = (e.stream_seconds(), t0.elapsed().as_secs_f64());
        println!(
            "{}: {sig:.1} s of 2.4 MS/s signal in {wall:.1} s: {:.1}x real time, {:.0} % of a core",
            mode,
            sig / wall,
            100.0 * wall / sig
        );
    }
}

#[test]
fn drop_stops_the_thread() {
    let (f, _) = factories(tone_src(1000.0), 1, None);
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, false), true, f);
    std::thread::sleep(Duration::from_millis(50));
    let t0 = Instant::now();
    drop(e);
    assert!(t0.elapsed() < Duration::from_secs(1));
}

#[test]
fn unknown_mode_is_an_error_not_a_panic() {
    let (f, _) = factories(tone_src(1000.0), 1, None);
    let mut c = cfg(ModeId("no-such-mode"), 0.0, true);
    c.source = SourceKind::TestSignal(ModeId("ais"));
    let e = Engine::spawn_with(c, true, f);
    let s = wait_for(&e, 5.0, |s| s.error.is_some() && s.spectrum_seq > 2);
    assert!(
        s.error.as_deref().unwrap().contains("unknown mode"),
        "{s:?}"
    );
    assert!(s.running, "the spectrum keeps running");
    // a known mode works again
    assert!(e.send(Command::SetMode(ModeId("nfm"))));
    wait_for(&e, 5.0, |s| s.error.is_none() && s.status.decodes > 0);
    assert!(e.send(Command::SetMode(ModeId::intern("still-unknown"))));
    wait_for(&e, 5.0, |s| {
        s.error
            .as_deref()
            .is_some_and(|e| e.contains("still-unknown"))
    });
}

/// A receiver with one setting that sends images, tables and text.
struct OutRx {
    level: i64,
    n: u64,
    tune: (Hz, Hz),
}

impl Receiver for OutRx {
    fn mode(&self) -> ModeId {
        ModeId("ais")
    }
    fn process(&mut self, _iq: &[Complex32], out: &mut RxOutput) {
        self.n += 1;
        out.text.push(onair_core::TextOut {
            channel: "rx".into(),
            text: format!("{} ", self.n),
        });
        out.images.push(onair_core::ImageOut {
            key: format!("img{}", self.n % 2),
            title: "picture".into(),
            width: 2,
            height: 2,
            rgba: vec![self.level as u8; 16],
            partial: false,
        });
        // a broken image is dropped
        out.images.push(onair_core::ImageOut {
            key: "bad".into(),
            width: 100,
            height: 100,
            ..Default::default()
        });
        out.tables.push(onair_core::TableOut {
            key: "t".into(),
            title: "table".into(),
            columns: vec!["n".into(), "level".into(), "center".into()],
            rows: vec![vec![
                self.n.to_string(),
                self.level.to_string(),
                format!("{}", self.tune.0 + self.tune.1),
            ]],
        });
    }
    fn status(&self) -> RxStatus {
        RxStatus::default()
    }
    fn reset(&mut self) {}
    fn params(&self) -> Vec<onair_core::Param> {
        vec![onair_core::Param::int("level", "Level", self.level, 0, 9)]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "level" => {
                onair_core::ParamKind::Int { min: 0, max: 9 }.check(value)?;
                self.level = value.parse().map_err(|_| Error::Format(value.into()))?;
                Ok(())
            }
            _ => Err(Error::Unsupported(key.into())),
        }
    }
    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        self.tune = (center, offset);
    }
}

#[test]
fn params_images_tables_and_text() {
    let (mut f, _) = factories(tone_src(1000.0), 1, None);
    f.make_receiver = Box::new(|_m| {
        Some(Box::new(OutRx {
            level: 1,
            n: 0,
            tune: (0.0, 0.0),
        }) as Box<dyn Receiver>)
    });
    let e = Engine::spawn_with(cfg(ModeId("ais"), 25_000.0, false), true, f);
    let s = wait_for(&e, 5.0, |s| s.images.len() == 2 && !s.tables.is_empty());
    assert_eq!(s.params.len(), 1);
    assert_eq!(s.params[0].value, "1");
    assert!(s.images.iter().all(|i| i.is_valid() && i.key != "bad"));
    assert!(s.dropped > 0, "the bad image is counted");
    // the receiver knows the absolute channel frequency: 100 MHz + 25 kHz
    assert_eq!(s.tables[0].rows[0][2], "100025000");

    assert!(e.send(Command::SetParam {
        key: "level".into(),
        value: "7".into()
    }));
    let s = wait_for(&e, 5.0, |s| {
        s.params.first().is_some_and(|p| p.value == "7") && s.tables[0].rows[0][1] == "7"
    });
    assert!(s.error.is_none());
    assert!(e.send(Command::SetParam {
        key: "level".into(),
        value: "70".into()
    }));
    let s = wait_for(&e, 5.0, |s| s.error.is_some());
    assert!(s.error.as_deref().unwrap().starts_with("setting level"));
    assert_eq!(s.params[0].value, "7");
    let t = e.take_text(1000);
    assert!(!t.is_empty() && t.iter().all(|t| t.channel == "rx"));

    // a new mode forgets the settings of the old one
    assert!(e.send(Command::SetMode(ModeId("nfm"))));
    wait_for(&e, 5.0, |s| {
        s.mode == Some(ModeId("nfm")) && s.params.first().is_some_and(|p| p.value == "1")
    });
}

// ---------------------------------------------------------------- taps, flush, retune, station

use crate::tap::{Tap, TapCtx, TapEvent, TapMask};
use onair_core::{RetuneRequest, Station};
use std::sync::Mutex;

/// Counts the events it sees, by name; panics on request; may ask for a command.
struct CountTap {
    seen: Arc<Mutex<Vec<String>>>,
    mask: TapMask,
    panic_on_decode: bool,
    command: Option<Command>,
}

impl Tap for CountTap {
    fn name(&self) -> &str {
        "count"
    }
    fn wants(&self) -> TapMask {
        self.mask
    }
    fn event(&mut self, ev: &TapEvent<'_>, ctx: &mut TapCtx) {
        let name = match ev {
            TapEvent::Iq { samples, tuning } => {
                assert_eq!(tuning.source_rate, RATE);
                assert!(!samples.is_empty());
                "iq".to_owned()
            }
            TapEvent::ChannelIq { .. } => "channel".into(),
            TapEvent::Spectrum { .. } => "spectrum".into(),
            TapEvent::Decode(d) => {
                if self.panic_on_decode {
                    panic!("tap bug");
                }
                format!("decode {}", d.summary)
            }
            TapEvent::Status(_) => "status".into(),
            TapEvent::Tuned(t) => format!("tuned {}", t.offset),
            TapEvent::Started => "started".into(),
            TapEvent::Stopped => "stopped".into(),
            TapEvent::EndOfInput => "end".into(),
            other => format!("{:?}", other.mask()),
        };
        if let Some(c) = self.command.take() {
            assert!(ctx.send(c));
        }
        self.seen.lock().unwrap().push(name);
    }
}

fn count_tap(mask: TapMask) -> (Box<CountTap>, Arc<Mutex<Vec<String>>>) {
    let seen = Arc::new(Mutex::new(Vec::new()));
    let t = CountTap {
        seen: seen.clone(),
        mask,
        panic_on_decode: false,
        command: None,
    };
    (Box::new(t), seen)
}

fn has(seen: &Mutex<Vec<String>>, what: &str) -> bool {
    seen.lock().unwrap().iter().any(|s| s.starts_with(what))
}

#[test]
fn taps_see_events_and_can_be_removed() {
    let (f, _) = factories(tone_src(1000.0), 1, None);
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, false), true, f);
    let (tap, seen) = count_tap(TapMask::ALL);
    let id = e.add_tap(tap).unwrap();
    let (only_state, state_seen) = count_tap(TapMask::STATE);
    e.add_tap(only_state).unwrap();
    wait_for(&e, 5.0, |s| s.taps.len() == 2);
    let t0 = Instant::now();
    while ![
        "iq", "channel", "spectrum", "decode", "status", "tuned", "started",
    ]
    .iter()
    .all(|w| has(&seen, w))
    {
        assert!(
            t0.elapsed() < Duration::from_secs(5),
            "{:?}",
            seen.lock().unwrap()
        );
        std::thread::sleep(Duration::from_millis(5));
    }
    // the UI still gets the decodes
    assert!(!e.take_decodes(10).is_empty());
    assert!(e.send(Command::SetOffset(2000.0)));
    wait_for(&e, 5.0, |_| has(&state_seen, "tuned 2000"));
    assert!(!has(&state_seen, "iq") && !has(&state_seen, "decode"));
    assert!(e.remove_tap(id));
    wait_for(&e, 5.0, |s| s.taps.len() == 1);
    assert!(e.send(Command::Stop));
    wait_for(&e, 5.0, |_| has(&state_seen, "stopped"));
}

#[test]
fn a_tap_that_panics_is_removed() {
    let (f, _) = factories(tone_src(1000.0), 1, None);
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, true), true, f);
    let (mut tap, _) = count_tap(TapMask::DECODES);
    tap.panic_on_decode = true;
    e.add_tap(tap).unwrap();
    let s = wait_for(&e, 5.0, |s| {
        s.error
            .as_deref()
            .is_some_and(|m| m.contains("tap count failed"))
    });
    assert!(s.taps.is_empty());
    let seq = s.spectrum_seq;
    wait_for(&e, 5.0, |s| s.spectrum_seq > seq + 3); // still running
}

#[test]
fn a_tap_can_retune_and_the_ui_sees_it() {
    let (f, _) = factories(tone_src(1000.0), 0, None);
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, false), true, f);
    let (mut tap, _) = count_tap(TapMask::STATUS);
    tap.command = Some(Command::SetOffset(-5000.0));
    e.add_tap(tap).unwrap();
    let s = wait_for(&e, 5.0, |s| s.offset == -5000.0);
    assert!(s.tune_seq >= 1);
}

#[test]
fn flush_at_end_of_file_and_end_event() {
    let mut src = tone_src(1000.0);
    src.len = Some(RATE as u64 / 4);
    let (f, _) = factories(src, 0, None);
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, true), false, f);
    let (tap, seen) = count_tap(TapMask::DECODES | TapMask::STATE);
    e.add_tap(tap).unwrap();
    assert!(e.send(Command::Start));
    wait_for(&e, 10.0, |s| s.finished);
    let d = e.take_decodes(10);
    assert_eq!(d.len(), 1);
    assert_eq!(d[0].summary, "flushed");
    wait_for(&e, 5.0, |_| has(&seen, "end"));
    let seen = seen.lock().unwrap().clone();
    let flushed = seen.iter().position(|s| s == "decode flushed").unwrap();
    let end = seen.iter().position(|s| s == "end").unwrap();
    assert!(flushed < end, "{seen:?}");
}

#[test]
fn injected_decodes_reach_the_ui_and_the_taps() {
    let (f, _) = factories(tone_src(1000.0), 0, None);
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, false), false, f);
    let (tap, seen) = count_tap(TapMask::DECODES);
    e.add_tap(tap).unwrap();
    let inj = e.decode_injector();
    // also while stopped
    assert!(inj.send(Decode::new(ModeId("ais"), "from far")));
    let t0 = Instant::now();
    let mut got = Vec::new();
    while got.is_empty() {
        assert!(t0.elapsed() < Duration::from_secs(5));
        got = e.take_decodes(10);
        std::thread::sleep(Duration::from_millis(5));
    }
    assert_eq!(got[0].summary, "from far");
    assert!(has(&seen, "decode from far"));
}

/// Asks for a retune, and shows the station and the tuning in its status.
struct RetuneRx {
    asks: Vec<RetuneRequest>,
    tuned: (Hz, Hz),
    station: String,
}

impl Receiver for RetuneRx {
    fn mode(&self) -> ModeId {
        ModeId("ais")
    }
    fn process(&mut self, _iq: &[Complex32], out: &mut RxOutput) {
        if !self.asks.is_empty() {
            out.retune = Some(self.asks.remove(0));
        }
    }
    fn status(&self) -> RxStatus {
        RxStatus {
            text: format!("{} {} {}", self.tuned.0, self.tuned.1, self.station),
            ..RxStatus::default()
        }
    }
    fn reset(&mut self) {
        panic!("a retune request must not reset the receiver");
    }
    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        self.tuned = (center, offset);
    }
    fn set_station(&mut self, s: &Station) {
        self.station = s.locator().unwrap_or_default();
    }
}

#[test]
fn receiver_retune_requests_and_station() {
    let (mut f, _) = factories(tone_src(1000.0), 0, None);
    f.make_receiver = Box::new(|_| {
        Some(Box::new(RetuneRx {
            asks: vec![
                RetuneRequest::Channel(100.03e6),
                RetuneRequest::Channel(101e6),
                RetuneRequest::Channel(f64::NAN),
            ],
            tuned: (0.0, 0.0),
            station: String::new(),
        }) as Box<dyn Receiver>)
    });
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, false), false, f);
    assert!(e.send(Command::SetStation(Station::default().at(54.6872, 25.2797))));
    assert!(e.send(Command::Start));
    // the first ask moves the offset, the second the centre (the offset stays)
    let s = wait_for(&e, 5.0, |s| s.tune_seq >= 3);
    assert_eq!(s.center, 101e6 - 30_000.0);
    assert!((s.offset - 30_000.0).abs() < 1e-3, "{}", s.offset);
    assert!(s.error.is_none(), "{:?}", s.error);
    let s = wait_for(&e, 5.0, |s| s.status.text.ends_with("KO24pq"));
    assert!(
        s.status.text.starts_with("100970000 30000"),
        "{}",
        s.status.text
    );
    assert_eq!(s.station.locator().as_deref(), Some("KO24pq"));
}
