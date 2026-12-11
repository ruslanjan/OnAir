// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Engine tests with a fake source (a tone at a known offset) and a fake receiver.

use crate::worker::Factories;
use crate::{Command, DECODE_QUEUE, Engine, EngineConfig};
use rusty_air_sdr_core::{
    AudioBlock, Complex32, Decode, Error, Generator, Hz, ModeId, Receiver, Result, RxOutput,
    RxStatus, Source, SourceKind,
};
use rusty_air_sdr_modes::registry;
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};

mod audio;
mod commands;
mod counts;
mod dc;
mod detail;
mod failures;
mod gain_stages;
mod radio;
mod search;
mod taps;

fn info(id: ModeId) -> &'static rusty_air_sdr_core::ModeInfo {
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
            // "+ 0.0": a frequency a little below zero is "0", not "-0"
            text: format!("{:.0}", self.freq.round() + 0.0),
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
        open_source: Box::new(move |_k: &SourceKind, _r: &crate::deps::OpenRequest| {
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
        open_audio: Box::new(crate::audio::AudioOut::open),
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

/// Waits until the engine says that it is idle. The snapshot can show "not running" a moment
/// before the idle flag is set, so a test must not read the flag immediately.
fn wait_idle(e: &Engine) {
    let t0 = Instant::now();
    while !e.is_idle() {
        assert!(
            t0.elapsed().as_secs_f64() < 5.0,
            "the engine did not become idle"
        );
        std::thread::sleep(Duration::from_millis(5));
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

fn fake_gen(mode: ModeId) -> Result<(Box<dyn Generator>, rusty_air_sdr_core::ModeInfo)> {
    Ok((Box::new(FakeGen { mode, n: 0 }), *info(mode)))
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
        out.text.push(rusty_air_sdr_core::TextOut {
            channel: "rx".into(),
            text: format!("{} ", self.n),
        });
        out.images.push(rusty_air_sdr_core::ImageOut {
            key: format!("img{}", self.n % 2),
            title: "picture".into(),
            width: 2,
            height: 2,
            rgba: vec![self.level as u8; 16],
            partial: false,
        });
        // a broken image is dropped
        out.images.push(rusty_air_sdr_core::ImageOut {
            key: "bad".into(),
            width: 100,
            height: 100,
            ..Default::default()
        });
        out.tables.push(rusty_air_sdr_core::TableOut {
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
    fn params(&self) -> Vec<rusty_air_sdr_core::Param> {
        vec![rusty_air_sdr_core::Param::int("level", "Level", self.level, 0, 9)]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "level" => {
                rusty_air_sdr_core::ParamKind::Int { min: 0, max: 9 }.check(value)?;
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

// ---------------------------------------------------------------- taps, flush, retune, station

use crate::tap::{Tap, TapCtx, TapEvent, TapMask};
use rusty_air_sdr_core::{RetuneRequest, Station};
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
