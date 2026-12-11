// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Measures the cost of the ring between a caller and the callback of an
//! output device (`rusty_air_sdr_audio::out_ring`), next to the former
//! delivery: a bounded channel with one `try_send` and one `try_recv` for
//! each frame. No sound card is opened: the callback body runs on a buffer.
//!
//!   cargo run --release -p rusty-air-sdr-audio --example output_ring
//!
//! Each line gives the time of one callback (median, 99th percentile and
//! maximum) for a callback size, alone and with a second thread that pushes
//! blocks at the same time, and the time of one push of 480 frames.
//! Run it on the target machine: the numbers of a desktop processor say
//! little about a small ARM board.

use crossbeam_channel::{Receiver, Sender, TrySendError, bounded};
use rusty_air_sdr_audio::device::spread;
use rusty_air_sdr_audio::out_ring::{Frame, OutReader, OutWriter, out_ring};
use std::hint::black_box;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

const RATE: usize = 48_000;
/// Half a second, as the app opens it.
const RING: usize = RATE / 2;
const CHANNELS: usize = 2;
const GAIN: f32 = 0.8;
const PUSH: usize = 480;
const ROUNDS: usize = 20_000;

/// The two sides of a delivery, behind the same calls.
trait Delivery {
    fn name() -> &'static str;
    fn open() -> (Self::W, Self::R);
    type W: Send + 'static;
    type R;
    fn push(w: &mut Self::W, frames: &[Frame]) -> usize;
    fn callback(r: &mut Self::R, data: &mut [f32]) -> (u64, u64);
}

/// The former delivery: one channel operation for each frame.
struct PerFrame;

impl Delivery for PerFrame {
    type W = Sender<Frame>;
    type R = (Receiver<Frame>, Vec<f32>);
    fn name() -> &'static str {
        "channel, frame by frame"
    }
    fn open() -> (Self::W, Self::R) {
        let (tx, rx) = bounded(RING);
        (tx, (rx, vec![0.0; CHANNELS]))
    }
    fn push(w: &mut Self::W, frames: &[Frame]) -> usize {
        for (i, f) in frames.iter().enumerate() {
            if let Err(TrySendError::Full(_) | TrySendError::Disconnected(_)) = w.try_send(*f) {
                return i;
            }
        }
        frames.len()
    }
    fn callback((rx, tmp): &mut Self::R, data: &mut [f32]) -> (u64, u64) {
        let (mut played, mut under) = (0u64, 0u64);
        for frame in data.chunks_mut(CHANNELS) {
            let f = match rx.try_recv() {
                Ok(f) => {
                    played += 1;
                    f
                }
                Err(_) => {
                    under += 1;
                    [0.0; 2]
                }
            };
            spread([f[0] * GAIN, f[1] * GAIN], CHANNELS, tmp);
            frame.copy_from_slice(tmp);
        }
        (played, under)
    }
}

/// The ring: one operation for each push and each callback.
struct Slices;

impl Delivery for Slices {
    type W = OutWriter;
    type R = OutReader;
    fn name() -> &'static str {
        "ring, slice by slice"
    }
    fn open() -> (Self::W, Self::R) {
        out_ring(RING)
    }
    fn push(w: &mut Self::W, frames: &[Frame]) -> usize {
        w.push(frames)
    }
    fn callback(r: &mut Self::R, data: &mut [f32]) -> (u64, u64) {
        r.play(CHANNELS, GAIN, data, |v| v)
    }
}

struct Times(Vec<Duration>);

impl Times {
    fn show(mut self) -> String {
        self.0.sort_unstable();
        let at = |q: f64| self.0[((self.0.len() - 1) as f64 * q) as usize].as_nanos();
        format!(
            "median {:>8} ns   p99 {:>8} ns   max {:>9} ns",
            at(0.5),
            at(0.99),
            at(1.0)
        )
    }
    fn median(&self) -> f64 {
        let mut v = self.0.clone();
        v.sort_unstable();
        v[v.len() / 2].as_nanos() as f64
    }
}

fn block() -> Vec<Frame> {
    (0..PUSH)
        .map(|i| [i as f32 * 1e-3, -(i as f32) * 1e-3])
        .collect()
}

/// Callbacks of `frames` frames on a ring that this thread keeps filled
/// (the refill is not timed).
fn alone<D: Delivery>(frames: usize) -> Times {
    let (mut w, mut r) = D::open();
    let (blk, mut data) = (block(), vec![0.0f32; frames * CHANNELS]);
    let mut t = Vec::with_capacity(ROUNDS);
    for _ in 0..ROUNDS {
        while D::push(&mut w, &blk) == blk.len() {}
        let t0 = Instant::now();
        black_box(D::callback(&mut r, black_box(&mut data)));
        t.push(t0.elapsed());
    }
    Times(t)
}

/// Callbacks of `frames` frames while a second thread pushes blocks as fast
/// as the ring takes them. Gives the times and the share of silence.
fn with_writer<D: Delivery>(frames: usize) -> (Times, f64) {
    let (mut w, mut r) = D::open();
    let stop = Arc::new(AtomicBool::new(false));
    let stop2 = stop.clone();
    let writer = std::thread::spawn(move || {
        let blk = block();
        while !stop2.load(Ordering::Relaxed) {
            if D::push(&mut w, &blk) < blk.len() {
                std::thread::yield_now();
            }
        }
    });
    std::thread::sleep(Duration::from_millis(20));
    let mut data = vec![0.0f32; frames * CHANNELS];
    let (mut t, mut played, mut under) = (Vec::with_capacity(ROUNDS), 0u64, 0u64);
    for _ in 0..ROUNDS {
        let t0 = Instant::now();
        let (p, u) = black_box(D::callback(&mut r, black_box(&mut data)));
        t.push(t0.elapsed());
        played += p;
        under += u;
        // a device waits between two callbacks: let the writer refill
        std::thread::yield_now();
    }
    stop.store(true, Ordering::Relaxed);
    let _ = writer.join();
    (Times(t), under as f64 / (played + under).max(1) as f64)
}

/// One push of [`PUSH`] frames into a ring that has room (the drain is not timed).
fn push_time<D: Delivery>() -> Times {
    let (mut w, mut r) = D::open();
    let (blk, mut data) = (block(), vec![0.0f32; PUSH * CHANNELS]);
    let mut t = Vec::with_capacity(ROUNDS);
    for _ in 0..ROUNDS {
        let t0 = Instant::now();
        black_box(D::push(&mut w, black_box(&blk)));
        t.push(t0.elapsed());
        D::callback(&mut r, &mut data);
    }
    Times(t)
}

fn run<D: Delivery>() -> Vec<f64> {
    println!("{}", D::name());
    let mut medians = Vec::new();
    for frames in [128, 480, 1024, 4096] {
        let a = alone::<D>(frames);
        medians.push(a.median());
        println!("  callback {frames:>4} frames, alone        {}", a.show());
        let (b, silence) = with_writer::<D>(frames);
        println!(
            "  callback {frames:>4} frames, with writer  {}   silence {:.1} %",
            b.show(),
            100.0 * silence
        );
    }
    let p = push_time::<D>();
    medians.push(p.median());
    println!("  push     {PUSH:>4} frames               {}", p.show());
    medians
}

fn main() {
    println!("stereo f32, {RATE} Hz, ring {RING} frames, {ROUNDS} rounds a line");
    let before = run::<PerFrame>();
    let after = run::<Slices>();
    println!("median of the channel / median of the ring");
    for (i, what) in [
        "callback 128",
        "callback 480",
        "callback 1024",
        "callback 4096",
        "push 480",
    ]
    .iter()
    .enumerate()
    {
        println!("  {what:<14} {:>6.1} x", before[i] / after[i].max(1.0));
    }
}
