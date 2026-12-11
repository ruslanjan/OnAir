// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The part every receiving driver shares: a reader thread that puts samples
//! into a bounded drop-oldest queue, a "stopped because ..." text, and a stop
//! flag. `read` never waits.

use rusty_air_sdr_core::{Complex32, Error, Result};
use rusty_air_sdr_source::SampleQueue;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

/// A poisoned lock only means another thread panicked while holding it; the data is still usable.
pub fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

/// Default queue size: about one second at 2 Msps.
pub const DEFAULT_QUEUE: usize = 1 << 21;

/// The state the reader thread and the source share.
pub struct Feed {
    /// The radio's name, for messages.
    pub name: String,
    pub queue: SampleQueue,
    down: Mutex<Option<String>>,
    stop: AtomicBool,
    /// Blocks or packets that the radio lost (sequence gaps), when it tells.
    pub lost: AtomicU64,
}

impl Feed {
    pub fn new(name: impl Into<String>, capacity: usize) -> Arc<Feed> {
        Arc::new(Feed {
            name: name.into(),
            queue: SampleQueue::new(capacity),
            down: Mutex::new(None),
            stop: AtomicBool::new(false),
            lost: AtomicU64::new(0),
        })
    }

    /// Adds samples.
    pub fn push(&self, s: &[Complex32]) {
        if !s.is_empty() {
            self.queue.push(s);
        }
    }

    /// Marks the stream as stopped (the first reason is kept).
    pub fn fail(&self, why: impl Into<String>) {
        let mut d = lock(&self.down);
        if d.is_none() {
            let why = why.into();
            log::warn!("{}: {why}", self.name);
            *d = Some(why);
        }
    }

    /// Why the stream stopped, or None while it runs.
    pub fn down(&self) -> Option<String> {
        lock(&self.down).clone()
    }

    /// True after [`Feed::request_stop`].
    pub fn stopping(&self) -> bool {
        self.stop.load(Ordering::Relaxed)
    }

    pub fn request_stop(&self) {
        self.stop.store(true, Ordering::Relaxed);
    }

    /// `Source::read`: queued samples, else the stop reason as `Error::Device`.
    pub fn read(&self, out: &mut [Complex32]) -> Result<usize> {
        let n = self.queue.pop_into(out);
        if n == 0
            && let Some(why) = self.down()
        {
            return Err(Error::Device(format!("{}: {why}", self.name)));
        }
        Ok(n)
    }

    /// `Source::describe` text: the name, and why it stopped.
    pub fn describe(&self, detail: &str) -> String {
        let d = if detail.is_empty() {
            String::new()
        } else {
            format!(" ({detail})")
        };
        match self.down() {
            None => format!("{}{d}", self.name),
            Some(w) => format!("{}{d}, stopped: {w}", self.name),
        }
    }
}

/// Where a reader thread gets raw bytes from (USB bulk IN, or a fake in tests).
pub trait ByteStream: Send {
    /// Waits up to about 100 ms for the next block and hands it to `sink`.
    /// Ok with no call to `sink` = nothing yet; Err = the device is gone.
    fn next_block(&mut self, sink: &mut dyn FnMut(&[u8])) -> std::result::Result<(), String>;
}

/// Turns raw bytes into samples (keeps partial samples between calls).
pub type Converter = Box<dyn FnMut(&[u8], &mut Vec<Complex32>) + Send>;

/// A running reader thread; stops and joins on drop.
pub struct Reader {
    pub feed: Arc<Feed>,
    thread: Option<JoinHandle<()>>,
}

impl Reader {
    /// Runs `body` on a thread named `thread_name`; `body` returns when
    /// `feed.stopping()` or after `feed.fail`.
    pub fn spawn(
        feed: Arc<Feed>,
        thread_name: &str,
        body: impl FnOnce(Arc<Feed>) + Send + 'static,
    ) -> Result<Reader> {
        let f = Arc::clone(&feed);
        let thread = std::thread::Builder::new()
            .name(thread_name.into())
            .spawn(move || body(f))?;
        Ok(Reader {
            feed,
            thread: Some(thread),
        })
    }

    /// The usual USB reader: blocks from `stream` through `conv` into the
    /// queue; no data for `stall` = the radio is taken as lost.
    pub fn bytes(
        feed: Arc<Feed>,
        thread_name: &str,
        mut stream: Box<dyn ByteStream>,
        mut conv: Converter,
        stall: Duration,
    ) -> Result<Reader> {
        Reader::spawn(feed, thread_name, move |feed| {
            let mut out = Vec::new();
            let mut last = Instant::now();
            while !feed.stopping() {
                let mut got = false;
                let r = stream.next_block(&mut |b: &[u8]| {
                    got = true;
                    out.clear();
                    conv(b, &mut out);
                    feed.push(&out);
                });
                if let Err(why) = r {
                    feed.fail(why);
                    return;
                }
                if got {
                    last = Instant::now();
                } else if last.elapsed() > stall {
                    feed.fail(format!("no samples for {:.1} s", stall.as_secs_f32()));
                    return;
                }
            }
        })
    }

    /// Stops the thread and waits for it.
    pub fn stop(&mut self) {
        self.feed.request_stop();
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

impl Drop for Reader {
    fn drop(&mut self) {
        self.stop();
    }
}

/// Signed 8-bit I/Q pairs (HackRF) with a carried odd byte.
pub fn cs8_converter() -> Converter {
    let mut carry: Option<u8> = None;
    Box::new(move |b: &[u8], out: &mut Vec<Complex32>| {
        let mut b = b;
        if let Some(c) = carry.take() {
            match b.split_first() {
                Some((&q, rest)) => {
                    out.push(Complex32::new(
                        c as i8 as f32 / 128.0,
                        q as i8 as f32 / 128.0,
                    ));
                    b = rest;
                }
                None => {
                    carry = Some(c);
                    return;
                }
            }
        }
        let even = b.len() & !1;
        out.extend(
            b[..even]
                .chunks_exact(2)
                .map(|p| Complex32::new(p[0] as i8 as f32 / 128.0, p[1] as i8 as f32 / 128.0)),
        );
        if even < b.len() {
            carry = Some(b[even]);
        }
    })
}

/// Little-endian signed 16-bit I/Q pairs, full scale `scale` (Airspy HF+: 32768).
pub fn cs16_converter(scale: f32) -> Converter {
    let mut carry: Vec<u8> = Vec::new();
    let k = 1.0 / scale;
    Box::new(move |b: &[u8], out: &mut Vec<Complex32>| {
        let mut b = b;
        if !carry.is_empty() {
            let need = 4 - carry.len();
            let take = need.min(b.len());
            carry.extend_from_slice(&b[..take]);
            b = &b[take..];
            if carry.len() < 4 {
                return;
            }
            let i = i16::from_le_bytes([carry[0], carry[1]]);
            let q = i16::from_le_bytes([carry[2], carry[3]]);
            out.push(Complex32::new(f32::from(i) * k, f32::from(q) * k));
            carry.clear();
        }
        let whole = b.len() / 4 * 4;
        out.extend(b[..whole].chunks_exact(4).map(|p| {
            Complex32::new(
                f32::from(i16::from_le_bytes([p[0], p[1]])) * k,
                f32::from(i16::from_le_bytes([p[2], p[3]])) * k,
            )
        }));
        carry.extend_from_slice(&b[whole..]);
    })
}

/// Little-endian 32-bit float I/Q pairs.
pub fn cf32_converter() -> Converter {
    let mut carry: Vec<u8> = Vec::new();
    Box::new(move |b: &[u8], out: &mut Vec<Complex32>| {
        carry.extend_from_slice(b);
        let whole = carry.len() / 8 * 8;
        out.extend(carry[..whole].chunks_exact(8).map(|p| {
            let i = f32::from_le_bytes([p[0], p[1], p[2], p[3]]);
            let q = f32::from_le_bytes([p[4], p[5], p[6], p[7]]);
            Complex32::new(
                if i.is_finite() { i } else { 0.0 },
                if q.is_finite() { q } else { 0.0 },
            )
        }));
        carry.drain(..whole);
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::mpsc;

    struct Chan(mpsc::Receiver<Vec<u8>>);
    impl ByteStream for Chan {
        fn next_block(&mut self, sink: &mut dyn FnMut(&[u8])) -> std::result::Result<(), String> {
            match self.0.recv_timeout(Duration::from_millis(10)) {
                Ok(b) => {
                    sink(&b);
                    Ok(())
                }
                Err(mpsc::RecvTimeoutError::Timeout) => Ok(()),
                Err(_) => Err("unplugged".into()),
            }
        }
    }

    fn all(mut c: Converter, bytes: &[u8], step: usize) -> Vec<Complex32> {
        let mut v = Vec::new();
        for ch in bytes.chunks(step) {
            c(ch, &mut v);
        }
        v
    }

    #[test]
    fn converters_keep_partial_samples() {
        let bytes: Vec<u8> = (0..=255u8).cycle().take(4000).collect();
        for conv in [cs8_converter as fn() -> Converter, cf32_converter, || {
            cs16_converter(32768.0)
        }] {
            let whole = all(conv(), &bytes, bytes.len());
            for step in [1, 3, 7, 333] {
                assert_eq!(all(conv(), &bytes, step), whole);
            }
        }
        let v = all(cs8_converter(), &[0x80, 0x7f], 2);
        assert_eq!(v, vec![Complex32::new(-1.0, 127.0 / 128.0)]);
        let v = all(cs16_converter(32768.0), &[0, 0x80, 0xff, 0x7f], 4);
        assert_eq!(v, vec![Complex32::new(-1.0, 32767.0 / 32768.0)]);
        let nan = f32::NAN.to_le_bytes();
        let v = all(cf32_converter(), &[nan, 1f32.to_le_bytes()].concat(), 8);
        assert_eq!(v, vec![Complex32::new(0.0, 1.0)]);
    }

    #[test]
    fn reader_feeds_and_reports_unplug_and_stall() {
        let (tx, rx) = mpsc::channel();
        let feed = Feed::new("fake", 100);
        let r = Reader::bytes(
            Arc::clone(&feed),
            "t",
            Box::new(Chan(rx)),
            cs8_converter(),
            Duration::from_secs(5),
        )
        .unwrap();
        tx.send(vec![0u8; 300]).unwrap();
        let until = Instant::now() + Duration::from_secs(5);
        while feed.queue.len() < 100 && Instant::now() < until {
            std::thread::sleep(Duration::from_millis(2));
        }
        assert_eq!(feed.queue.dropped(), 50);
        drop(tx);
        let mut buf = [Complex32::default(); 200];
        assert_eq!(feed.read(&mut buf).unwrap(), 100);
        let until = Instant::now() + Duration::from_secs(5);
        while feed.down().is_none() && Instant::now() < until {
            std::thread::sleep(Duration::from_millis(2));
        }
        assert!(matches!(feed.read(&mut buf), Err(Error::Device(m)) if m.contains("unplugged")));
        assert!(r.feed.describe("x").contains("stopped: unplugged"));
        drop(r);

        let (_tx, rx) = mpsc::channel::<Vec<u8>>();
        let feed = Feed::new("fake", 100);
        let _r = Reader::bytes(
            Arc::clone(&feed),
            "t",
            Box::new(Chan(rx)),
            cs8_converter(),
            Duration::from_millis(50),
        )
        .unwrap();
        std::thread::sleep(Duration::from_millis(300));
        assert!(feed.down().unwrap().contains("no samples"));
    }
}
