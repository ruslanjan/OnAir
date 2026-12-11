// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The bounded sample queue between a radio's reader thread and `read`, and
//! the conversion of unsigned 8-bit IQ (RTL-SDR) to complex floats.
//!
//! When the queue is full, or its oldest samples are older than the latency
//! limit, the oldest samples are dropped and counted. The reader thread never
//! waits for a slow consumer, and the consumer never runs far behind the radio.

use rusty_air_sdr_core::Complex32;
use std::collections::VecDeque;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Mutex, MutexGuard};
use std::time::{Duration, Instant};

const fn build_lut() -> [f32; 256] {
    let mut t = [0f32; 256];
    let mut i = 0;
    while i < 256 {
        t[i] = (i as f32 - 127.4) / 128.0;
        i += 1;
    }
    t
}

/// Unsigned 8-bit RTL-SDR sample to float.
pub static U8_LUT: [f32; 256] = build_lut();

/// A poisoned lock only means another thread panicked while holding it; the data is still usable.
pub(crate) fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

/// Appends the I/Q pairs of `bytes` (unsigned 8 bit, I first) to `out`. An
/// odd last byte is ignored; the caller carries it to the next block.
pub fn cu8_to_complex(bytes: &[u8], out: &mut Vec<Complex32>) {
    out.extend(
        bytes
            .chunks_exact(2)
            .map(|p| Complex32::new(U8_LUT[usize::from(p[0])], U8_LUT[usize::from(p[1])])),
    );
}

/// Turns a byte stream of unsigned 8-bit IQ into samples, keeping an odd byte
/// for the next block.
#[derive(Default)]
pub struct Cu8Converter {
    carry: Option<u8>,
    out: Vec<Complex32>,
}

impl Cu8Converter {
    /// The samples of `bytes` (with the byte carried from the last call).
    pub fn convert(&mut self, mut bytes: &[u8]) -> &[Complex32] {
        self.out.clear();
        if let Some(c) = self.carry.take() {
            match bytes.split_first() {
                Some((&q, rest)) => {
                    cu8_to_complex(&[c, q], &mut self.out);
                    bytes = rest;
                }
                None => {
                    self.carry = Some(c);
                    return &self.out;
                }
            }
        }
        let even = bytes.len() & !1;
        cu8_to_complex(&bytes[..even], &mut self.out);
        if even < bytes.len() {
            self.carry = Some(bytes[even]);
        }
        &self.out
    }

    /// Forgets a carried byte (after a rate change or a restart).
    pub fn reset(&mut self) {
        self.carry = None;
    }
}

/// The most a realtime queue keeps: samples that arrived this much before
/// the newest ones are dropped, so `read` never runs far behind the radio.
pub const MAX_LATENCY: Duration = Duration::from_millis(200);

/// A bounded drop-oldest queue of samples with a latency limit.
///
/// Two limits apply. The capacity is a count of samples. The latency limit
/// is a time: when the consumer stops for a while (for example a slow gain
/// change), the samples that arrived more than [`MAX_LATENCY`] before the
/// newest block are dropped and counted. The consumer then continues with
/// recent samples and does not process a backlog.
pub struct SampleQueue {
    inner: Mutex<Inner>,
    cap: usize,
    max_latency: Duration,
    dropped: AtomicU64,
}

struct Inner {
    q: VecDeque<Complex32>,
    /// One entry for each block that is still (partly) queued: its count of
    /// queued samples and its arrival time, oldest first.
    blocks: VecDeque<(usize, Instant)>,
}

impl Inner {
    /// Removes `n` samples from the front and from the block list.
    fn take_front(&mut self, mut n: usize) {
        self.q.drain(..n.min(self.q.len()));
        while n > 0 {
            let Some(front) = self.blocks.front_mut() else {
                break;
            };
            if front.0 > n {
                front.0 -= n;
                break;
            }
            n -= front.0;
            self.blocks.pop_front();
        }
    }

    /// Drops the blocks that arrived more than `max` before the newest one.
    /// Returns the count of samples dropped.
    fn trim_old(&mut self, max: Duration) -> usize {
        let Some(&(_, newest)) = self.blocks.back() else {
            return 0;
        };
        let mut n = 0;
        while let Some(&(len, t)) = self.blocks.front() {
            if newest.saturating_duration_since(t) <= max {
                break;
            }
            n += len;
            self.blocks.pop_front();
        }
        self.q.drain(..n.min(self.q.len()));
        n
    }
}

impl SampleQueue {
    /// A queue of at most `capacity` samples and [`MAX_LATENCY`].
    pub fn new(capacity: usize) -> SampleQueue {
        SampleQueue::with_latency(capacity, MAX_LATENCY)
    }

    /// A queue of at most `capacity` samples and `max_latency`.
    pub fn with_latency(capacity: usize, max_latency: Duration) -> SampleQueue {
        let cap = capacity.max(1);
        SampleQueue {
            inner: Mutex::new(Inner {
                q: VecDeque::with_capacity(cap.min(1 << 22)),
                blocks: VecDeque::new(),
            }),
            cap,
            max_latency,
            dropped: AtomicU64::new(0),
        }
    }

    /// Appends samples; drops (and counts) the oldest ones beyond the
    /// capacity or the latency limit.
    pub fn push(&self, samples: &[Complex32]) {
        self.push_at(samples, Instant::now());
    }

    /// [`SampleQueue::push`] with the arrival time given (for tests).
    pub fn push_at(&self, samples: &[Complex32], now: Instant) {
        if samples.is_empty() {
            return;
        }
        let cap = self.cap;
        let samples = if samples.len() > cap {
            self.dropped
                .fetch_add((samples.len() - cap) as u64, Ordering::Relaxed);
            &samples[samples.len() - cap..]
        } else {
            samples
        };
        let mut g = lock(&self.inner);
        let over = (g.q.len() + samples.len()).saturating_sub(cap);
        if over > 0 {
            g.take_front(over);
        }
        g.q.extend(samples.iter().copied());
        g.blocks.push_back((samples.len(), now));
        let old = g.trim_old(self.max_latency);
        if over + old > 0 {
            self.dropped
                .fetch_add((over + old) as u64, Ordering::Relaxed);
        }
    }

    /// Moves up to `out.len()` samples into `out`; returns the count.
    pub fn pop_into(&self, out: &mut [Complex32]) -> usize {
        let mut g = lock(&self.inner);
        let n = g.q.len().min(out.len());
        let (a, b) = g.q.as_slices();
        let na = a.len().min(n);
        out[..na].copy_from_slice(&a[..na]);
        out[na..n].copy_from_slice(&b[..n - na]);
        g.take_front(n);
        n
    }

    pub fn clear(&self) {
        let mut g = lock(&self.inner);
        g.q.clear();
        g.blocks.clear();
    }

    pub fn len(&self) -> usize {
        lock(&self.inner).q.len()
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Samples dropped because the consumer did not keep up.
    pub fn dropped(&self) -> u64 {
        self.dropped.load(Ordering::Relaxed)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn c(v: f32) -> Complex32 {
        Complex32::new(v, -v)
    }

    #[test]
    fn queue_drops_oldest_and_counts() {
        let q = SampleQueue::new(4);
        q.push(&[c(1.0), c(2.0), c(3.0)]);
        q.push(&[c(4.0), c(5.0)]);
        assert_eq!(q.len(), 4);
        assert_eq!(q.dropped(), 1);
        let mut out = [Complex32::default(); 3];
        assert_eq!(q.pop_into(&mut out), 3);
        assert_eq!(out, [c(2.0), c(3.0), c(4.0)]);
        // a block larger than the queue keeps its newest samples
        q.push(&[c(6.0), c(7.0), c(8.0), c(9.0), c(10.0), c(11.0)]);
        assert_eq!(q.dropped(), 1 + 2 + 1);
        let mut out = [Complex32::default(); 8];
        assert_eq!(q.pop_into(&mut out), 4);
        assert_eq!(&out[..4], &[c(8.0), c(9.0), c(10.0), c(11.0)]);
        assert!(q.is_empty());
        assert_eq!(q.pop_into(&mut out), 0);
        let z = SampleQueue::new(0);
        z.push(&[c(1.0), c(2.0)]);
        assert_eq!(z.len(), 1);
    }

    #[test]
    fn queue_bounds_the_latency() {
        let ms = Duration::from_millis;
        let q = SampleQueue::with_latency(1000, ms(200));
        let t0 = Instant::now();
        // a consumer that stopped: 10 blocks of 10 samples, one each 50 ms
        for k in 0..10u32 {
            let v = vec![c(k as f32); 10];
            q.push_at(&v, t0 + ms(50) * k);
        }
        // only the blocks of the last 200 ms are kept (450 - 250 = 200 ms)
        assert_eq!(q.len(), 50);
        assert_eq!(q.dropped(), 50);
        let mut out = [Complex32::default(); 7];
        assert_eq!(q.pop_into(&mut out), 7);
        assert_eq!(out[0], c(5.0));
        // a part of a block was read: the rest of it keeps its arrival time
        q.push_at(&[c(10.0)], t0 + ms(601));
        // the blocks of 250..400 ms are now more than 200 ms older than the newest
        assert_eq!(q.dropped(), 50 + 3 + 30);
        assert_eq!(q.len(), 11);
        let mut out = [Complex32::default(); 20];
        assert_eq!(q.pop_into(&mut out), 11);
        assert_eq!(out[0], c(9.0));
        assert_eq!(out[10], c(10.0));
        // no new samples: a consumer that comes back late reads what is there
        q.push_at(&[c(1.0); 4], t0 + ms(700));
        assert_eq!(q.pop_into(&mut out), 4);
        q.push_at(&[c(2.0); 4], t0 + ms(800));
        q.clear();
        assert!(q.is_empty());
        q.push_at(&[c(3.0); 4], t0 + ms(5000));
        assert_eq!(q.len(), 4);
    }

    #[test]
    fn queue_capacity_and_latency_together() {
        let ms = Duration::from_millis;
        let q = SampleQueue::with_latency(8, ms(100));
        let t0 = Instant::now();
        q.push_at(&[c(1.0); 6], t0);
        q.push_at(&[c(2.0); 6], t0 + ms(10));
        // the capacity cut 4 of the first block; 2 of it stay
        assert_eq!((q.len(), q.dropped()), (8, 4));
        q.push_at(&[c(3.0); 2], t0 + ms(150));
        // the capacity cut 2 (the rest of the first block), the latency limit the second block
        assert_eq!((q.len(), q.dropped()), (2, 12));
        let mut out = [Complex32::default(); 4];
        assert_eq!(q.pop_into(&mut out), 2);
        assert_eq!(out[..2], [c(3.0), c(3.0)]);
    }

    #[test]
    fn conversion_and_carry() {
        assert!((U8_LUT[0] + 0.9953).abs() < 1e-3);
        assert!((U8_LUT[255] - 0.9969).abs() < 1e-3);
        assert!(U8_LUT[127].abs() < 0.01 && U8_LUT[128].abs() < 0.01);
        let mut v = Vec::new();
        cu8_to_complex(&[255, 0, 128, 128, 7], &mut v);
        assert_eq!(v.len(), 2);
        assert!(v[0].re > 0.99 && v[0].im < -0.99);

        let mut conv = Cu8Converter::default();
        let bytes: Vec<u8> = (0..=200u8).collect();
        let whole: Vec<Complex32> = {
            let mut w = Vec::new();
            cu8_to_complex(&bytes, &mut w);
            w
        };
        let mut pieces = Vec::new();
        for chunk in bytes.chunks(7) {
            pieces.extend_from_slice(conv.convert(chunk));
        }
        assert_eq!(pieces, whole);
        assert!(conv.convert(&[]).is_empty());
        conv.convert(&[1]);
        conv.reset();
        assert_eq!(conv.convert(&[255, 0]).len(), 1);
    }
}
