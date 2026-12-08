// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The bounded sample queue between a radio's reader thread and `read`, and
//! the conversion of unsigned 8-bit IQ (RTL-SDR) to complex floats.
//!
//! When the queue is full the oldest samples are dropped and counted, so the
//! reader thread never waits for a slow consumer.

use onair_core::Complex32;
use std::collections::VecDeque;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Mutex, MutexGuard};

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

/// A bounded drop-oldest queue of samples.
pub struct SampleQueue {
    q: Mutex<VecDeque<Complex32>>,
    cap: usize,
    dropped: AtomicU64,
}

impl SampleQueue {
    pub fn new(capacity: usize) -> SampleQueue {
        let cap = capacity.max(1);
        SampleQueue {
            q: Mutex::new(VecDeque::with_capacity(cap.min(1 << 22))),
            cap,
            dropped: AtomicU64::new(0),
        }
    }

    /// Appends samples; drops (and counts) the oldest ones beyond the capacity.
    pub fn push(&self, samples: &[Complex32]) {
        let cap = self.cap;
        let samples = if samples.len() > cap {
            self.dropped
                .fetch_add((samples.len() - cap) as u64, Ordering::Relaxed);
            &samples[samples.len() - cap..]
        } else {
            samples
        };
        let mut q = lock(&self.q);
        let over = (q.len() + samples.len()).saturating_sub(cap);
        if over > 0 {
            q.drain(..over);
            self.dropped.fetch_add(over as u64, Ordering::Relaxed);
        }
        q.extend(samples.iter().copied());
    }

    /// Moves up to `out.len()` samples into `out`; returns the count.
    pub fn pop_into(&self, out: &mut [Complex32]) -> usize {
        let mut q = lock(&self.q);
        let n = q.len().min(out.len());
        for (o, s) in out.iter_mut().zip(q.drain(..n)) {
            *o = s;
        }
        n
    }

    pub fn clear(&self) {
        lock(&self.q).clear();
    }

    pub fn len(&self) -> usize {
        lock(&self.q).len()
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
