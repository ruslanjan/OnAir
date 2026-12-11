// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The ring between a caller and the callback of an output device: a
//! single-producer single-consumer buffer of stereo frames (`rtrb`). Both
//! sides move slices: one push is one ring operation, and one device
//! callback is one ring operation, whatever the number of frames. There is
//! no lock, no allocation and no system call on either side.
//!
//! The example `output_ring` measures the cost of one callback.

use rtrb::{Consumer, Producer, RingBuffer};

/// One stereo frame.
pub type Frame = [f32; 2];

/// The caller's side.
pub struct OutWriter {
    tx: Producer<Frame>,
}

/// The device callback's side.
pub struct OutReader {
    rx: Consumer<Frame>,
}

/// A ring for `capacity` frames.
pub fn out_ring(capacity: usize) -> (OutWriter, OutReader) {
    let (tx, rx) = RingBuffer::new(capacity.max(1));
    (OutWriter { tx }, OutReader { rx })
}

impl OutWriter {
    /// Queue the start of `frames` that has room; gives the number queued
    /// (0 when the reader is gone).
    pub fn push(&mut self, frames: &[Frame]) -> usize {
        if self.tx.is_abandoned() {
            return 0;
        }
        let (pushed, _rest) = self.tx.push_partial_slice(frames);
        pushed.len()
    }
    /// Frames that wait for the device now.
    pub fn queued(&self) -> usize {
        let cap = self.tx.buffer().capacity();
        cap.saturating_sub(self.tx.slots())
    }
}

/// Left and right on `frame` (mono: the mean; more than 2 channels: left and
/// right on the first two, silence on the others).
#[inline]
fn put<T>(frame: &mut [T], l: f32, r: f32, conv: &impl Fn(f32) -> T) {
    match frame {
        [m] => *m = conv(0.5 * (l + r)),
        [a, b, rest @ ..] => {
            *a = conv(l);
            *b = conv(r);
            for s in rest {
                *s = conv(0.0);
            }
        }
        [] => {}
    }
}

impl OutReader {
    /// One device callback: fills `data` (`channels` samples a frame) from
    /// the ring with the gain `gain`, and with silence for the frames the
    /// ring does not have. `conv` makes a device sample. Gives the frames
    /// played from the ring and the frames of silence.
    pub fn play<T>(
        &mut self,
        channels: usize,
        gain: f32,
        data: &mut [T],
        conv: impl Fn(f32) -> T,
    ) -> (u64, u64) {
        let mut out = data.chunks_mut(channels.max(1));
        let want = out.len();
        let n = want.min(self.rx.slots());
        if let Ok(chunk) = self.rx.read_chunk(n) {
            let (a, b) = chunk.as_slices();
            for (f, frame) in a.iter().chain(b).zip(&mut out) {
                put(frame, f[0] * gain, f[1] * gain, &conv);
            }
            chunk.commit_all();
        }
        // underrun: silence
        for s in out.flatten() {
            *s = conv(0.0);
        }
        (n as u64, (want - n) as u64)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frames(n: usize) -> Vec<Frame> {
        (1..=n).map(|i| [i as f32, -(i as f32)]).collect()
    }

    #[test]
    fn slices_go_through_in_order_and_wrap() {
        let (mut w, mut r) = out_ring(8);
        let f = frames(6);
        assert_eq!(w.push(&f), 6);
        assert_eq!(w.push(&f), 2); // only two more have room
        assert_eq!(w.queued(), 8);
        let mut data = [0.0f32; 10];
        assert_eq!(r.play(2, 1.0, &mut data, |v| v), (5, 0));
        assert_eq!(
            data,
            [1.0, -1.0, 2.0, -2.0, 3.0, -3.0, 4.0, -4.0, 5.0, -5.0]
        );
        assert_eq!(w.queued(), 3);
        // the ring wraps: the order stays
        assert_eq!(w.push(&f[2..6]), 4);
        let mut data = [0.0f32; 14];
        assert_eq!(r.play(2, 1.0, &mut data, |v| v), (7, 0));
        let got: Vec<f32> = data.iter().step_by(2).copied().collect();
        assert_eq!(got, [6.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0]);
        assert_eq!(w.queued(), 0);
    }

    #[test]
    fn an_empty_ring_gives_silence_and_counts_it() {
        let (mut w, mut r) = out_ring(16);
        assert_eq!(w.push(&frames(3)), 3);
        let mut data = [9.0f32; 12];
        assert_eq!(r.play(2, 0.5, &mut data, |v| v), (3, 3));
        assert_eq!(
            data,
            [
                0.5, -0.5, 1.0, -1.0, 1.5, -1.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
            ]
        );
        let mut data = [9.0f32; 4];
        assert_eq!(r.play(2, 1.0, &mut data, |v| v), (0, 2));
        assert_eq!(data, [0.0; 4]);
    }

    #[test]
    fn channels_and_sample_formats() {
        let (mut w, mut r) = out_ring(16);
        assert_eq!(w.push(&[[1.0, 0.0], [0.5, -0.5], [1.0, -1.0]]), 3);
        // mono: the mean
        let mut mono = [9.0f32; 2];
        assert_eq!(r.play(1, 1.0, &mut mono, |v| v), (2, 0));
        assert_eq!(mono, [0.5, 0.0]);
        // four channels of i16: left, right, silence, silence
        let mut quad = [7i16; 8];
        let conv = |v: f32| (v * 1000.0) as i16;
        assert_eq!(r.play(4, 1.0, &mut quad, conv), (1, 1));
        assert_eq!(quad, [1000, -1000, 0, 0, 0, 0, 0, 0]);
    }

    #[test]
    fn a_push_without_a_reader_takes_nothing() {
        let (mut w, r) = out_ring(16);
        drop(r);
        assert_eq!(w.push(&frames(4)), 0);
    }

    #[test]
    fn two_threads_lose_no_frame() {
        const N: usize = 200_000;
        let (mut w, mut r) = out_ring(1024);
        let t = std::thread::spawn(move || {
            let all = frames(N);
            let mut at = 0;
            while at < N {
                let end = (at + 300).min(N);
                at += w.push(&all[at..end]);
                std::thread::yield_now();
            }
        });
        let (mut next, mut data) = (1usize, vec![0.0f32; 2 * 256]);
        while next <= N {
            let (played, _) = r.play(2, 1.0, &mut data, |v| v);
            for f in data.chunks(2).take(played as usize) {
                assert_eq!(f, [next as f32, -(next as f32)]);
                next += 1;
            }
        }
        t.join().unwrap();
    }
}
