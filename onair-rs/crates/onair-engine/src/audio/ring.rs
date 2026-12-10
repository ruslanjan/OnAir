// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The ring between the engine and the sound card: a single-producer
//! single-consumer buffer of stereo frames (`rtrb`) that moves slices, with
//! no lock and no allocation on the two sides. The reader side also tells
//! the writer how many frames one device callback takes and when a callback
//! found too few frames (an underrun).

use rtrb::{Consumer, Producer, RingBuffer};
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};

/// One stereo frame.
pub(crate) type Frame = [f32; 2];

#[derive(Default)]
struct Shared {
    /// Callbacks that found fewer frames than they wanted.
    underruns: AtomicU64,
    /// The number of frames the last callback asked for.
    callback: AtomicUsize,
}

/// The engine's side.
pub(crate) struct RingWriter {
    tx: Producer<Frame>,
    shared: Arc<Shared>,
}

/// The device callback's side.
pub(crate) struct RingReader {
    rx: Consumer<Frame>,
    shared: Arc<Shared>,
}

/// A ring for `capacity` frames.
pub(crate) fn ring(capacity: usize) -> (RingWriter, RingReader) {
    let (tx, rx) = RingBuffer::new(capacity.max(1));
    let shared = Arc::new(Shared::default());
    let writer = RingWriter {
        tx,
        shared: shared.clone(),
    };
    (writer, RingReader { rx, shared })
}

impl RingWriter {
    /// Frames the ring holds when it is full.
    pub(crate) fn capacity(&self) -> usize {
        self.tx.buffer().capacity()
    }
    /// Frames the ring can take now.
    pub(crate) fn free(&self) -> usize {
        self.tx.slots()
    }
    /// Frames that wait for the device now.
    pub(crate) fn fill(&self) -> usize {
        self.capacity().saturating_sub(self.free())
    }
    /// Queue the start of `frames` that has room; gives the number queued.
    pub(crate) fn push(&mut self, frames: &[Frame]) -> usize {
        let (pushed, _rest) = self.tx.push_partial_slice(frames);
        pushed.len()
    }
    /// Queue at most `n` frames of silence; gives the number queued.
    pub(crate) fn silence(&mut self, n: usize) -> usize {
        let n = n.min(self.free());
        match self.tx.write_chunk_uninit(n) {
            Ok(c) => c.fill_from_iter(std::iter::repeat_n([0.0; 2], n)),
            Err(_) => 0,
        }
    }
    /// See [`Shared::underruns`].
    pub(crate) fn underruns(&self) -> u64 {
        self.shared.underruns.load(Ordering::Relaxed)
    }
    /// See [`Shared::callback`].
    pub(crate) fn callback_frames(&self) -> usize {
        self.shared.callback.load(Ordering::Relaxed)
    }
}

impl RingReader {
    /// Take at most `want` frames (one device callback). The frames leave
    /// the ring when the iterator is dropped. Fewer than `want` is an
    /// underrun: the caller plays silence for the rest.
    pub(crate) fn take(&mut self, want: usize) -> impl Iterator<Item = Frame> + '_ {
        self.shared.callback.store(want, Ordering::Relaxed);
        let n = want.min(self.rx.slots());
        if n < want {
            self.shared.underruns.fetch_add(1, Ordering::Relaxed);
        }
        self.rx.read_chunk(n).into_iter().flatten()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn slices_go_through_in_order() {
        let (mut w, mut r) = ring(8);
        assert_eq!((w.capacity(), w.free(), w.fill()), (8, 8, 0));
        let frames: Vec<Frame> = (0..6).map(|i| [i as f32, -(i as f32)]).collect();
        assert_eq!(w.push(&frames), 6);
        assert_eq!(w.push(&frames), 2); // only two more have room
        assert_eq!(w.fill(), 8);
        let got: Vec<Frame> = r.take(5).collect();
        assert_eq!(got, frames[..5]);
        assert_eq!((w.fill(), w.underruns(), w.callback_frames()), (3, 0, 5));
        // the ring wraps: the order stays
        assert_eq!(w.push(&frames[2..6]), 4);
        let got: Vec<Frame> = r.take(7).collect();
        let want = [
            frames[5], frames[0], frames[1], frames[2], frames[3], frames[4], frames[5],
        ];
        assert_eq!(got, want);
    }

    #[test]
    fn an_underrun_is_counted() {
        let (mut w, mut r) = ring(16);
        assert_eq!(w.silence(4), 4);
        assert_eq!(r.take(10).count(), 4);
        assert_eq!((w.underruns(), w.callback_frames()), (1, 10));
        assert_eq!(r.take(3).count(), 0);
        assert_eq!((w.underruns(), w.callback_frames()), (2, 3));
        assert_eq!(w.silence(100), 16);
        assert_eq!(w.silence(1), 0);
    }
}
