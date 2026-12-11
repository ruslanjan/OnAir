// SPDX-License-Identifier: GPL-3.0-or-later
//! Which of the frames that the slicers offer are believed.
//!
//! A damaged frame passes the 16-bit FCS once in 65536, and with many slicers
//! on one signal there are many damaged frames: every slicer that does not
//! suit the signal (the wrong filter width, the wrong tone weight) offers one
//! for each transmission. Two things tell the wrong frames from the right:
//!
//! - a slicer that fares badly has many weak decisions in the frame
//!   (`demod.rs` marks its frames as not sure): a frame that no slicer was
//!   sure of counts only when two slicers give it;
//! - one transmission is one frame: of the different frames that end within
//!   60 ms of each other only the one that the most slicers give is right.

use std::collections::VecDeque;

/// Frames that end within this many samples (60 ms at 48 kHz) are one transmission.
const GROUP: u64 = 2880;
/// A frame that was taken is not taken again for this many samples (0.25 s).
const DUP_WINDOW: u64 = 12_000;

struct Cand {
    hash: u64,
    bytes: Vec<u8>,
    count: u32,
    sure: bool,
}

/// The frames of the transmission that is ending, and the frames taken lately.
#[derive(Default)]
pub struct Votes {
    start: u64,
    cands: Vec<Cand>,
    recent: VecDeque<(u64, u64)>, // (hash, sample)
}

fn hash(d: &[u8]) -> u64 {
    d.iter().fold(0xcbf2_9ce4_8422_2325u64, |h, &b| {
        (h ^ b as u64).wrapping_mul(0x0100_0000_01b3)
    })
}

impl Votes {
    /// A frame with a good FCS that a slicer gives at sample `t` (not before
    /// the one of the call before). Returns the frame of the transmission
    /// before, when this one ends it.
    pub fn report(&mut self, bytes: &[u8], sure: bool, t: u64) -> Option<Vec<u8>> {
        let done = self.tick(t);
        let h = hash(bytes);
        while self
            .recent
            .front()
            .is_some_and(|&(_, at)| t.saturating_sub(at) > DUP_WINDOW)
        {
            self.recent.pop_front();
        }
        if self.recent.iter().any(|&(x, _)| x == h) {
            return done;
        }
        if self.cands.is_empty() {
            self.start = t;
        }
        match self.cands.iter_mut().find(|c| c.hash == h) {
            Some(c) => {
                c.count += 1;
                c.sure |= sure;
            }
            None => self.cands.push(Cand {
                hash: h,
                bytes: bytes.to_vec(),
                count: 1,
                sure,
            }),
        }
        done
    }

    /// The input has come to sample `now`: the frame of the transmission that
    /// ended more than 60 ms before, if one is believed.
    pub fn tick(&mut self, now: u64) -> Option<Vec<u8>> {
        if self.cands.is_empty() || now.saturating_sub(self.start) <= GROUP {
            return None;
        }
        // the most slicers; of equals the sure one, then the first
        let mut best = 0;
        for (i, c) in self.cands.iter().enumerate() {
            let b = &self.cands[best];
            if (c.count, c.sure) > (b.count, b.sure) {
                best = i;
            }
        }
        let c = self.cands.swap_remove(best);
        self.cands.clear();
        if !c.sure && c.count < 2 {
            return None;
        }
        self.recent.push_back((c.hash, self.start));
        Some(c.bytes)
    }
}
