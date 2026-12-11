// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! ACARS receiver for one channel (after core/src/acars/acars_chan.cpp and acars_rx.cpp).
//!
//! Channel filter and AM detector in phase with the carrier (`front.rs`), 12 kHz audio. MSK demodulator
//! (ARINC 618: 2400 bit/s, 1200 and 2400 Hz, 2400 Hz when a bit equals the one before it): mix down by
//! 1800 Hz, then MSK as offset QPSK: a half-sine matched filter at the bit boundaries and a
//! decision-directed carrier reference give a soft value for each bit. Five demodulators run side by side
//! with bit clocks a fifth of a bit apart (a block is too short, and its pre-key carries no bit timing, for
//! one clock to settle before the text); in a block each clock follows the signal (early-late). The framer
//! of each (`framer.rs`) looks for the bit sync and SYN SYN SOH with a few wrong bits allowed (either
//! polarity), collects the soft bits and has them decoded where the block may end (`soft.rs`: the parity of
//! the characters and the check sequence correct bits). Twins of one block from the demodulators are
//! merged; only a block whose check sequence is right is output.
//!
//! Against the receiver before (envelope detector, three clocks that ran free, hard bits with a repair of
//! one bit): half of the blocks of the test signal decode at 5.9 dB in 8 kHz instead of 9.5 dB, nine in
//! ten at 6.9 dB instead of 12 dB (example `acars_sens`).

use super::signal::{SOH, SYN};
use rusty_air_sdr_acars::{block, crc, label};
use rusty_air_sdr_core::{Complex32, RxOutput, RxStatus};
use rusty_air_sdr_dsp::{ComplexFir, Nco, fir};

mod framer;
mod front;
pub(super) mod reasm;
mod receiver;
mod soft;
#[cfg(test)]
mod tests;

const AUDIO_RATE: f64 = 12_000.0;
const BAUD: f64 = 2400.0;
const BIT_LEN: f64 = AUDIO_RATE / BAUD;
/// Bit clock correction a bit, as a fraction of a bit at full early-late error.
const TIMING_GAIN: f64 = 0.015;
/// Memory of the carrier reference, per bit.
const REF_KEEP: f32 = 0.97;
const RING: usize = 64;
const INSTANCES: usize = 5;

#[derive(Clone)]
struct RawBlock {
    txt: Vec<u8>,
    ok: bool,
    fixed_bits: i32,
    level_db: f32,
}

struct Inst {
    /// Position (audio samples) of the next bit boundary.
    t: f64,
    /// Where in the bit the clock of this demodulator sits between blocks (audio samples).
    grid: f64,
    n: usize,
    reference: Complex32,
    /// The last hard bits, the newest lowest (before `inv`).
    sr: u64,
    inv: bool,
    /// A block start was found: the soft bits after SOH go to `soft`.
    collecting: bool,
    soft: Vec<f32>,
    abs_sum: f32,
    parity_bad: u32,
    tries: u32,
    /// Bytes that came since the carrier was seen to go away.
    gone_bytes: u32,
    /// Corrections `soft::decode_block` may still try for this block.
    budget: usize,
    lvl_sum: f64,
    lvl_n: u32,
}

struct Pending {
    at: i64,
    block: RawBlock,
}

pub struct AcarsReceiver {
    front: front::Front,
    /// Carrier amplitude now.
    carrier: f32,
    lo: Nco,
    bb: ComplexFir,
    ring: [Complex32; RING],
    count: i64,
    inst: Vec<Inst>,
    pending: Vec<Pending>,
    /// Multi-block messages (the C++ `joinBlocks`, on by default).
    reasm: reasm::Reassembler,
    pub join_blocks: bool,
    /// Messages given out (decodes).
    messages: u64,
    // status
    power: f64,
    /// Noise floor: the lowest power of 10 ms blocks, rising slowly.
    floor: f64,
    blk_sum: f64,
    blk_n: u32,
    good: u64,
    bad: u64,
    frames: u64,
    last_good: i64,
    snr_db: Option<f32>,
}
