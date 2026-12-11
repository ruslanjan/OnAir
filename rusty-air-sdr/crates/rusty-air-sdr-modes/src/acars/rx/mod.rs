// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! ACARS receiver for one channel (after core/src/acars/acars_chan.cpp and acars_rx.cpp).
//!
//! Channel filter, AM envelope with the carrier taken out, 12 kHz audio. MSK demodulator (ARINC 618: 2400
//! bit/s, 1200 and 2400 Hz, 2400 Hz when a bit equals the one before it): mix down by 1800 Hz, then MSK as
//! offset QPSK: a half-sine matched filter at the bit boundaries, a decision-directed carrier reference and
//! an early-late bit clock. Three demodulators with bit clocks a third of a bit apart run side by side; the
//! framer of each looks for SYN SYN SOH (either polarity), collects the block up to ETX / ETB and the check
//! sequence. Twins of one block from the demodulators are merged; only a block whose check sequence is right
//! (after the parity-guided repair of `rusty_air_sdr_acars`) is output.

use super::signal::{DEL, ETB, ETX, SOH, SYN};
use rusty_air_sdr_acars::{block, crc, label};
use rusty_air_sdr_core::{Complex32, RxOutput, RxStatus};
use rusty_air_sdr_dsp::{ComplexFir, FirDecimator, Nco, fir};

pub(super) mod reasm;
mod receiver;

const RATE: f32 = 48_000.0;
const AUDIO_RATE: f64 = 12_000.0;
const BAUD: f64 = 2400.0;
const BIT_LEN: f64 = AUDIO_RATE / BAUD;
/// Bit clock correction a bit, as a fraction of a bit at full early-late error.
const TIMING_GAIN: f64 = 0.015;
/// Memory of the carrier reference, per bit.
const REF_KEEP: f32 = 0.97;
/// Parity errors the framer lets through before it gives a block up.
const MAX_PARITY_ERR: i32 = 3;
const RING: usize = 64;
const INSTANCES: usize = 3;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum St {
    WaitSyn,
    Syn2,
    Soh,
    Text,
    Crc1,
    Crc2,
    End,
}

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
    n: usize,
    reference: Complex32,
    prev_pos: bool,
    prev_bit: bool,
    inv: bool,
    st: St,
    outbits: u8,
    nbits: i32,
    txt: Vec<u8>,
    crc: [u8; 2],
    perr: i32,
    lvl_sum: f64,
    lvl_n: u32,
}

struct Pending {
    at: i64,
    block: RawBlock,
}

pub struct AcarsReceiver {
    chan: ComplexFir,
    carrier: f32,
    dec: FirDecimator<f32>,
    dec_out: Vec<f32>,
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
