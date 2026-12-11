// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The CubeSat telemetry receiver: one FM channel at 96 kHz (AFC for the Doppler shift of a pass), every framing decoded at the same time:
//!
//! * AX.25 at 1200 baud AFSK (two tone-correlator slicers) and at 9600 / 4800 baud G3RUH (descrambler, NRZI, HDLC);
//! * AX100 Mode 6: an HDLC frame of the G3RUH slicers that fails the AX.25 FCS is tried as a Reed-Solomon block;
//! * AX100 Mode 5 and CCSDS: plain GMSK / FSK slicers at 9600 and 4800 baud hunt for the sync words (either polarity, two bit errors);
//! * U482C (also on the 4800 baud audio FSK path on a 3600 Hz carrier), CCSDS concatenated, USP, NGHam, Mobitex on every plain slicer;
//! * optionally one more FSK path at another baud rate (`extra_baud`).
//!
//! A frame seen by several demodulators is reported once (the copy with the fewest errors for AX100 Mode 6, the most blocks for Mobitex).
//! Frames are named from an editable satellite table (callsign, or the tuned frequency with a matching framing). The single-framing modes
//! (AX100 Mode 5 / 6, USP, NGHam, U482C, BEESAT / Mobitex) are this receiver with a framing mask.
//!
//! Port of `core/src/cubesat/cubesat_rx.cpp`.

use crate::demod::{Afsk1200, FmFront, FskPath, RATE, lp};
use crate::framing::*;
use crate::hunter::{AsmFramer, MoreConfig, MoreFrame, MoreHunter};
use rusty_air_sdr_ax25::frame::parse_frame;
use rusty_air_sdr_core::{
    Complex32, Decode, Error, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use rusty_air_sdr_dsp::RealFir;
use std::collections::VecDeque;

mod cubesat_receiver;
mod receiver_impl;
mod sats_from_text;

pub use sats_from_text::*;

const DUP_WINDOW: u64 = (0.05 * RATE) as u64;
const LOCK_SAMPLES: u64 = (30.0 * RATE) as u64;

/// One satellite of the naming table.
#[derive(Clone, Debug, PartialEq)]
pub struct SatDef {
    pub name: String,
    pub norad: u32,
    pub mhz: f64,
    pub framing: Framing,
    pub baud: u32,
    /// AX.25 source callsign without the SSID ("" none).
    pub call: String,
}

/// A decoded frame before it is reported.
#[derive(Clone, Debug, Default)]
struct CubeFrame {
    framing: Option<Framing>,
    baud: u32,
    from: String,
    to: String,
    path: String,
    kind: String,
    pid: Option<u8>,
    data: Vec<u8>,
    payload: Vec<u8>,
    rs_errors: Option<usize>,
    csp: Option<CspHeader>,
    how: String,
    t: u64,
}

/// The 9600 baud path (its failed frames are counted).
const P9600: usize = 0;

/// The receiver.
pub struct CubesatReceiver {
    id: ModeId,
    /// Framings reported (bit per `Framing`); all for CubeSat telemetry.
    mask: u32,
    fe: FmFront,
    audio48: RealFir,
    afsk: [Afsk1200; 2],
    paths: Vec<FskPath>,
    framers: Vec<AsmFramer>,
    more: Vec<MoreHunter>,
    more_cfg: MoreConfig,
    ccsds_len: usize,
    extra_baud: u32,
    // naming
    sats: Vec<SatDef>,
    dial_hz: f64,
    // frames
    recent: VecDeque<(u64, u64)>,
    pending: Vec<CubeFrame>,
    fails: VecDeque<u64>,
    found_hdlc: Vec<(usize, Vec<u8>, bool)>,
    found_more: Vec<(usize, MoreFrame)>,
    found_asm: Vec<(usize, crate::hunter::AsmEvent)>,
    per_framing: [u64; NUM_FRAMINGS],
    rs_fixed: u64,
    bad: u64,
    decodes: u64,
    last_good: Option<u64>,
    table_dirty: bool,
}
