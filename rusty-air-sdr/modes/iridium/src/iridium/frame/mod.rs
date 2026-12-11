// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Iridium frame layer (no radio): classification, BCH, de-interleaving and field decoding of one burst, pager message assembly,
//! and the builders for the test signal. Port of `core/src/iridium/iridium_frame.cpp`, written from the field layouts of
//! iridium-toolkit (bitsparser.py, bch.py, FORMAT.md) and the symbol mapping of gr-iridium; the code is our own.
//!
//! Bits are one per byte (0 / 1), beginning with the first bit after the unique word, in gr-iridium's RAW order. The decoder swaps
//! the two bits of every symbol first, as the toolkit does, so everything below works in the toolkit's own order.

use std::collections::BTreeMap;
use std::sync::OnceLock;

pub type Bits = Vec<u8>;

/// One demodulated burst.
#[derive(Clone, Debug, Default)]
pub struct BurstBits {
    pub bits: Bits,
    pub downlink: bool,
    pub freq_hz: f64,
    pub time_sec: f64,
    pub level_db: f64,
    pub confidence: f64,
    pub snr_db: f64,
    /// Wall clock the Iridium time of IBC frames is read against; 0 = this computer's clock.
    pub ref_unix: f64,
    /// Reliability of each bit (same order and size as `bits`); empty = hard bits only.
    pub rel: Vec<f32>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Default)]
pub enum FrameType {
    #[default]
    Unknown,
    Ira,
    Ibc,
    Isy,
    Itl,
    Msg,
    Ida,
    Iip,
    Iiq,
    Iir,
    Iiu,
    Ims,
    Voice,
}

#[derive(Clone, Debug, Default)]
pub struct Frame {
    pub ftype: FrameType,
    pub type_name: String,
    /// The error-correcting codes of the frame checked out.
    pub ok: bool,
    pub corrected: i32,
    pub sat_id: i32,
    pub beam_id: i32,
    pub has_position: bool,
    pub lat: f64,
    pub lon: f64,
    pub alt_km: f64,
    pub paged: i32,
    pub tmsis: Vec<u32>,
    pub has_time: bool,
    pub unix_time: f64,
    pub ric: i32,
    pub msg_seq: i32,
    pub block: i32,
    pub blocks: i32,
    pub msg_text: String,
    pub hex: String,
    pub lcw2: i32,
    pub lcw3: i64,
    pub lcw_ft: i32,
    pub crc_ok: bool,
    pub ida_ctr: i32,
    pub ida_len: i32,
    pub ida_cont: bool,
    pub msg_fmt: i32,
    pub msg_checksum: i32,
    pub msg_raw: String,
    pub lbfc: i64,
    pub uplink: bool,
    pub vtype: String,
}

/// bch.py: codewords of n bits, up to max_err errors corrected by a syndrome table.
pub struct Bch {
    poly: u32,
    deg: i32,
    pat: Vec<i32>,
    cnt: Vec<u8>,
}

macro_rules! bch {
    ($name:ident, $p:expr, $n:expr, $e:expr) => {
        fn $name() -> &'static Bch {
            static B: OnceLock<Bch> = OnceLock::new();
            B.get_or_init(|| Bch::new($p, $n, $e))
        }
    };
}
bch!(bch29, 29, 7, 1);
bch!(bch465, 465, 14, 2);
bch!(bch41, 41, 26, 1);
bch!(bch1897, 1897, 31, 2); // messaging
bch!(bch1207, 1207, 31, 2); // ring alert, broadcast
bch!(bch3545, 3545, 31, 2); // data (ACCH)
// de_interleave_lcw: 1-based source positions of the 46 LCW bits
const LCW_TBL: [usize; 46] = [
    40, 39, 36, 35, 32, 31, 28, 27, 24, 23, 20, 19, 16, 15, 12, 11, 8, 7, 4, 3, 41, 38, 37, 34, 33,
    30, 29, 26, 25, 22, 21, 18, 17, 14, 13, 10, 9, 6, 5, 2, 1, 46, 45, 44, 43, 42,
];

// ---- time ----
const ERA: [f64; 3] = [1_173_325_821.0, 1_399_818_235.0, 1_739_556_857.0];
const ERA_START2: f64 = 1_425_405_600.0;
const ERA_START3: f64 = 1_768_414_080.0;

// ---- classification ----
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Kind {
    None,
    Ms,
    Tl,
    Bc,
    Lw,
    Ra,
    Aq,
}

struct Lcw {
    ft: i32,
    err: i32,
    l2: u32,
    l3: u32,
    ok: bool,
}

struct Ecc {
    data: Bits,
    fixed: i32,
    cut: bool,
}

struct Gf {
    bits: i32,
    ex: Vec<i32>,
    lg: Vec<i32>,
}

// ================= pager message assembler =================
#[derive(Clone, Debug, Default)]
pub struct PagerMessage {
    pub ric: i32,
    pub seq: i32,
    pub text: String,
    /// All parts received and the checksum of the whole text matches.
    pub complete: bool,
    pub fmt: i32,
    pub time_sec: f64,
}

struct PendingMsg {
    ric: i32,
    seq: i32,
    fmt: i32,
    csum: i32,
    time: f64,
    parts: Vec<String>,
    have: Vec<bool>,
    sent: bool,
}

/// Joins the parts of pager messages.
#[derive(Default)]
pub struct MsgAssembler {
    buf: BTreeMap<(i32, i32, i32), PendingMsg>,
}

/// One paged identity of a ring alert.
#[derive(Clone, Copy, Debug)]
pub struct Page {
    pub tmsi: u32,
    pub msc_id: i32,
}

#[cfg(test)]
mod tests;

mod build_ira_raw;
mod classify;
mod decode_ms;
mod msg_assembler;

pub use build_ira_raw::*;
pub use classify::*;
use decode_ms::*;
pub use msg_assembler::*;
