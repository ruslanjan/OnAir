// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CCSDS pieces, copied from the wxsat crate (modes/wxsat/src/ccsds.rs; port of core/src/meteor/meteor_proto.cpp's
//! frame layer, core/src/hrpt/hrpt_proto.cpp's Viterbi and core/src/ccsds/ccsds_rice.cpp), with the Rice coder's
//! plain CCSDS 121 bit stream (no byte alignment between reference sample intervals, as VIIRS sends it) added:
//! the randomiser, Reed-Solomon (255,223) in the dual or the conventional basis, the K = 7 r = 1/2
//! convolutional code and a soft Viterbi decoder, a bit deframer, CRC-16, space packets across
//! M_PDU zones (both directions) and the CCSDS 121 Rice coder.

use std::sync::LazyLock;

mod deframer;
mod rice_encode;
mod rs_decode_conv;

pub use deframer::*;
pub use rice_encode::*;
pub use rs_decode_conv::*;

pub const ASM: u32 = 0x1ACF_FC1D;
pub const POLY_A: u32 = 0x4F;
pub const POLY_B: u32 = 0x6D;

// ------------------------------------------------------------------ PN
static PN: LazyLock<Vec<u8>> = LazyLock::new(|| {
    let mut v = vec![0u8; 1275];
    let mut sr: u32 = 0xFF;
    for byte in v.iter_mut() {
        let mut b = 0u32;
        for _ in 0..8 {
            b = b << 1 | (sr & 1);
            let fb = (sr ^ sr >> 3 ^ sr >> 5 ^ sr >> 7) & 1;
            sr = sr >> 1 | fb << 7;
        }
        *byte = b as u8;
    }
    v
});

// ------------------------------------------------------------------ Reed-Solomon
struct Gf {
    exp: [u8; 512],
    log: [i32; 256],
    tal: [u8; 256],
    tal1: [u8; 256],
    gpoly: [u8; 33],
}

static GF: LazyLock<Gf> = LazyLock::new(|| {
    let mut g = Gf {
        exp: [0; 512],
        log: [0; 256],
        tal: [0; 256],
        tal1: [0; 256],
        gpoly: [0; 33],
    };
    let mut x: u32 = 1;
    for i in 0..255 {
        g.exp[i] = x as u8;
        g.log[x as usize] = i as i32;
        x <<= 1;
        if x & 0x100 != 0 {
            x ^= 0x187;
        }
    }
    for i in 255..512 {
        g.exp[i] = g.exp[i - 255];
    }
    g.log[0] = -1;
    const T: [u8; 8] = [0x8d, 0xef, 0xec, 0x86, 0xfa, 0x99, 0xaf, 0x7b];
    for i in 0..256usize {
        let mut v = 0u8;
        for (k, t) in (0..8).zip(T.iter().rev()) {
            if i & (1 << k) != 0 {
                v ^= t;
            }
        }
        g.tal[i] = v;
        g.tal1[v as usize] = i as u8;
    }
    let mut gpoly = [0u8; 33];
    gpoly[0] = 1;
    for i in 0..32 {
        let r = g.exp[(11 * (112 + i)) % 255];
        let mut ng = [0u8; 33];
        for k in 0..=i {
            ng[k] ^= gpoly[k];
            ng[k + 1] ^= g.mul(gpoly[k], r);
        }
        gpoly = ng;
    }
    g.gpoly = gpoly;
    g
});

// ------------------------------------------------------------------ convolutional code
/// K = 7, r = 1/2 (171, 133 octal); `invert_b` sends the second output inverted (the CCSDS way).
#[derive(Clone, Debug, Default)]
pub struct ConvEncoder {
    sr: u32,
    pub invert_b: bool,
}

struct Branch {
    a: [i8; 128],
    b: [i8; 128],
    se_a: [i16; 32],
    se_b: [i16; 32],
    so_a: [i16; 32],
    so_b: [i16; 32],
}
static BRANCH: LazyLock<Branch> = LazyLock::new(|| {
    let mut br = Branch {
        a: [0; 128],
        b: [0; 128],
        se_a: [0; 32],
        se_b: [0; 32],
        so_a: [0; 32],
        so_b: [0; 32],
    };
    for r in 0..128u32 {
        br.a[r as usize] = if parity(r & POLY_A) == 1 { 1 } else { -1 };
        br.b[r as usize] = if parity(r & POLY_B) == 1 { 1 } else { -1 };
    }
    for j in 0..32 {
        br.se_a[j] = br.a[2 * j] as i16;
        br.se_b[j] = br.b[2 * j] as i16;
        br.so_a[j] = br.a[2 * j + 1] as i16;
        br.so_b[j] = br.b[2 * j + 1] as i16;
    }
    br
});

const TB: usize = 96;
const EMIT: usize = 64;

/// Soft-decision Viterbi for the K = 7 code (no inverted output: the caller negates b for CCSDS),
/// continuous, traceback 96. Soft values > 0 are a 1.
#[derive(Clone, Debug)]
pub struct Viterbi {
    m: [i16; 64],
    dec: Vec<u64>,
    out: Vec<u8>,
    tb: Vec<u8>,
}

// ------------------------------------------------------------------ deframer
/// Bits -> fixed length frames with a sync word of up to 64 bits, either polarity. A frame starts with
/// the sync word and has `frame_bits` bits, MSB first.
#[derive(Clone, Debug, Default)]
pub struct Deframer {
    sync: u64,
    mask: u64,
    sr: u64,
    sync_bits: usize,
    frame_bits: usize,
    tol_acq: u32,
    tol_track: u32,
    allow_inv: bool,
    lock: bool,
    inv: bool,
    pos: usize,
    misses: u32,
    frame: Vec<u8>,
    pub hits: u64,
    confirm: bool,
    confirmed: bool,
}

// ------------------------------------------------------------------ space packets
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Packet {
    pub apid: u16,
    pub seq_flag: u8,
    pub seq: u16,
    pub data: Vec<u8>,
}

/// Reassembles space packets across the packet zones of one virtual channel; a gap in the frame
/// counter drops the packet being built. At most `max_len` bytes a packet.
#[derive(Clone, Debug)]
pub struct PacketDemux {
    buf: Vec<u8>,
    have: bool,
    last: Option<u32>,
    pub packets: u64,
    pub dropped: u64,
    /// Idle packets (APID 2047) are passed on too.
    pub keep_idle: bool,
    /// Packets with a non-zero version field are taken as garbage.
    pub strict_version: bool,
}

const MAX_PACKET: usize = 70_000;

/// Packs packets into zones of `zone` bytes (the test signals).
#[derive(Clone, Debug, Default)]
pub struct PacketMux {
    q: Vec<u8>,
    starts: Vec<usize>,
    pub zone: usize,
}

// ------------------------------------------------------------------ Rice (CCSDS 121)
pub const SZ_ALLOW_K13: i32 = 1;
pub const SZ_MSB: i32 = 16;
pub const SZ_NN: i32 = 32;
const ROS: usize = 5;
const SEGMENT: usize = 64;
const SE_MAX: u32 = 90;

#[derive(Clone, Debug)]
pub struct RiceParams {
    pub bits_per_sample: u32,
    pub block_size: usize,
    pub rsi_blocks: usize,
    pub preprocess: bool,
    /// Every reference sample interval starts on a byte boundary (SZIP); false: the plain CCSDS 121 stream (VIIRS).
    pub byte_align_rsi: bool,
}

struct BitRd<'a> {
    p: &'a [u8],
    pos: usize,
    bad: bool,
}

#[derive(Default)]
struct BitWr {
    out: Vec<u8>,
    fill: u32,
}

#[cfg(test)]
mod tests;
