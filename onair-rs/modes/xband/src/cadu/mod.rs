// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The layers above the demodulator, both directions (port of core/src/xband/xband_proto.cpp and the
//! Reed-Solomon of core/src/ccsds/ccsds_tm.cpp): the CADU (sync word, randomiser, Reed-Solomon with
//! interleave and shortening), the transfer frame header (AOS or TM), M_PDU to space packet reassembly
//! and the packer of the test signal. Layouts from SatDump's pipelines (GPL-3.0, Copyright Aang23 and
//! contributors), as the C++ has them.

use crate::link::Link;
use std::sync::LazyLock;

mod demux;
mod rs;

pub use demux::*;
pub use rs::*;

pub const ASM: u32 = 0x1ACF_FC1D;

// ------------------------------------------------------------------ GF(256) of CCSDS (x^8+x^7+x^2+x+1)
struct Gf {
    exp: [u8; 512],
    log: [u16; 256],
    to_dual: [u8; 256],
    from_dual: [u8; 256],
}

static GF: LazyLock<Gf> = LazyLock::new(|| {
    let mut g = Gf {
        exp: [0; 512],
        log: [0; 256],
        to_dual: [0; 256],
        from_dual: [0; 256],
    };
    let mut x: u32 = 1;
    for i in 0..255 {
        g.exp[i] = x as u8;
        g.log[x as usize] = i as u16;
        x <<= 1;
        if x & 0x100 != 0 {
            x ^= 0x187;
        }
    }
    for i in 255..512 {
        g.exp[i] = g.exp[i - 255];
    }
    const TAL: [u8; 8] = [0x8d, 0xef, 0xec, 0x86, 0xfa, 0x99, 0xaf, 0x7b];
    for v in 0..256usize {
        let mut d = 0u8;
        for k in 0..8 {
            if v & (1 << k) != 0 {
                d ^= TAL[7 - k];
            }
        }
        g.to_dual[v] = d;
        g.from_dual[d as usize] = v as u8;
    }
    g
});

const PRIM: usize = 11;

/// A CCSDS Reed-Solomon code: E = 8 or 16 (t = E), n <= 255 (shortened), in the dual basis or not.
#[derive(Clone, Debug)]
pub struct Rs {
    e: usize,
    n: usize,
    g: Vec<u8>,
}

/// The CADU of a link.
#[derive(Clone, Debug)]
pub struct Cadu {
    l: Link,
    rs: Option<Rs>,
    pn: Vec<u8>,
    data: usize,
}

/// The transfer frame header of a CADU (which starts at its sync word).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Header {
    pub scid: u32,
    pub vcid: u32,
    pub counter: u32,
    pub fhp: usize,
    /// Offset of the M_PDU data in the CADU.
    pub data: usize,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Packet {
    pub apid: u16,
    pub seq_flag: u8,
    pub seq: u16,
    /// The packet data field (the 6-byte primary header is not in it).
    pub data: Vec<u8>,
}

const MAX_PACKET: usize = 70_000;

/// Packets of one virtual channel across frames; a gap in the frame counter drops the packet being built.
#[derive(Clone, Debug, Default)]
pub struct Demux {
    buf: Vec<u8>,
    have: bool,
    last: Option<u32>,
    pub packets: u64,
    pub dropped: u64,
}

/// Packs packets into frames (the test signal).
#[derive(Clone, Debug)]
pub struct Mux {
    l: Link,
    scid: u32,
    vcid: u32,
    counter: u32,
    q: Vec<u8>,
    starts: Vec<usize>,
}

#[cfg(test)]
mod tests;
