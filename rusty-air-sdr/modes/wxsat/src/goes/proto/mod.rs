// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! GOES-R HRIT above the frame layer (port of core/src/goes/goes_proto.cpp, the GOES dialect).
//!
//! VCDU (892 bytes): 6-byte primary header, 2-byte M_PDU header (11-bit first header pointer), 884
//! bytes of packet zone; virtual channel 63 is fill. CP_PDUs (space packets, APID 2047 idle) carry user
//! data ending in a CRC-16. A file is the user data of the packets of one APID from a "first" to a
//! "last" segment flag: a 10-byte transport header, then the LRIT / HRIT file (primary header type 0,
//! secondary headers 1 .. 131, data field). Rice images send one scan line a packet after the header
//! packet; the segments of a full disk or mesoscale image (header 128) are put together here.

use crate::ccsds::{self, Packet, PacketDemux, RiceParams};
use std::collections::{HashMap, VecDeque};

mod assembler;
mod mux;
mod parse_headers;

pub use parse_headers::*;

pub const VCDU_BYTES: usize = 892;
pub const ZONE_BYTES: usize = 884;
pub const FILL_VCID: usize = 63;
pub const IDLE_APID: u16 = 2047;
pub const TP_HEADER: usize = 10;
/// Pictures larger than this (pixels) are not kept.
const MAX_PIXELS: usize = 6000 * 6000;
/// All kept pictures together.
const PIXEL_BUDGET: usize = 80_000_000;
/// A file larger than this is cut off (marked with errors).
const MAX_FILE: usize = 48 << 20;
const MAX_PRODUCTS: usize = 40;

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Headers {
    pub file_type: i32,
    pub header_length: u32,
    pub data_bits: u64,
    pub has_image: bool,
    pub bpp: i32,
    pub columns: i32,
    pub lines: i32,
    pub compression: i32,
    pub has_nav: bool,
    pub projection: String,
    pub cfac: i32,
    pub lfac: i32,
    pub coff: i32,
    pub loff: i32,
    pub annotation: String,
    pub has_time: bool,
    pub days: i32,
    pub ms_of_day: u32,
    pub ancillary: String,
    pub header_text: String,
    pub has_seg: bool,
    pub image_id: i32,
    pub seg_seq: i32,
    pub start_col: i32,
    pub start_line: i32,
    pub max_seg: i32,
    pub max_col: i32,
    pub max_row: i32,
    pub has_noaa: bool,
    pub product_id: i32,
    pub sub_id: i32,
    pub parameter: i32,
    pub noaa_compression: i32,
    pub has_rice: bool,
    pub rice_flags: i32,
    pub rice_ppb: i32,
    pub rice_lines: i32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    FullDisk,
    Meso,
    Conus,
    Image,
    Emwin,
    Admin,
    Dcs,
    Text,
    Other,
}

/// A product: a picture being put together, or a text / data file.
#[derive(Clone, Debug)]
pub struct Product {
    pub id: u64,
    pub kind: Kind,
    pub vcid: usize,
    pub apid: u16,
    pub hdr: Headers,
    pub name: String,
    /// Grey picture (8 bit), `w` x `h`; rows not received stay 0.
    pub w: usize,
    pub h: usize,
    pub pix: Vec<u8>,
    pub row_done: Vec<bool>,
    pub rows_done: usize,
    pub segs_done: i32,
    pub segs_total: i32,
    /// Other products: the data field; `text` the text to show (ZIP unpacked).
    pub data: Vec<u8>,
    pub text: String,
    pub inner_name: String,
    pub complete: bool,
    pub errors: bool,
    pub bytes: u64,
    /// Changed since last shown.
    pub dirty: bool,
}

#[derive(Default)]
struct FileState {
    active: bool,
    file: Vec<u8>,
    h: Headers,
    headers_done: bool,
    rice: bool,
    raw_image: bool,
    errors: bool,
    raw_stop: bool,
    last_seq: u16,
    line: i32,
    rows_written: usize,
    prod: Option<u64>,
}

/// Corrected VCDUs in, products out.
pub struct Assembler {
    demux: Vec<PacketDemux>,
    files: HashMap<(usize, u16), FileState>,
    images: HashMap<(usize, i32), u64>,
    products: VecDeque<Product>,
    next_id: u64,
    /// Products finished since the caller last took them (ids).
    pub finished: Vec<u64>,
    pub vcdus: u64,
    pub fill_vcdus: u64,
    pub packets: u64,
    pub crc_errors: u64,
    pub files_done: u64,
    pub file_errors: u64,
    pub scid: Option<u32>,
}

/// A file split into packets: the transport header and LRIT headers, then the data chunks.
pub struct FileOut {
    pub apid: u16,
    pub chunks: Vec<Vec<u8>>,
}

/// Builds the packet stream of the virtual channels into VCDUs (the test signal).
pub struct Mux {
    scid: u32,
    q: Vec<Vec<u8>>,
    starts: Vec<Vec<usize>>,
    counter: Vec<u32>,
    seq: HashMap<u16, u16>,
    order: VecDeque<usize>,
    fill_counter: u32,
}

#[cfg(test)]
mod tests;
