// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! LRIT / HRIT (xRIT) above the frame layer (port of core/src/goes/goes_proto.cpp, copied from the
//! wxsat crate's GOES port and widened to the GK-2A dialect, other packet zone sizes and whole-file
//! output for FengYun-4).
//!
//! GOES dialect (Elektro-L uses it too): VCDU (892 bytes): 6-byte primary header, 2-byte M_PDU header (11-bit first header pointer), 884
//! bytes of packet zone; virtual channel 63 is fill. CP_PDUs (space packets, APID 2047 idle) carry user
//! data ending in a CRC-16. A file is the user data of the packets of one APID from a "first" to a
//! "last" segment flag: a 10-byte transport header, then the LRIT / HRIT file (primary header type 0,
//! secondary headers 1 .. 131, data field). Rice images send one scan line a packet after the header
//! packet; the segments of a full disk or mesoscale image (header 128) are put together here.
//!
//! GK-2A dialect: header 7 is the DES key number (non-zero: the data field is encrypted), header 128
//! is a short segment record (sequence, count, first line), header 131 the observation time. A picture
//! segment is a JPEG 2000 codestream; the segments of a picture share their file name up to the last
//! `_`. Encrypted segments wait (bounded) until a key file with their key is loaded.

use crate::ccsds::{self, Packet, PacketDemux, RiceParams};
use crate::des::Des;
use std::collections::{HashMap, VecDeque};

mod add_product;
mod packet;
mod parse_headers;

pub use parse_headers::*;

/// Packet zone of a GOES / Elektro / GK-2A VCDU (VCDU 892 bytes).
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
    /// GK-2A: the DES key number (0: not encrypted).
    pub key_no: i32,
    /// GK-2A: observation time text (header 131).
    pub obs_time: String,
}

/// The header layout of a downlink.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Dialect {
    #[default]
    Goes,
    Gk2a,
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

/// GK-2A channel names (the index is the channel number of the file names and of the APIDs).
pub const GK2A_CHANNELS: [&str; 16] = [
    "VI004", "VI005", "VI006", "VI008", "NR013", "NR016", "SW038", "WV063", "WV069", "WV073",
    "IR087", "IR096", "IR105", "IR112", "IR123", "IR133",
];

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
    /// GK-2A: the key number, segments waiting for their key, and a note ("encrypted, key not loaded").
    pub key_no: i32,
    pub segs_locked: i32,
    pub note: String,
    /// Segment numbers that arrived (a repeated one starts the next picture).
    pub segs_seen: Vec<i32>,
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

/// A GK-2A picture segment waiting for its key.
struct Job {
    prod: u64,
    h: Headers,
    data: Vec<u8>,
}

/// At most this many encrypted segments wait for a key (as in the C++).
const MAX_WAITING: usize = 96;

/// A whole file of the raw mode (FY-4): the file, its virtual channel and APID, whether data were lost.
pub struct RawFile {
    pub file: Vec<u8>,
    pub vcid: usize,
    pub apid: u16,
    pub errors: bool,
}

/// Corrected VCDUs in, products out.
pub struct Assembler {
    zone: usize,
    dialect: Dialect,
    /// Whole files only (FY-4: their headers are read by the caller), no products here.
    raw: bool,
    check_crc: bool,
    demux: Vec<PacketDemux>,
    files: HashMap<(usize, u16), FileState>,
    images: HashMap<(usize, String), u64>,
    products: VecDeque<Product>,
    next_id: u64,
    keys: HashMap<u16, [u8; 8]>,
    waiting: Vec<Job>,
    /// Products finished since the caller last took them (ids).
    pub finished: Vec<u64>,
    /// Raw mode: files finished since the caller last took them.
    pub raw_files: Vec<RawFile>,
    pub vcdus: u64,
    pub fill_vcdus: u64,
    pub vcdu_gaps: u64,
    pub packets: u64,
    pub crc_errors: u64,
    pub files_done: u64,
    pub file_errors: u64,
    pub scid: Option<u32>,
    pub per_vcid: [u64; 64],
}

/// A file split into packets: the transport header and LRIT headers, then the data chunks.
pub struct FileOut {
    pub apid: u16,
    pub chunks: Vec<Vec<u8>>,
}

/// Builds the packet stream of the virtual channels into VCDUs (the test signal).
pub struct Mux {
    scid: u32,
    zone: usize,
    q: Vec<Vec<u8>>,
    starts: Vec<Vec<usize>>,
    counter: Vec<u32>,
    seq: HashMap<u16, u16>,
    order: VecDeque<usize>,
    fill_counter: u32,
}

#[cfg(test)]
mod tests;
