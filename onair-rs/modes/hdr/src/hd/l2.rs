// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// The decoding logic is adapted from nrsc5 (GPL-3.0, Theori, Clayton Smith and contributors, https://github.com/theori-io/nrsc5): the
// transfer frame and PDU parsing from src/frame.c, the SIS messages from src/pids.c, the ID3, SIG and LOT handling from src/output.c.
// Port of `core/src/hdr/hdr_l2.cpp`, `hdr_l2_aas.cpp` and the decoder half of `hdr_l2_enc.cpp`.

//! HD Radio Layer 2 and above, without the audio codec: the transfer frame header (PCI), the audio PDU headers and their packet
//! locators, the HDLC-framed AAS packets (program service data, the station information guide, large objects), the fixed data
//! subchannels, and the station information service (SIS) of the PIDS channel. The audio packets are HDC, a patented codec that is not
//! decoded: they are counted (good and bad CRC) and their bit rate measured.

use super::fec::*;
use std::collections::BTreeMap;

// ---- PCI code words (nrsc5 frame.c)
pub const PCI_AUDIO: u32 = 0x38D8D3;
pub const PCI_AUDIO_OPP: u32 = 0xCE3634;
pub const PCI_AUDIO_FIXED: u32 = 0xE3634C;
pub const PCI_AUDIO_FIXED_OPP: u32 = 0x8D8D33;
pub const PCI_FIXED: u32 = 0x3634CE;

// ---- MIME hashes (nrsc5 nrsc5.h)
pub const MIME_PRIMARY_IMAGE: u32 = 0xBE4B7536;
pub const MIME_STATION_LOGO: u32 = 0xD9C72536;
pub const MIME_HDC: u32 = 0x4DC66C5A;
pub const MIME_TEXT: u32 = 0xBB492AAC;
pub const MIME_JPEG: u32 = 0x1E653E9C;
pub const MIME_PNG: u32 = 0x4F328CA0;
pub const MIME_TTN_TRAFFIC: u32 = 0xFF8422D7;
pub const MIME_TTN_WEATHER: u32 = 0xEF042E96;
/// Limits of one received file (fragments, bytes).
pub const LOT_MAX_FRAGS: usize = 2048;
pub const LOT_MAX_BYTES: u32 = 1 << 20;
const MAX_LOTS: usize = 24;

/// The 5-bit character set of the short station name.
pub const CHARS5: &[u8; 32] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZ ?-*$ ";

/// Size of a packet locator by codec mode and stream.
pub fn loc_bits(codec: i32, stream: i32) -> usize {
    match codec {
        1..=3 => {
            if stream == 0 {
                12
            } else {
                16
            }
        }
        10 | 13 => 12,
        _ => 16,
    }
}

pub fn mime_name(m: u32) -> &'static str {
    match m {
        MIME_PRIMARY_IMAGE => "album art (primary image)",
        MIME_STATION_LOGO => "station logo",
        MIME_HDC => "HDC audio",
        MIME_TEXT => "text",
        MIME_JPEG => "JPEG",
        MIME_PNG => "PNG",
        0x2D42AC3E => "NAVTEQ traffic",
        0x82F03DFC => "HERE TPEG traffic",
        0xB7F03DFC => "HERE traffic images",
        0xEECB55B6 => "HD TMC traffic",
        0xB39EBEB2 | 0x4EB03469 | 0x52103469 => "TTN TPEG traffic",
        MIME_TTN_TRAFFIC => "TTN traffic",
        MIME_TTN_WEATHER => "TTN weather",
        _ => "",
    }
}

pub fn program_type_name(t: i32) -> &'static str {
    const NAMES: [&str; 32] = [
        "None",
        "News",
        "Information",
        "Sports",
        "Talk",
        "Rock",
        "Classic rock",
        "Adult hits",
        "Soft rock",
        "Top 40",
        "Country",
        "Oldies",
        "Soft",
        "Nostalgia",
        "Jazz",
        "Classical",
        "Rhythm and blues",
        "Soft rhythm and blues",
        "Foreign language",
        "Religious music",
        "Religious talk",
        "Personality",
        "Public",
        "College",
        "Spanish talk",
        "Spanish music",
        "Hip hop",
        "",
        "",
        "Weather",
        "Emergency test",
        "Emergency",
    ];
    match t {
        0..=31 => NAMES[t as usize],
        65 => "Traffic",
        76 => "Special reading services",
        _ => "",
    }
}

pub fn data_type_name(t: i32) -> &'static str {
    match t {
        0 => "non-specific",
        1 => "News",
        3 => "Sports",
        29 => "Weather",
        31 => "Emergency",
        65 => "Traffic",
        66 => "Image maps",
        80 => "Text",
        256 => "Advertising",
        257 => "Financial",
        258 => "Stock ticker",
        259 => "Navigation",
        260 => "Program guide",
        261 => "Audio",
        262 => "Private data network",
        263 => "Service maintenance",
        264 => "HD Radio system services",
        265 => "Audio-related data",
        511 => "Special tests",
        _ => "",
    }
}

// ---------------------------------------------------------------- transfer frame geometry (nrsc5 frame.c frame_push())

#[derive(Debug, Clone, Copy)]
pub struct FrameGeom {
    pub len: usize,
    pub start: usize,
    pub offset: usize,
    pub pci_len: usize,
}

pub fn frame_geom(len: usize) -> Option<FrameGeom> {
    let g = |start, offset, pci_len| {
        Some(FrameGeom {
            len,
            start,
            offset,
            pci_len,
        })
    };
    match len {
        146_176 => g(146_176 - 30_000, 1248, 24),
        4608 => g(120, 184, 24),
        2304 => g(120, 88, 24),
        3750 => g(120, 160, 22),
        24_000 => g(120, 992, 24),
        30_000 => g(120, 1240, 24),
        _ => None,
    }
}

/// Bytes of the PDU in a transfer frame of that many bits.
pub fn pdu_bytes(len: usize) -> usize {
    frame_geom(len).map_or(0, |g| (len - g.pci_len) / 8)
}

/// The bit of the L1 stream that carries bit i of the frame (the bytes are sent least significant bit first).
fn l1_index(i: usize, len: usize) -> usize {
    let bs = (i >> 3) << 3;
    let bl = 8.min(len - bs);
    bs + bl - 1 - (i & 7)
}

fn is_pci_bit(g: &FrameGeom, i: usize, h: usize) -> bool {
    i >= g.start && (i - g.start).is_multiple_of(g.offset) && h < g.pci_len
}

/// PDU bytes + PCI -> the transfer frame bits in L1 order (before the scrambler).
pub fn pack_transfer(pdu: &[u8], pci: u32, len: usize, bits: &mut [u8]) {
    let Some(g) = frame_geom(len) else { return };
    if bits.len() < len {
        return;
    }
    let (mut h, mut bit) = (0usize, 0usize);
    for i in 0..len {
        let v = if is_pci_bit(&g, i, h) {
            h += 1;
            ((pci >> (23 - (h - 1))) & 1) as u8
        } else {
            let v = pdu.get(bit / 8).map_or(0, |b| (b >> (7 - (bit & 7))) & 1);
            bit += 1;
            v
        };
        bits[l1_index(i, len)] = v;
    }
}

/// L1 bits -> PDU bytes and the received PCI word (24 bits, the missing low bits zero in AM P1).
pub fn unpack_transfer(bits: &[u8], pdu: &mut Vec<u8>) -> Option<u32> {
    let len = bits.len();
    let g = frame_geom(len)?;
    pdu.clear();
    pdu.reserve(len / 8);
    let (mut h, mut j, mut val, mut pci) = (0usize, 0, 0u32, 0u32);
    for i in 0..len {
        let b = (bits[l1_index(i, len)] & 1) as u32;
        if is_pci_bit(&g, i, h) {
            pci |= b << (23 - h);
            h += 1;
        } else {
            val |= b << (7 - j);
            j += 1;
            if j == 8 {
                pdu.push(val as u8);
                val = 0;
                j = 0;
            }
        }
    }
    Some(pci)
}

/// The nearest code word (within 4 bit errors) and the errors.
pub fn match_pci(pci: u32, pci_len: usize) -> Option<(u32, u32)> {
    const CW: [u32; 8] = [
        PCI_AUDIO,
        PCI_AUDIO_OPP,
        PCI_AUDIO_FIXED,
        PCI_AUDIO_FIXED_OPP,
        PCI_FIXED,
        0x8D338D,
        0xD8D338,
        0x634CE3,
    ];
    CW.iter().find_map(|&c| {
        let s = ((pci ^ c) >> (24 - pci_len)).count_ones();
        (s <= 4).then_some((c, s))
    })
}

// ---------------------------------------------------------------- what the decoder reports

/// One audio program: HD1 (number 0) to HD8.
#[derive(Debug, Clone, PartialEq)]
pub struct HdrProgram {
    pub number: i32,
    pub name: String,
    pub ptype: i32,
    pub access: i32,
    pub codec_mode: i32,
    pub blend: i32,
    pub sound_exp: i32,
    pub kbps: f64,
    pub packets_ok: u64,
    pub packets_bad: u64,
    pub in_sis: bool,
    pub in_sig: bool,
    pub on_air: bool,
    pub psd_count: u64,
    pub title: String,
    pub artist: String,
    pub album: String,
    pub genre: String,
    pub comment: String,
    pub ufid: String,
    pub com_price: String,
    pub com_seller: String,
    pub com_desc: String,
    pub com_url: String,
    pub com_valid: String,
    pub xhdr_lot: i32,
    pub xhdr_mime: u32,
    pub logo_port: i32,
    pub art_port: i32,
}

impl HdrProgram {
    fn new(number: i32) -> Self {
        HdrProgram {
            number,
            name: String::new(),
            ptype: -1,
            access: 0,
            codec_mode: -1,
            blend: -1,
            sound_exp: -1,
            kbps: 0.0,
            packets_ok: 0,
            packets_bad: 0,
            in_sis: false,
            in_sig: false,
            on_air: false,
            psd_count: 0,
            title: String::new(),
            artist: String::new(),
            album: String::new(),
            genre: String::new(),
            comment: String::new(),
            ufid: String::new(),
            com_price: String::new(),
            com_seller: String::new(),
            com_desc: String::new(),
            com_url: String::new(),
            com_valid: String::new(),
            xhdr_lot: -1,
            xhdr_mime: 0,
            logo_port: -1,
            art_port: -1,
        }
    }
}

/// A data service: from the SIG (with port and transport) or from the SIS data service descriptors.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct HdrDataService {
    pub from_sig: bool,
    pub service: i32,
    pub name: String,
    pub program: i32,
    pub port: i32,
    pub aas_type: i32,
    pub mime: u32,
    pub sd_type: i32,
    pub sis_mime: i32,
    pub packets: u64,
    pub bytes: u64,
}

/// A large object (LOT) file seen on a port.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct HdrLotInfo {
    pub port: i32,
    pub lot: i32,
    pub name: String,
    pub mime: u32,
    pub size: u32,
    pub have: u32,
    pub complete: bool,
    pub version: u64,
    pub expires: String,
    pub time_sec: f64,
}

/// The station as decoded so far.
#[derive(Debug, Clone, Default)]
pub struct L2View {
    pub call_sign: String,
    pub station_name: String,
    pub long_name: String,
    pub slogan: String,
    pub message: String,
    pub alert: String,
    pub country: String,
    pub facility_id: i32,
    pub location: Option<(f64, f64, i32)>,
    pub programs: Vec<HdrProgram>,
    pub data_services: Vec<HdrDataService>,
    pub lots: Vec<HdrLotInfo>,
    pub lot_version: u64,
    pub pids_ok: u64,
    pub pids_bad: u64,
    pub pdus: u64,
    pub aas_ok: u64,
    pub aas_bad: u64,
    pub psd_seen: bool,
    pub data_seen: bool,
    pub data_valid: bool,
}

// ---------------------------------------------------------------- text helpers

pub fn latin1(p: &[u8]) -> String {
    p.iter()
        .take_while(|&&c| c != 0)
        .map(|&c| c as char)
        .collect()
}

fn ucs2(p: &[u8]) -> String {
    let (le, start) = match p {
        [0xFF, 0xFE, ..] => (true, 2),
        [0xFE, 0xFF, ..] => (false, 2),
        _ => (true, 0),
    };
    let mut s = String::new();
    for c in p[start..].chunks_exact(2) {
        let v = if le {
            c[0] as u32 | (c[1] as u32) << 8
        } else {
            (c[0] as u32) << 8 | c[1] as u32
        };
        if v == 0 {
            break;
        }
        s.push(char::from_u32(v).unwrap_or('\u{FFFD}'));
    }
    s
}

fn text_enc(enc: i32, p: &[u8]) -> String {
    if enc == 1 { ucs2(p) } else { latin1(p) }
}

fn cstr_len(s: &[u8], max: usize) -> usize {
    s.iter().take(max).take_while(|&&c| c != 0).count()
}

fn get_bits(bits: &[u8], off: &mut usize, n: usize) -> u32 {
    let mut r = 0u32;
    for _ in 0..n {
        r = (r << 1) | (bits.get(*off).copied().unwrap_or(0) & 1) as u32;
        *off += 1;
    }
    r
}

fn get_signed(bits: &[u8], off: &mut usize, n: usize) -> i32 {
    let r = get_bits(bits, off, n) as i32;
    if r & (1 << (n - 1)) != 0 {
        r - (1 << n)
    } else {
        r
    }
}

/// nrsc5 pids.c crc7() over the alert text.
fn crc7(a: &[u8]) -> i32 {
    let poly = 0x09u8;
    let mut reg = 0x42u8;
    for bi in (0..a.len()).rev() {
        for b in (0..=6).rev() {
            let mut bit = (a[bi] >> b) & 1;
            if b == 0 && bi > 0 {
                bit ^= a[bi - 1] >> 7;
            }
            reg <<= 1;
            reg ^= bit;
            if reg & 0x80 != 0 {
                reg ^= 0x80 | poly;
            }
        }
    }
    for _ in 0..7 {
        reg <<= 1;
        if reg & 0x80 != 0 {
            reg ^= 0x80 | poly;
        }
    }
    reg as i32
}

fn unescape(d: &mut Vec<u8>) -> usize {
    let mut o = 0;
    let mut i = 0;
    while i < d.len() {
        if d[i] == 0x7D && i + 1 < d.len() {
            i += 1;
            d[o] = d[i] | 0x20;
        } else {
            d[o] = d[i];
        }
        o += 1;
        i += 1;
    }
    d.truncate(o);
    o
}

// ---------------------------------------------------------------- decoder state

#[derive(Clone, Copy)]
struct Asd {
    access: i32,
    ptype: i32,
    sound: i32,
}

#[derive(Clone, Copy, PartialEq)]
struct Dsd {
    access: i32,
    dtype: i32,
    mime: i32,
}

struct Sis {
    country: String,
    facility: i32,
    short_name: String,
    long_name: [u8; 57],
    long_have: [bool; 8],
    long_seq: i32,
    long_done: bool,
    lat: f64,
    lon: f64,
    alt: i32,
    msg: [u8; 264],
    msg_have: [bool; 32],
    msg_seq: i32,
    msg_len: i32,
    msg_enc: i32,
    msg_ck: i32,
    msg_done: bool,
    uname: [u8; 16],
    uname_have: [bool; 16],
    uname_len: i32,
    uname_enc: i32,
    uname_append: i32,
    uname_done: bool,
    slogan: [u8; 128],
    slogan_have: [bool; 16],
    slogan_len: i32,
    slogan_enc: i32,
    slogan_done: bool,
    alert: [u8; 512],
    alert_have: [bool; 64],
    alert_seq: i32,
    alert_len: i32,
    alert_enc: i32,
    alert_crc: i32,
    alert_cnt: i32,
    alert_done: bool,
    alert_timeout: i32,
    asd: [Asd; 64],
    dsd: Vec<Dsd>,
}

impl Sis {
    fn new() -> Self {
        Sis {
            country: String::new(),
            facility: -1,
            short_name: String::new(),
            long_name: [0; 57],
            long_have: [false; 8],
            long_seq: -1,
            long_done: false,
            lat: f64::NAN,
            lon: f64::NAN,
            alt: 0,
            msg: [0; 264],
            msg_have: [false; 32],
            msg_seq: -1,
            msg_len: 0,
            msg_enc: 0,
            msg_ck: 0,
            msg_done: false,
            uname: [0; 16],
            uname_have: [false; 16],
            uname_len: -1,
            uname_enc: 0,
            uname_append: 0,
            uname_done: false,
            slogan: [0; 128],
            slogan_have: [false; 16],
            slogan_len: -1,
            slogan_enc: 0,
            slogan_done: false,
            alert: [0; 512],
            alert_have: [false; 64],
            alert_seq: -1,
            alert_len: -1,
            alert_enc: 0,
            alert_crc: 0,
            alert_cnt: 0,
            alert_done: false,
            alert_timeout: 0,
            asd: [Asd {
                access: -1,
                ptype: -1,
                sound: -1,
            }; 64],
            dsd: Vec::new(),
        }
    }
}

struct Prog {
    p: HdrProgram,
    psd: Vec<u8>,
    psd_open: bool,
    rate: [f64; 3],
    rate_init: [bool; 3],
    bytes_now: [u64; 3],
}

#[derive(Default)]
struct Sub {
    length: usize,
    blocks: Vec<u8>,
    acc: Vec<u8>,
    open: bool,
}

#[derive(Default)]
struct Fixed {
    sync_width: usize,
    sync_count: i32,
    ccc: Vec<u8>,
    ccc_open: bool,
    ready: bool,
    sub: [Sub; 4],
}

/// A component of a SIG service.
#[derive(Debug, Clone, PartialEq)]
pub struct SigComp {
    pub audio: bool,
    pub id: i32,
    pub port: i32,
    pub ctype: i32,
    pub mime: u32,
    pub sd_type: i32,
}

/// A service of the station information guide.
#[derive(Debug, Clone, PartialEq)]
pub struct SigService {
    pub audio: bool,
    pub number: i32,
    pub name: String,
    pub comps: Vec<SigComp>,
}

struct Lot {
    info: HdrLotInfo,
    frags: Vec<Vec<u8>>,
    stored: usize,
    bytes: Vec<u8>,
}

/// What happened, for the receiver to report.
#[derive(Debug, Clone, PartialEq)]
pub enum L2Event {
    Log(String),
    /// A program's PSD (ID3) tag changed: the program number.
    Psd(i32),
    /// A LOT file completed: port, lot id.
    LotDone(i32, i32),
    Alert,
    Sig,
}

enum HdlcKind {
    Psd,
    Sub,
    Ccc,
}

/// The decoder of everything above L1.
pub struct L2Decoder {
    now: f64,
    sis: Box<Sis>,
    progs: BTreeMap<i32, Prog>,
    sig_services: Vec<SigService>,
    sig_raw: Vec<u8>,
    lots: BTreeMap<(i32, i32), Lot>,
    lot_version: u64,
    port_count: BTreeMap<i32, (u64, u64)>,
    fixed: [Fixed; 3],
    pci_ok: [u64; 3],
    pci_bad: [u64; 3],
    pdus: u64,
    aas_ok: u64,
    aas_bad: u64,
    pids_ok: u64,
    pids_bad: u64,
    last_psd: f64,
    last_data: f64,
    pub events: Vec<L2Event>,
}

impl Default for L2Decoder {
    fn default() -> Self {
        Self::new()
    }
}

fn chan(c: usize) -> usize {
    c.min(2)
}

impl L2Decoder {
    pub fn new() -> Self {
        L2Decoder {
            now: 0.0,
            sis: Box::new(Sis::new()),
            progs: BTreeMap::new(),
            sig_services: Vec::new(),
            sig_raw: Vec::new(),
            lots: BTreeMap::new(),
            lot_version: 0,
            port_count: BTreeMap::new(),
            fixed: Default::default(),
            pci_ok: [0; 3],
            pci_bad: [0; 3],
            pdus: 0,
            aas_ok: 0,
            aas_bad: 0,
            pids_ok: 0,
            pids_bad: 0,
            last_psd: -1e9,
            last_data: -1e9,
            events: Vec::new(),
        }
    }

    /// Forget everything (a new station).
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// A new block sync: restart the HDLC streams and the fixed data sync, keep the station.
    pub fn reset_transport(&mut self) {
        self.fixed = Default::default();
        for p in self.progs.values_mut() {
            p.psd.clear();
            p.psd_open = false;
        }
    }

    pub fn set_time(&mut self, sec: f64) {
        self.now = sec;
    }

    pub fn pci_ok(&self, c: usize) -> u64 {
        self.pci_ok[chan(c)]
    }
    pub fn pci_bad(&self, c: usize) -> u64 {
        self.pci_bad[chan(c)]
    }

    fn say(&mut self, s: impl Into<String>) {
        if self.events.len() < 256 {
            self.events.push(L2Event::Log(s.into()));
        }
    }
    fn event(&mut self, e: L2Event) {
        if self.events.len() < 256 {
            self.events.push(e);
        }
    }

    fn prog(&mut self, n: i32) -> &mut Prog {
        self.progs.entry(n).or_insert_with(|| Prog {
            p: HdrProgram::new(n),
            psd: Vec::new(),
            psd_open: false,
            rate: [0.0; 3],
            rate_init: [false; 3],
            bytes_now: [0; 3],
        })
    }

    // ------------------------------------------------------------ PIDS / SIS (nrsc5 pids.c)

    /// A PIDS frame (80 descrambled bits in L1 order).
    pub fn push_pids(&mut self, bits: &[u8]) {
        if bits.len() < 80 {
            return;
        }
        let mut p = [0u8; 80];
        for (i, v) in p.iter_mut().enumerate() {
            *v = bits[((i >> 3) << 3) + 7 - (i & 7)] & 1;
        }
        let mut rx = 0u16;
        for &b in &p[68..80] {
            rx = (rx << 1) | b as u16;
        }
        if crc12(&p) != rx {
            self.pids_bad += 1;
            return;
        }
        self.pids_ok += 1;
        if p[0] == 0 {
            self.sis_decode(&p[1..]);
        }
    }

    fn sis_decode(&mut self, bits: &[u8]) {
        const SIZES: [i32; 16] = [
            32, 22, 58, 32, 27, 58, 27, 22, 58, 58, 27, -1, -1, -1, -1, -1,
        ];
        let payloads = bits[0] as usize + 1;
        let mut off = 1usize;
        if self.sis.alert_done {
            self.sis.alert_timeout += 1;
        }
        for _ in 0..payloads {
            if off > 59 {
                break;
            }
            let id = get_bits(bits, &mut off, 4) as usize;
            let sz = SIZES[id];
            if sz < 0 || off as i32 > 63 - sz {
                break;
            }
            let b = &bits[off..(off + sz as usize).min(bits.len())];
            self.sis_message(id, b);
            off += sz as usize;
        }
        let s = &mut self.sis;
        if s.alert_done && s.alert_timeout >= 16 {
            s.alert_done = false;
            s.alert_seq = -1;
            s.alert_len = -1;
            s.alert_have = [false; 64];
        }
    }

    fn sis_message(&mut self, id: usize, b: &[u8]) {
        let mut o = 0usize;
        let mut log: Option<String> = None;
        let mut alert = false;
        let s = &mut *self.sis;
        let c5 = |v: u32| CHARS5[(v & 31) as usize] as char;
        match id {
            0 => {
                let mut cc = String::new();
                cc.push(c5(get_bits(b, &mut o, 5)));
                cc.push(c5(get_bits(b, &mut o, 5)));
                o += 3;
                let fac = get_bits(b, &mut o, 19) as i32;
                s.country = cc;
                s.facility = fac;
            }
            1 => {
                let mut n: String = (0..4).map(|_| c5(get_bits(b, &mut o, 5))).collect();
                while n.ends_with(' ') {
                    n.pop();
                }
                if b.get(o) == Some(&0) && b.get(o + 1) == Some(&1) {
                    n.push_str("-FM");
                }
                if n != s.short_name {
                    log = Some(format!("HD Radio: call sign {n}"));
                    s.short_name = n;
                }
            }
            2 => {
                let last = get_bits(b, &mut o, 3) as usize;
                let cur = get_bits(b, &mut o, 3) as usize;
                let mut t = 55;
                let seq = get_bits(b, &mut t, 3) as i32;
                if seq != s.long_seq {
                    s.long_name = [0; 57];
                    s.long_have = [false; 8];
                    s.long_seq = seq;
                    s.long_done = false;
                }
                for j in 0..7 {
                    s.long_name[cur * 7 + j] = get_bits(b, &mut o, 7) as u8;
                }
                s.long_have[cur] = true;
                if !s.long_done && s.long_have[..=last].iter().all(|&h| h) {
                    s.long_done = true;
                }
            }
            4 => {
                let first = b.first().copied().unwrap_or(0);
                o += 1;
                if first != 0 {
                    s.lat = get_signed(b, &mut o, 22) as f64 / 8192.0;
                    s.alt = (s.alt & 0x0F0) | ((get_bits(b, &mut o, 4) as i32) << 8);
                } else {
                    s.lon = get_signed(b, &mut o, 22) as f64 / 8192.0;
                    s.alt = (s.alt & 0xF00) | ((get_bits(b, &mut o, 4) as i32) << 4);
                }
            }
            5 => {
                let cur = get_bits(b, &mut o, 5) as usize;
                let seq = get_bits(b, &mut o, 2) as i32;
                if cur == 0 {
                    if seq != s.msg_seq {
                        s.msg = [0; 264];
                        s.msg_have = [false; 32];
                        s.msg_seq = seq;
                        s.msg_done = false;
                    }
                    o += 1;
                    s.msg_enc = get_bits(b, &mut o, 3) as i32;
                    s.msg_len = get_bits(b, &mut o, 8) as i32;
                    s.msg_ck = get_bits(b, &mut o, 7) as i32;
                    for j in 0..4 {
                        s.msg[j] = get_bits(b, &mut o, 8) as u8;
                    }
                } else {
                    o += 3;
                    for j in 0..6 {
                        s.msg[cur * 6 - 2 + j] = get_bits(b, &mut o, 8) as u8;
                    }
                }
                s.msg_have[cur] = true;
                if s.msg_seq >= 0 && !s.msg_done {
                    let n = ((s.msg_len + 7) / 6) as usize;
                    if s.msg_have[..n.min(32)].iter().all(|&h| h) {
                        let len = s.msg_len as usize;
                        let sum: u32 = s.msg[..len].iter().map(|&c| c as u32).sum();
                        let sum = (((sum >> 8) & 0x7F) + (sum & 0xFF)) & 0x7F;
                        if sum as i32 == s.msg_ck {
                            s.msg_done = true;
                        }
                    }
                }
            }
            6 | 10 => {
                let cat = get_bits(b, &mut o, 2);
                if cat == 0 {
                    let acc = get_bits(b, &mut o, 1) as i32;
                    let pn = get_bits(b, &mut o, 6) as usize;
                    let ptype = get_bits(b, &mut o, 8) as i32;
                    o += 5;
                    let se = get_bits(b, &mut o, 5) as i32;
                    s.asd[pn] = Asd {
                        access: acc,
                        ptype,
                        sound: se,
                    };
                } else if cat == 1 {
                    let access = get_bits(b, &mut o, 1) as i32;
                    let dtype = get_bits(b, &mut o, 9) as i32;
                    o += 3;
                    let mime = get_bits(b, &mut o, 12) as i32;
                    let d = Dsd {
                        access,
                        dtype,
                        mime,
                    };
                    if !s.dsd.contains(&d) && s.dsd.len() < 16 {
                        s.dsd.push(d);
                    }
                }
            }
            8 => {
                let cur = get_bits(b, &mut o, 4) as usize;
                let slogan = b.get(o).copied().unwrap_or(0) != 0;
                o += 1;
                if !slogan {
                    if cur >= 2 {
                        return;
                    }
                    if cur == 0 {
                        let enc = get_bits(b, &mut o, 3) as i32;
                        let app = get_bits(b, &mut o, 1) as i32;
                        let len = get_bits(b, &mut o, 1) as i32 + 1;
                        let mut first = [0u8; 6];
                        for f in first.iter_mut() {
                            *f = get_bits(b, &mut o, 8) as u8;
                        }
                        if enc != s.uname_enc
                            || app != s.uname_append
                            || len != s.uname_len
                            || first != s.uname[..6]
                        {
                            s.uname = [0; 16];
                            s.uname_have = [false; 16];
                            s.uname_done = false;
                        }
                        s.uname_enc = enc;
                        s.uname_append = app;
                        s.uname_len = len;
                        s.uname[..6].copy_from_slice(&first);
                    } else {
                        o += 5;
                        for j in 0..6 {
                            s.uname[cur * 6 + j] = get_bits(b, &mut o, 8) as u8;
                        }
                    }
                    s.uname_have[cur] = true;
                    if s.uname_len >= 0
                        && !s.uname_done
                        && s.uname_have[..s.uname_len as usize].iter().all(|&h| h)
                    {
                        s.uname_done = true;
                    }
                } else {
                    if cur == 0 {
                        s.slogan_enc = get_bits(b, &mut o, 3) as i32;
                        o += 3;
                        s.slogan_len = get_bits(b, &mut o, 7) as i32;
                        for j in 0..5 {
                            s.slogan[j] = get_bits(b, &mut o, 8) as u8;
                        }
                    } else {
                        o += 5;
                        for j in 0..6 {
                            let k = cur * 6 - 1 + j;
                            let v = get_bits(b, &mut o, 8) as u8;
                            if k < 127 {
                                s.slogan[k] = v;
                            }
                        }
                    }
                    s.slogan_have[cur] = true;
                    if s.slogan_len >= 0 && !s.slogan_done {
                        let n = ((s.slogan_len + 6) / 6) as usize;
                        if s.slogan_have[..n.min(16)].iter().all(|&h| h) {
                            s.slogan_done = true;
                        }
                    }
                }
            }
            9 => {
                let cur = get_bits(b, &mut o, 6) as usize;
                let seq = get_bits(b, &mut o, 2) as i32;
                o += 2;
                s.alert_timeout = 0;
                if cur == 0 {
                    if seq != s.alert_seq {
                        s.alert = [0; 512];
                        s.alert_have = [false; 64];
                        s.alert_seq = seq;
                        s.alert_done = false;
                    }
                    s.alert_enc = get_bits(b, &mut o, 3) as i32;
                    s.alert_len = get_bits(b, &mut o, 9) as i32;
                    s.alert_crc = get_bits(b, &mut o, 7) as i32;
                    s.alert_cnt = 1 + 2 * get_bits(b, &mut o, 5) as i32;
                    for j in 0..3 {
                        s.alert[j] = get_bits(b, &mut o, 8) as u8;
                    }
                } else {
                    for j in 0..6 {
                        let k = cur * 6 - 3 + j;
                        let v = get_bits(b, &mut o, 8) as u8;
                        if k < 500 {
                            s.alert[k] = v;
                        }
                    }
                }
                s.alert_have[cur] = true;
                if s.alert_len >= 0 && !s.alert_done {
                    let n = (((s.alert_len + 8) / 6) as usize).min(64);
                    let len = s.alert_len as usize;
                    if s.alert_have[..n].iter().all(|&h| h)
                        && crc7(&s.alert[..len]) == s.alert_crc
                        && s.alert_cnt >= 7
                        && s.alert_len >= s.alert_cnt
                    {
                        s.alert_done = true;
                        alert = true;
                    }
                }
            }
            _ => {}
        }
        if let Some(l) = log {
            self.say(l);
        }
        if alert {
            self.say("HD Radio: emergency alert received");
            self.event(L2Event::Alert);
        }
    }

    // ------------------------------------------------------------ transfer frames (nrsc5 frame.c)

    /// A transfer frame of a logical channel (0 = P1, 1 = P3, 2 = P4), descrambled bits. True when its header (PCI) was good.
    pub fn push_transfer(&mut self, bits: &[u8], channel: usize) -> bool {
        let len = bits.len();
        let mut pdu = Vec::new();
        let Some(g) = frame_geom(len) else {
            return false;
        };
        let Some(pci) = unpack_transfer(bits, &mut pdu) else {
            return false;
        };
        let channel = chan(channel);
        let Some((m, _)) = match_pci(pci, g.pci_len) else {
            self.pci_bad[channel] += 1;
            return false;
        };
        self.pci_ok[channel] += 1;
        for p in self.progs.values_mut() {
            p.bytes_now[channel] = 0;
        }
        self.frame_process(&mut pdu, channel, m);
        // audio bit rate of each program on this channel, averaged over about 4 seconds
        let dur = if matches!(len, 146_176 | 24_000 | 30_000) {
            65536.0 / 44100.0
        } else {
            65536.0 / 44100.0 / 8.0
        };
        let a = (dur / 4.0f64).min(1.0);
        for p in self.progs.values_mut() {
            let r = p.bytes_now[channel] as f64 / dur;
            if !p.rate_init[channel] {
                if p.bytes_now[channel] != 0 {
                    p.rate[channel] = r;
                    p.rate_init[channel] = true;
                }
            } else {
                p.rate[channel] += a * (r - p.rate[channel]);
            }
            p.p.kbps = (p.rate[0] + p.rate[1] + p.rate[2]) * 8.0 / 1000.0;
        }
        true
    }

    fn frame_process(&mut self, buf: &mut [u8], channel: usize, pci: u32) {
        let has_audio = matches!(
            pci,
            PCI_AUDIO | PCI_AUDIO_OPP | PCI_AUDIO_FIXED | PCI_AUDIO_FIXED_OPP
        );
        let has_fixed = matches!(pci, PCI_AUDIO_FIXED | PCI_AUDIO_FIXED_OPP | PCI_FIXED);
        let mut audio_end = buf.len();
        if has_fixed {
            audio_end = self.fixed_data(buf, channel);
        }
        if !has_audio {
            return;
        }
        let mut offset = 0usize;
        while offset + 96 < audio_end {
            let start = offset;
            {
                let Ok(h) = <&mut [u8; 96]>::try_from(&mut buf[offset..offset + 96]) else {
                    return;
                };
                if rs_decode_header(h).is_none() {
                    return;
                }
            }
            let h: [u8; 14] = match buf[offset..offset + 14].try_into() {
                Ok(h) => h,
                Err(_) => return,
            };
            let codec = (h[8] & 0xF) as i32;
            let stream = ((h[8] >> 4) & 3) as i32;
            let blend = ((h[9] >> 1) & 3) as i32;
            let nop = ((h[12] >> 1) & 0x3F) as usize;
            let hef = h[12] >> 7;
            let la = h[13] as usize;
            offset += 14;
            let lcb = loc_bits(codec, stream);
            let loc_bytes = (lcb * nop + 4) / 8;
            if start + la + 1 < offset + loc_bytes || start + la >= audio_end {
                return;
            }
            let mut loc = Vec::with_capacity(nop);
            {
                let l = &buf[offset..offset + loc_bytes];
                let at = |i: usize| l.get(i).copied().unwrap_or(0) as usize;
                for j in 0..nop {
                    let v = if lcb == 16 {
                        at(2 * j) | at(2 * j + 1) << 8
                    } else if j % 2 == 0 {
                        (at(j / 2 * 3 + 1) & 0xF) << 8 | at(j / 2 * 3)
                    } else {
                        at(j / 2 * 3 + 2) << 4 | at(j / 2 * 3 + 1) >> 4
                    };
                    if (j == 0 && v <= la) || (j > 0 && v <= loc[j - 1]) || start + v >= audio_end {
                        return;
                    }
                    loc.push(v);
                }
            }
            offset += loc_bytes;
            if stream >= 2 {
                let Some(&last) = loc.last() else { return };
                offset = start + last + 1;
                continue;
            }
            let (mut prog_num, mut access, mut ptype) = (0i32, 0i32, -1i32);
            if hef != 0 {
                // header expansion fields (nrsc5 parse_hef()); every element's last byte says whether another follows
                let end = audio_end;
                let mut p = offset;
                loop {
                    if p >= end {
                        p = end;
                        break;
                    }
                    let c = buf[p];
                    let mut bad = false;
                    match (c >> 4) & 7 {
                        1 => {
                            prog_num = ((c >> 1) & 7) as i32;
                            if c & 1 != 0 {
                                if p + 2 >= end { bad = true } else { p += 2 }
                            }
                        }
                        2 => {
                            if p + 1 >= end {
                                bad = true;
                            } else {
                                access = ((c >> 3) & 1) as i32;
                                p += 1;
                                ptype = (((c & 1) as i32) << 7) | (buf[p] & 0x7F) as i32;
                            }
                        }
                        3 => {
                            let k = if c & 8 != 0 { 4 } else { 3 };
                            if p + k >= end { bad = true } else { p += k }
                        }
                        4 => {
                            let k = if c & 8 != 0 { 3 } else { 1 };
                            if p + k >= end { bad = true } else { p += k }
                        }
                        _ => {}
                    }
                    if bad {
                        p = end;
                        break;
                    }
                    let more = buf[p] & 0x80 != 0;
                    p += 1;
                    if !more {
                        break;
                    }
                }
                offset = p;
            }
            self.pdus += 1;
            {
                let pr = &mut self.prog(prog_num).p;
                pr.on_air = true;
                if stream == 0 {
                    pr.codec_mode = codec;
                    pr.blend = blend;
                    pr.access = access;
                    if ptype >= 0 {
                        pr.ptype = ptype;
                    }
                }
            }
            // program service data and the opportunistic AAS packets, in an HDLC stream across the PDUs
            let psd_end = start + la + 1;
            if psd_end > offset {
                let mut acc = std::mem::take(&mut self.prog(prog_num).psd);
                let mut open = self.prog(prog_num).psd_open;
                self.hdlc_feed(
                    &mut acc,
                    &mut open,
                    &buf[offset..psd_end],
                    HdlcKind::Psd,
                    channel,
                );
                let p = self.prog(prog_num);
                p.psd = acc;
                p.psd_open = open;
            }
            offset = psd_end;
            for &l in &loc {
                let last = start + l;
                if last < offset {
                    return;
                }
                let cnt = last - offset;
                let crc_ok = crc8(&buf[offset..=last]) == 0;
                let p = self.prog(prog_num);
                if crc_ok {
                    p.p.packets_ok += 1;
                } else {
                    p.p.packets_bad += 1;
                }
                p.bytes_now[channel] += cnt as u64;
                offset = last + 1;
            }
        }
    }

    fn hdlc_feed(
        &mut self,
        acc: &mut Vec<u8>,
        open: &mut bool,
        p: &[u8],
        kind: HdlcKind,
        channel: usize,
    ) {
        for &b in p {
            if b == 0x7E {
                if *open {
                    match kind {
                        HdlcKind::Ccc => self.ccc_frame(acc, channel),
                        _ => self.aas_frame(acc),
                    }
                }
                acc.clear();
                *open = true;
            } else if *open {
                if acc.len() >= 8212 {
                    *open = false;
                    acc.clear();
                    continue;
                }
                acc.push(b);
            }
        }
    }

    fn aas_frame(&mut self, f: &mut Vec<u8>) {
        let n = unescape(f);
        if n == 0 {
            return; // padding
        }
        if n < 7 || fcs16(&f[..n]) != FCS_GOOD {
            self.aas_bad += 1; // stations abandon frames now and then
            return;
        }
        self.aas_ok += 1;
        if f[0] != 0x21 {
            return;
        }
        let port = f[1] as i32 | (f[2] as i32) << 8;
        self.aas_packet(port, &f[5..n - 2]);
    }

    fn ccc_frame(&mut self, f: &mut Vec<u8>, channel: usize) {
        let n = unescape(f);
        let ready = self.fixed[chan(channel)].ready;
        if n == 0 || ready || fcs16(&f[..n]) != FCS_GOOD {
            return;
        }
        let mut msgs = Vec::new();
        let fx = &mut self.fixed[chan(channel)];
        for i in 0..4 {
            fx.sub[i].length = 0;
            if 5 + i * 4 <= n {
                let mode = f[1 + i * 4] as usize | (f[2 + i * 4] as usize) << 8;
                let len = f[3 + i * 4] as usize | (f[4 + i * 4] as usize) << 8;
                if mode == 0 {
                    fx.sub[i] = Sub {
                        length: len,
                        ..Default::default()
                    };
                } else {
                    msgs.push(format!(
                        "HD Radio: fixed data subchannel mode {mode} is not supported"
                    ));
                }
            }
        }
        fx.ready = true;
        for m in msgs {
            self.say(m);
        }
    }

    /// nrsc5 process_fixed_data(): from the end of the frame backwards, the sync byte, the CCC bytes and the subchannels. Returns where
    /// the audio region ends.
    fn fixed_data(&mut self, buf: &[u8], channel: usize) -> usize {
        let c = chan(channel);
        if buf.is_empty() {
            return 0;
        }
        let mut p = buf.len() as isize - 1;
        let width_of = |b: u8| -> usize {
            if b == 0 {
                1
            } else if (b >> 4) == (b & 0xF) {
                (b & 0xF) as usize * 2
            } else {
                0
            }
        };
        {
            let f = &mut self.fixed[c];
            if f.sync_count < 2 {
                let w = width_of(buf[p as usize]);
                if w > 0 && f.sync_width == w {
                    f.sync_count += 1;
                } else {
                    f.sync_count = 0;
                }
                f.sync_width = w;
                if f.sync_count < 2 {
                    return p as usize;
                }
            }
        }
        let sw = self.fixed[c].sync_width;
        p -= sw as isize;
        if p < 0 {
            return 0;
        }
        let mut ccc = std::mem::take(&mut self.fixed[c].ccc);
        let mut open = self.fixed[c].ccc_open;
        self.hdlc_feed(
            &mut ccc,
            &mut open,
            &buf[p as usize..p as usize + sw],
            HdlcKind::Ccc,
            c,
        );
        self.fixed[c].ccc = ccc;
        self.fixed[c].ccc_open = open;
        if !self.fixed[c].ready {
            return p as usize;
        }
        const BBM: [u8; 4] = [0x7D, 0x3A, 0xE2, 0x42];
        for i in (0..4).rev() {
            let len = self.fixed[c].sub[i].length;
            if len == 0 {
                continue;
            }
            p -= len as isize;
            if p < 0 {
                return 0;
            }
            for j in 0..len {
                let byte = buf[p as usize + j];
                let s = &mut self.fixed[c].sub[i];
                s.blocks.push(byte);
                if s.blocks.len() == 4 && s.blocks[..] != BBM {
                    s.blocks.remove(0); // not aligned yet: skip a byte
                }
                if s.blocks.len() == 255 + 4 {
                    let blk = std::mem::take(&mut s.blocks);
                    let mut acc = std::mem::take(&mut s.acc);
                    let mut open = s.open;
                    self.hdlc_feed(&mut acc, &mut open, &blk[4..], HdlcKind::Sub, c);
                    let s = &mut self.fixed[c].sub[i];
                    s.acc = acc;
                    s.open = open;
                }
            }
        }
        p as usize
    }

    // ------------------------------------------------------------ AAS packets (nrsc5 output.c)

    fn aas_packet(&mut self, port: i32, p: &[u8]) {
        let pc = self.port_count.entry(port).or_insert((0, 0));
        pc.0 += 1;
        pc.1 += p.len() as u64;
        if port == 0x5100 || (0x5201..=0x5207).contains(&port) {
            self.id3(port & 7, p);
        } else if port == 0x20 {
            self.sig(p);
        } else if (0x401..=0x50FF).contains(&port) {
            self.last_data = self.now;
            let is_lot = self
                .sig_services
                .iter()
                .flat_map(|s| s.comps.iter())
                .any(|c| !c.audio && c.port == port && c.ctype == 3);
            if is_lot {
                self.lot(port, p);
            }
        }
    }

    fn id3(&mut self, program: i32, buf: &[u8]) {
        if buf.len() < 10 || &buf[..5] != b"ID3\x03\x00" || buf[5] != 0 {
            return;
        }
        let total = (((buf[6] & 0x7F) as usize) << 21
            | ((buf[7] & 0x7F) as usize) << 14
            | ((buf[8] & 0x7F) as usize) << 7
            | (buf[9] & 0x7F) as usize)
            + 10;
        if total > buf.len() {
            return;
        }
        let before = self.prog(program).p.clone();
        let h = &mut self.prog(program).p;
        let mut off = 10;
        let text = |d: &[u8]| {
            if d.is_empty() {
                String::new()
            } else {
                text_enc(d[0] as i32, &d[1..])
            }
        };
        while off + 10 <= total {
            let tag = &buf[off..off + 4];
            let fl = (buf[off + 4] as usize) << 24
                | (buf[off + 5] as usize) << 16
                | (buf[off + 6] as usize) << 8
                | buf[off + 7] as usize;
            if fl > total - off - 10 {
                break;
            }
            let d = &buf[off + 10..off + 10 + fl];
            match tag {
                b"TIT2" => h.title = text(d),
                b"TPE1" => h.artist = text(d),
                b"TALB" => h.album = text(d),
                b"TCON" => h.genre = text(d),
                b"UFID" => {
                    if let Some(z) = d.iter().position(|&c| c == 0) {
                        h.ufid = latin1(&d[z + 1..]);
                    }
                }
                b"COMM" if fl >= 5 => {
                    let enc = d[0] as i32;
                    let mut z = 4;
                    if enc == 1 {
                        while z + 1 < fl && (d[z] != 0 || d[z + 1] != 0) {
                            z += 2;
                        }
                        z += 2;
                    } else {
                        while z < fl && d[z] != 0 {
                            z += 1;
                        }
                        z += 1;
                    }
                    if z <= fl {
                        h.comment = text_enc(enc, &d[z..]);
                    }
                }
                b"COMR" if fl >= 1 => {
                    // price, valid until (8 digits), contact URL, received as, seller, description
                    let enc = d[0] as i32;
                    let mut q = 1usize;
                    let field = |q: &mut usize, en: i32| -> String {
                        let s = *q;
                        if en == 1 {
                            while *q + 1 < fl && (d[*q] != 0 || d[*q + 1] != 0) {
                                *q += 2;
                            }
                            let r = ucs2(&d[s..*q]);
                            *q = (*q + 2).min(fl);
                            return r;
                        }
                        while *q < fl && d[*q] != 0 {
                            *q += 1;
                        }
                        let r = latin1(&d[s..*q]);
                        *q = (*q + 1).min(fl);
                        r
                    };
                    h.com_price = field(&mut q, 0);
                    if q + 8 <= fl {
                        let v = &d[q..q + 8];
                        h.com_valid = format!(
                            "{}-{}-{}",
                            latin1(&v[..4]),
                            latin1(&v[4..6]),
                            latin1(&v[6..8])
                        );
                        q += 8;
                    }
                    h.com_url = field(&mut q, 0);
                    if q < fl {
                        q += 1; // received as
                    }
                    h.com_seller = field(&mut q, enc);
                    h.com_desc = field(&mut q, enc);
                }
                b"XHDR" if fl >= 6 => {
                    h.xhdr_mime = u32::from_le_bytes([d[0], d[1], d[2], d[3]]);
                    let (param, ext) = (d[4], d[5] as usize);
                    if 6 + ext == fl {
                        if param == 0 && ext == 2 {
                            h.xhdr_lot = d[6] as i32 | (d[7] as i32) << 8;
                        } else if param == 1 && ext == 0 {
                            h.xhdr_lot = -1;
                        }
                    }
                }
                _ => {}
            }
            off += 10 + fl;
        }
        let first = h.psd_count == 0;
        h.psd_count += 1;
        let changed = h.title != before.title
            || h.artist != before.artist
            || h.album != before.album
            || h.genre != before.genre
            || h.xhdr_lot != before.xhdr_lot;
        let line = format!(
            "HD Radio: HD{} now playing: {}{}",
            program + 1,
            h.title,
            if h.artist.is_empty() {
                String::new()
            } else {
                format!(" / {}", h.artist)
            }
        );
        self.last_psd = self.now;
        if first {
            self.say(line);
        }
        if changed {
            self.event(L2Event::Psd(program));
        }
    }

    /// nrsc5 output.c parse_sig(): the station information guide.
    fn sig(&mut self, buf: &[u8]) {
        self.last_data = self.now;
        if buf == self.sig_raw.as_slice() {
            return;
        }
        self.sig_raw = buf.to_vec();
        let mut svc: Vec<SigService> = Vec::new();
        let mut p = 0usize;
        let e = buf.len();
        while p < e {
            let t = buf[p];
            p += 1;
            if t & 0xF0 == 0x40 {
                if p + 3 > e {
                    break;
                }
                svc.push(SigService {
                    audio: t == 0x40,
                    number: buf[p] as i32 | (buf[p + 1] as i32) << 8,
                    name: String::new(),
                    comps: Vec::new(),
                });
                p += 3;
            } else if t & 0xF0 == 0x60 {
                if p >= e {
                    break;
                }
                let l = buf[p] as usize;
                p += 1;
                let Some(cur) = svc.last_mut() else { break };
                if l < 1 || p + (l - 1) > e {
                    break;
                }
                let q = &buf[p..p + l - 1];
                let u32at = |i: usize| u32::from_le_bytes([q[i], q[i + 1], q[i + 2], q[i + 3]]);
                if t == 0x69 && l >= 2 {
                    cur.name = latin1(&q[1..]);
                } else if t == 0x67 && l - 1 >= 12 {
                    cur.comps.push(SigComp {
                        audio: false,
                        id: q[0] as i32,
                        port: q[1] as i32 | (q[2] as i32) << 8,
                        ctype: q[5] as i32,
                        mime: u32at(8),
                        sd_type: q[3] as i32 | (q[4] as i32) << 8,
                    });
                } else if t == 0x66 && l - 1 >= 11 {
                    cur.comps.push(SigComp {
                        audio: true,
                        id: q[0] as i32,
                        port: q[1] as i32,
                        ctype: q[2] as i32,
                        mime: u32at(7),
                        sd_type: -1,
                    });
                }
                p += l - 1;
            } else {
                break;
            }
        }
        if svc.len() > 64 {
            svc.truncate(64);
        }
        for s in &svc {
            if !s.audio {
                continue;
            }
            for c in &s.comps {
                if !c.audio || !(0..=7).contains(&c.port) {
                    continue;
                }
                let logo = s
                    .comps
                    .iter()
                    .find(|d| !d.audio && d.mime == MIME_STATION_LOGO)
                    .map(|d| d.port);
                let art = s
                    .comps
                    .iter()
                    .find(|d| !d.audio && d.mime == MIME_PRIMARY_IMAGE)
                    .map(|d| d.port);
                let pr = &mut self.prog(c.port).p;
                pr.in_sig = true;
                if !s.name.is_empty() {
                    pr.name = s.name.clone();
                }
                if let Some(l) = logo {
                    pr.logo_port = l;
                }
                if let Some(a) = art {
                    pr.art_port = a;
                }
            }
        }
        let n = svc.len();
        self.sig_services = svc;
        self.say(format!(
            "HD Radio: station information guide with {n} services"
        ));
        self.event(L2Event::Sig);
    }

    /// nrsc5 output.c process_port(), the LOT case.
    fn lot(&mut self, port: i32, buf: &[u8]) {
        if buf.len() < 8 {
            return;
        }
        let hdrlen = buf[0] as usize;
        let lot_id = buf[2] as i32 | (buf[3] as i32) << 8;
        let seq = u32::from_le_bytes([buf[4], buf[5], buf[6], buf[7]]) as usize;
        if hdrlen < 8 || hdrlen > buf.len() || seq >= LOT_MAX_FRAGS {
            return;
        }
        let mut buf = &buf[8..];
        let hdrlen = hdrlen - 8;
        let key = (port, lot_id);
        if !self.lots.contains_key(&key) {
            if self.lots.len() >= MAX_LOTS {
                // forget the oldest
                if let Some(old) = self
                    .lots
                    .iter()
                    .min_by(|a, b| a.1.info.time_sec.total_cmp(&b.1.info.time_sec))
                    .map(|(k, _)| *k)
                {
                    self.lots.remove(&old);
                }
            }
            self.lots.insert(
                key,
                Lot {
                    info: HdrLotInfo {
                        port,
                        lot: lot_id,
                        ..Default::default()
                    },
                    frags: vec![Vec::new(); LOT_MAX_FRAGS],
                    stored: 0,
                    bytes: Vec::new(),
                },
            );
        }
        let now = self.now;
        let Some(l) = self.lots.get_mut(&key) else {
            return;
        };
        l.info.time_sec = now;
        let mut fresh = false;
        if hdrlen > 0 {
            if hdrlen < 16 {
                return;
            }
            let year = (buf[7] as i32) << 4 | (buf[6] >> 4) as i32;
            let mon = buf[6] & 0xF;
            let mday = buf[5] >> 3;
            let hour = (buf[5] & 7) << 2 | buf[4] >> 6;
            let min = buf[4] & 0x3F;
            let size = u32::from_le_bytes([buf[8], buf[9], buf[10], buf[11]]);
            let mime = u32::from_le_bytes([buf[12], buf[13], buf[14], buf[15]]);
            let name = latin1(&buf[16..hdrlen]);
            let ex = format!("{year:04}-{mon:02}-{mday:02} {hour:02}:{min:02}");
            let size = size.min(LOT_MAX_BYTES);
            if l.info.size != 0
                && (name != l.info.name
                    || size != l.info.size
                    || mime != l.info.mime
                    || ex != l.info.expires)
            {
                // a new file under the same id
                l.frags.iter_mut().for_each(Vec::clear);
                l.stored = 0;
                l.info.have = 0;
                l.info.complete = false;
                fresh = true;
            }
            l.info.name = name;
            l.info.size = size;
            l.info.mime = mime;
            l.info.expires = ex;
            buf = &buf[hdrlen..];
        }
        if buf.len() > 4096 {
            return;
        }
        // bounded memory (a fix: the C++ kept up to 2048 fragments of 4 kB per file)
        if l.frags[seq].is_empty()
            && !buf.is_empty()
            && l.stored + buf.len() <= LOT_MAX_BYTES as usize + 4096
        {
            l.frags[seq] = buf.to_vec();
            l.stored += buf.len();
            l.info.have += buf.len() as u32;
            fresh = true;
        }
        let mut done = None;
        if fresh && l.info.size != 0 && !l.info.complete {
            // complete when fragments 0..k are all there and together hold the announced size
            let mut sum = 0usize;
            let mut nf = 0usize;
            while nf < l.frags.len() && !l.frags[nf].is_empty() && sum < l.info.size as usize {
                sum += l.frags[nf].len();
                nf += 1;
            }
            if sum >= l.info.size as usize {
                l.bytes.clear();
                for f in &l.frags[..nf] {
                    l.bytes.extend_from_slice(f);
                }
                l.bytes.truncate(l.info.size as usize);
                l.info.complete = true;
                self.lot_version += 1;
                l.info.version = self.lot_version;
                done = Some(format!(
                    "HD Radio: received {} ({} bytes, {}) on port {:04X}",
                    l.info.name,
                    l.info.size,
                    mime_name(l.info.mime),
                    port
                ));
            }
        }
        if let Some(d) = done {
            self.say(d);
            self.event(L2Event::LotDone(port, lot_id));
        }
    }

    /// The bytes of a complete large object.
    pub fn lot_bytes(&self, port: i32, lot: i32) -> Option<&[u8]> {
        self.lots
            .get(&(port, lot))
            .filter(|l| l.info.complete)
            .map(|l| l.bytes.as_slice())
    }

    pub fn lot_info(&self, port: i32, lot: i32) -> Option<&HdrLotInfo> {
        self.lots.get(&(port, lot)).map(|l| &l.info)
    }

    pub fn program(&self, n: i32) -> Option<&HdrProgram> {
        self.progs.get(&n).map(|p| &p.p)
    }

    pub fn view(&self) -> L2View {
        let s = &*self.sis;
        let mut t = L2View {
            call_sign: s.short_name.clone(),
            country: s.country.clone(),
            facility_id: s.facility,
            ..Default::default()
        };
        if s.uname_done {
            let n = cstr_len(&s.uname, 12);
            t.station_name = text_enc(s.uname_enc, &s.uname[..n]);
            if s.uname_append != 0 {
                t.station_name.push_str("-FM");
            }
        }
        if s.long_done {
            t.long_name = latin1(&s.long_name[..cstr_len(&s.long_name, 56)]);
        }
        if s.slogan_done {
            t.slogan = text_enc(
                s.slogan_enc,
                &s.slogan[..(s.slogan_len.max(0) as usize).min(127)],
            );
        }
        if s.msg_done {
            t.message = text_enc(s.msg_enc, &s.msg[..(s.msg_len as usize).min(264)]);
        }
        if s.alert_done && s.alert_len > s.alert_cnt {
            t.alert = text_enc(
                s.alert_enc,
                &s.alert[s.alert_cnt as usize..s.alert_len as usize],
            );
        }
        if !s.lat.is_nan() && !s.lon.is_nan() {
            t.location = Some((s.lat, s.lon, s.alt));
        }
        // programs: from the PDUs, the SIG and the SIS service descriptors
        let mut pm: BTreeMap<i32, HdrProgram> =
            self.progs.iter().map(|(k, v)| (*k, v.p.clone())).collect();
        for (i, a) in s.asd.iter().enumerate().take(8) {
            if a.ptype < 0 {
                continue;
            }
            let p = pm
                .entry(i as i32)
                .or_insert_with(|| HdrProgram::new(i as i32));
            p.in_sis = true;
            if p.ptype < 0 {
                p.ptype = a.ptype;
            }
            p.sound_exp = a.sound;
            p.access = a.access;
        }
        t.programs = pm
            .into_values()
            .filter(|p| p.on_air || p.in_sis || p.in_sig)
            .collect();
        for sv in &self.sig_services {
            let program = if sv.audio {
                sv.comps
                    .iter()
                    .filter(|c| c.audio)
                    .map(|c| c.port)
                    .last()
                    .unwrap_or(-1)
            } else {
                -1
            };
            for c in sv.comps.iter().filter(|c| !c.audio) {
                let (packets, bytes) = self.port_count.get(&c.port).copied().unwrap_or((0, 0));
                t.data_services.push(HdrDataService {
                    from_sig: true,
                    service: sv.number,
                    name: sv.name.clone(),
                    program,
                    port: c.port,
                    aas_type: c.ctype,
                    mime: c.mime,
                    sd_type: c.sd_type,
                    sis_mime: -1,
                    packets,
                    bytes,
                });
            }
        }
        for d in &s.dsd {
            t.data_services.push(HdrDataService {
                from_sig: false,
                service: -1,
                program: -1,
                port: -1,
                aas_type: -1,
                sd_type: d.dtype,
                sis_mime: d.mime,
                ..Default::default()
            });
        }
        t.lots = self.lots.values().map(|l| l.info.clone()).collect();
        t.lots.sort_by(|a, b| b.time_sec.total_cmp(&a.time_sec));
        t.lot_version = self.lot_version;
        t.pids_ok = self.pids_ok;
        t.pids_bad = self.pids_bad;
        t.pdus = self.pdus;
        t.aas_ok = self.aas_ok;
        t.aas_bad = self.aas_bad;
        t.psd_seen = self.now - self.last_psd < 10.0;
        t.data_seen = self.now - self.last_data < 10.0;
        t.data_valid = !s.short_name.is_empty() || !self.progs.is_empty();
        t
    }
}
