// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Wireless M-Bus link layer and data records (EN 13757-3 / -4, written from the public descriptions), and the structure of
//! Wize LAN v1.x frames. Port of core/src/wmbus/wmbus_proto.cpp without the AES decryption (it needs the key store).

#[derive(Clone, Copy, PartialEq, Eq, Debug, PartialOrd, Ord, Hash)]
pub enum Phy {
    S1,
    T1,
    C1A,
    C1B,
    R2,
    N1,
    N24,
}

pub const ALL_PHYS: [Phy; 7] = [
    Phy::S1,
    Phy::T1,
    Phy::C1A,
    Phy::C1B,
    Phy::R2,
    Phy::N1,
    Phy::N24,
];

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Coding {
    Manchester,
    ThreeOfSix,
    Nrz,
}

#[derive(Clone, Copy, Debug)]
pub struct PhySpec {
    pub chip_rate: f64,
    pub dev_hz: f64,
    pub coding: Coding,
    pub sync: u16,
}

/// Mode N format B (Wize) sync word; format A uses 0xF68D.
pub const SYNC_N_FORMAT_B: u16 = 0xF672;

pub fn phy_name(p: Phy) -> &'static str {
    match p {
        Phy::S1 => "S1",
        Phy::T1 => "T1",
        Phy::C1A => "C1 (A)",
        Phy::C1B => "C1 (B)",
        Phy::R2 => "R2",
        Phy::N1 => "N1",
        Phy::N24 => "N 2.4k",
    }
}

pub fn phy_spec(p: Phy) -> PhySpec {
    let s = |chip_rate, dev_hz, coding, sync| PhySpec {
        chip_rate,
        dev_hz,
        coding,
        sync,
    };
    match p {
        Phy::S1 => s(32768.0, 50e3, Coding::Manchester, 0x7696),
        Phy::T1 => s(100e3, 50e3, Coding::ThreeOfSix, 0x543D),
        Phy::C1A | Phy::C1B => s(100e3, 50e3, Coding::Nrz, 0x543D),
        Phy::R2 => s(4800.0, 6e3, Coding::Manchester, 0x7696),
        Phy::N1 => s(4800.0, 2400.0, Coding::Nrz, 0xF68D),
        // Wize Regional Parameters v1.2: WM2400 GFSK +-2.4 kHz
        Phy::N24 => s(2400.0, 2400.0, Coding::Nrz, 0xF68D),
    }
}

/// CRC-16/EN-13757: polynomial 0x3D65, initial 0, inverted.
pub fn crc16(d: &[u8]) -> u16 {
    let mut c: u16 = 0;
    for &b in d {
        c ^= (b as u16) << 8;
        for _ in 0..8 {
            c = if c & 0x8000 != 0 {
                (c << 1) ^ 0x3D65
            } else {
                c << 1
            };
        }
    }
    !c
}

/// The EN 13757-4 3-out-of-6 table.
const T36: [u8; 16] = [
    0x16, 0x0D, 0x0E, 0x0B, 0x1C, 0x19, 0x1A, 0x13, 0x2C, 0x25, 0x26, 0x23, 0x34, 0x31, 0x32, 0x29,
];

pub fn encode36(n: u8) -> u8 {
    T36[(n & 15) as usize]
}

pub fn decode36(six: u32) -> Option<u8> {
    T36.iter()
        .position(|&t| t as u32 == six & 63)
        .map(|i| i as u8)
}

/// Bytes on air for the L field `l` (with the block CRCs).
pub fn air_length(l: u8, format_b: bool) -> usize {
    let n = l as usize + 1;
    if format_b {
        n
    } else if n <= 10 {
        n + 2
    } else {
        n + 2 + 2 * (n - 10).div_ceil(16)
    }
}

/// L field, the body and the block CRCs.
pub fn build_frame(body: &[u8], format_b: bool) -> Vec<u8> {
    let mut out = Vec::new();
    let mut put_crc = |p: &[u8]| {
        let c = crc16(p);
        out.extend_from_slice(p);
        out.push((c >> 8) as u8);
        out.push(c as u8);
    };
    let mut plain = Vec::with_capacity(body.len() + 1);
    if !format_b {
        plain.push(body.len() as u8);
        plain.extend_from_slice(body);
        let first = plain.len().min(10);
        put_crc(&plain[..first]);
        for blk in plain[first..].chunks(16) {
            put_crc(blk);
        }
    } else {
        let ncrc = if 1 + body.len() + 2 <= 128 { 1 } else { 2 };
        plain.push((body.len() + ncrc * 2) as u8);
        plain.extend_from_slice(body);
        if ncrc == 1 {
            put_crc(&plain);
        } else {
            put_crc(&plain[..126]);
            put_crc(&plain[126..]);
        }
    }
    out
}

/// Wize LAN v1.x PRES-EXCHANGE layer (CI 0x20): the structure only.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Wize {
    pub vers: u8,
    pub key_sel: u8,
    pub netw_id: u8,
    pub cpt: u16,
    pub app: u8,
    pub l7: Vec<u8>,
    pub hash_kenc: u32,
    pub tstamp: u16,
    pub hash_kmac: u16,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Frame {
    pub crc_ok: bool,
    pub format_b: bool,
    pub l: u8,
    pub c: u8,
    pub ci: u8,
    pub version: u8,
    pub typ: u8,
    pub mfr_code: u16,
    pub mfr: String,
    pub id: String,
    pub type_name: &'static str,
    pub c_name: &'static str,
    pub ci_name: &'static str,
    pub short_header: bool,
    pub long_header: bool,
    pub acc: u8,
    pub status: u8,
    pub config: u16,
    pub encrypted: bool,
    pub status_text: String,
    /// L C M A CI ... without the CRCs.
    pub data: Vec<u8>,
    /// After the CI and the header.
    pub payload: Vec<u8>,
    pub records: Vec<Record>,
    pub has_mfr_data: bool,
    pub error: String,
    pub wize: Option<Wize>,
}

impl Frame {
    pub fn hex(&self) -> String {
        self.data.iter().map(|b| format!("{b:02X}")).collect()
    }
}

/// Check the block CRCs of the air bytes `b` and read the link layer, the transport header and the records. Returns the
/// frame and whether every CRC passed (and the frame is long enough).
pub fn parse_frame(b: &[u8], format_b: bool) -> (Frame, bool) {
    let mut f = Frame {
        format_b,
        ..Default::default()
    };
    if b.len() < 3 {
        f.error = "too short".into();
        return (f, false);
    }
    f.l = b[0];
    if b.len() < air_length(f.l, format_b) {
        f.error = "incomplete".into();
        return (f, false);
    }
    let mut pos = 0;
    let mut ok = true;
    let mut block = |f: &mut Frame, n: usize| {
        let c = crc16(&b[pos..pos + n]);
        let g = ((b[pos + n] as u16) << 8) | b[pos + n + 1] as u16;
        if c != g {
            ok = false;
        }
        f.data.extend_from_slice(&b[pos..pos + n]);
        pos += n + 2;
    };
    let total = f.l as usize + 1;
    if !format_b {
        let mut left = total;
        let first = left.min(10);
        block(&mut f, first);
        left -= first;
        while left > 0 {
            let blk = left.min(16);
            block(&mut f, blk);
            left -= blk;
        }
    } else {
        if total < 3 || (total > 128 && total < 131) {
            f.error = "bad length".into();
            return (f, false);
        }
        if total <= 128 {
            block(&mut f, total - 2);
        } else {
            block(&mut f, 126);
            block(&mut f, total - 128 - 2);
        }
    }
    f.crc_ok = ok;
    if f.data.len() < 11 {
        f.error = "too short for a link layer".into();
        return (f, false);
    }
    let d = f.data.clone();
    f.c = d[1];
    f.c_name = c_name(f.c);
    f.mfr_code = d[2] as u16 | (d[3] as u16) << 8;
    f.mfr = mfr_to_string(f.mfr_code);
    f.id = bcd_id(&d[4..8]);
    f.version = d[8];
    f.typ = d[9];
    f.type_name = device_type_name(f.typ);
    f.ci = d[10];
    f.ci_name = ci_name(f.ci);
    let mut p = 11;
    let mut ci = f.ci;
    let sz = d.len();
    if ci == 0x20 {
        // L6Ctrl (Vers 3, reserved 1, KeySel 4), L6NetwId, L6Cpt (2), L6App, L7Ciph, L6HashKenc (4), L6TStamp (2), L6HashKmac (2)
        f.ci_name = "Wize";
        if sz < p + 13 {
            f.error = "Wize frame too short".into();
            return (f, false);
        }
        let t = sz - 8;
        let w = Wize {
            vers: d[p] >> 5,
            key_sel: d[p] & 15,
            netw_id: d[p + 1],
            cpt: (d[p + 2] as u16) << 8 | d[p + 3] as u16,
            app: d[p + 4],
            l7: d[p + 5..t].to_vec(),
            hash_kenc: u32::from_be_bytes([d[t], d[t + 1], d[t + 2], d[t + 3]]),
            tstamp: (d[t + 4] as u16) << 8 | d[t + 5] as u16,
            hash_kmac: (d[t + 6] as u16) << 8 | d[t + 7] as u16,
        };
        f.encrypted = w.key_sel != 0;
        f.payload = w.l7.clone();
        f.wize = Some(w);
        return (f, ok);
    }
    if ci == 0x8C {
        if p + 3 > sz {
            return (f, ok);
        }
        p += 2;
        ci = d[p];
        p += 1;
    } else if ci == 0x8D {
        if p + 9 > sz {
            return (f, ok);
        }
        // the session number is 4 bytes little-endian after CC and ACC; ENC is its bits 29-31
        if (d[p + 5] >> 5) & 7 != 0 {
            f.encrypted = true;
            f.payload = d[p..].to_vec();
            return (f, ok);
        }
        p += 8;
        ci = d[p];
        p += 1;
    }
    if ci == 0x7A || ci == 0x72 || ci == 0x7B {
        let hl = if ci == 0x72 { 12 } else { 4 };
        if p + hl > sz {
            return (f, ok);
        }
        if ci == 0x72 {
            f.long_header = true;
            p += 8;
        } else {
            f.short_header = true;
        }
        f.acc = d[p];
        f.status = d[p + 1];
        f.config = d[p + 2] as u16 | (d[p + 3] as u16) << 8;
        p += 4;
        f.status_text = match f.status & 3 {
            0 => "ok",
            1 => "busy",
            2 => "application error",
            _ => "alarm",
        }
        .to_string();
        if f.status & 4 != 0 {
            f.status_text += ", low power";
        }
        if f.status & 8 != 0 {
            f.status_text += ", permanent error";
        }
        if f.status & 16 != 0 {
            f.status_text += ", temporary error";
        }
        if (f.config >> 8) & 0x1F != 0 {
            f.encrypted = true;
        }
    }
    f.payload = d[p..].to_vec();
    if !f.encrypted && (ci == 0x7A || ci == 0x72 || ci == 0x78) {
        let mut recs = Vec::new();
        let mut m = false;
        if !parse_records(&f.payload, &mut recs, &mut m) {
            f.error = "record cut off".into();
        }
        f.records = recs;
        f.has_mfr_data = m;
    }
    (f, ok)
}

mod air;
mod names;
mod records;
pub use air::*;
pub use names::*;
pub use records::*;
