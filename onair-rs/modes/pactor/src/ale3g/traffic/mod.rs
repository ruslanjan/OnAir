// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! 3G-ALE traffic bursts BW1 to BW4: the TM, HDL and LDL PDU readers, the receivers and the test generators (port of
//! core/src/hfutil/hfu_ale3gbw.cpp). Clean-room from the text of MIL-STD-188-141B Appendix C: C.4.12, C.5.1.2,
//! C.5.1.4 (BW1: 48 bits, tail-biting K = 9 rate 1/3, 16 x 9 interleaver, 16-ary Walsh x 4), C.5.1.5 (BW2: HDL_DATA,
//! 3 to 24 packets of 1881 bits with a CRC-32, K = 8 rate 1/4 of which one quarter is sent per forward transmission,
//! 32 data + 16 known 8-PSK symbols, a 2^16 PN generator read from figure C-12), C.5.1.6 (BW3: LDL_DATA, K = 7 rate
//! 1/2 of which one half is sent per forward transmission, table C-XVI interleavers, 16-ary Walsh), C.5.1.7 (BW4:
//! LDL_ACK / LDL_EOM, 4-ary Walsh x 80), C.5.3.4, C.5.4.4 and C.5.5.4. Receive only, nothing is decrypted.

use super::bw0::Pdu;
use super::common::*;
use super::tables::{GRAY, PN, PN3, PN4, PRE1, PRE3, TLC};
use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::sync::OnceLock;

const N_TLC: usize = 256;
const N_PRE1: usize = 576;
const N_DATA1: usize = 2304;
const N_TLC2: usize = 240;
const N_PRE2: usize = 64;
const N_PRE3: usize = 640;
const N_DATA4: usize = 1280;
const BW3_N: [usize; 4] = [64, 128, 256, 512];
pub const HDL_PAYLOAD_BYTES: usize = 233;

// ---- BW1 PDUs ----

const PRIORITY: [&str; 4] = ["highest", "high", "routine", "low"];

fn traffic_type(a: u64) -> &'static str {
    const T: [&str; 17] = [
        "HDL 24 packets",
        "HDL 12 packets",
        "HDL 6 packets",
        "HDL 3 packets",
        "LDL 512 bytes",
        "LDL 256 bytes",
        "LDL 128 bytes",
        "LDL 64 bytes",
        "ANDVT voice",
        "digital voice",
        "analog voice",
        "MIL-STD-188-110 serial",
        "high quality 9600",
        "high quality 6400",
        "high quality 4800",
        "high quality 3200",
        "STANAG 4285",
    ];
    match a {
        0..=16 => T[a as usize],
        61 => "packet",
        62 => "circuit",
        63 => "no traffic",
        _ => "reserved",
    }
}

fn term_reason(a: u64) -> &'static str {
    const T: [&str; 7] = [
        "abort",
        "relink",
        "sign off",
        "unlink",
        "unlink acknowledged",
        "unlink, not all received",
        "suspend",
    ];
    T.get(a as usize).copied().unwrap_or("reserved")
}

fn addr_text(a: u64) -> String {
    format!("{a} (member {}, group {})", a >> 5, a & 31)
}

/// C.5.3.4, CRC-12 added; type 0 REQUEST, 1 CONFIRM, 2 TERM.
pub fn tm_pdu(typ: u32, priority: u32, dest: u32, src: u32, arg: u32) -> u64 {
    let mut b = Vec::new();
    put_bits(&mut b, 1, 3);
    put_bits(&mut b, (priority & 3) as u64, 2);
    put_bits(&mut b, (dest & 0x7FF) as u64, 11);
    put_bits(&mut b, (src & 0x7FF) as u64, 11);
    put_bits(&mut b, (typ & 7) as u64, 3);
    put_bits(&mut b, (arg & 63) as u64, 6);
    let c = crc_bits(&b, CRC12, 12);
    put_bits(&mut b, c as u64, 12);
    get_bits(&b, 0, 48)
}

/// C.5.4.4.2: the first ack bit is for the first packet.
pub fn hdl_ack_pdu(mask: u32) -> u64 {
    let mut tm = Vec::new();
    put_bits(&mut tm, 0, 1);
    put_bits(&mut tm, (mask & 0xFF_FFFF) as u64, 24);
    let mut b = Vec::new();
    put_bits(&mut b, 0, 3);
    b.extend_from_slice(&tm);
    put_bits(&mut b, 0, 4);
    put_bits(&mut b, crc_bits(&tm, CRC16, 16) as u64, 16);
    get_bits(&b, 0, 48)
}

/// C.5.4.4.3.
pub fn hdl_eom_pdu() -> u64 {
    (1u64 << 44) | 0xA5A_5A5A_5A5A
}

pub fn bw1_parse(v: u64) -> Pdu {
    let bits = v & 0xFFFF_FFFF_FFFF;
    let b = bits_of(bits, 48);
    let mut p = Pdu {
        bits,
        waveform: 1,
        ..Pdu::default()
    };
    let proto = get_bits(&b, 0, 3);
    if proto == 1 {
        p.crc_ok = crc_bits(&b[..36], CRC12, 12) as u64 == get_bits(&b, 36, 12);
        let pri = get_bits(&b, 3, 2) as usize;
        let dest = get_bits(&b, 5, 11);
        let src = get_bits(&b, 16, 11);
        let typ = get_bits(&b, 27, 3);
        let arg = get_bits(&b, 30, 6);
        let d = if dest == 0x7FF {
            "all (broadcast)".to_string()
        } else {
            addr_text(dest)
        };
        let s = addr_text(src);
        (p.typ, p.text) = match typ {
            0 => (
                "TM_REQUEST".into(),
                format!(
                    "{s} asks {d} for a traffic link: {}, priority {}",
                    traffic_type(arg),
                    PRIORITY[pri]
                ),
            ),
            1 => (
                "TM_CONFIRM".into(),
                format!("{s} confirms to {d}: {}", traffic_type(arg)),
            ),
            2 => (
                "TM_TERM".into(),
                format!("{s} to {d}: link terminated, {}", term_reason(arg)),
            ),
            _ => (
                "TM PDU".into(),
                format!("{s} to {d}: reserved type {typ}, argument {arg}"),
            ),
        };
    } else if proto == 0 && b[3] == 0 {
        p.crc_ok = crc_bits(&b[3..28], CRC16, 16) as u64 == get_bits(&b, 32, 16);
        p.typ = "HDL_ACK".into();
        let list: Vec<String> = (0..24)
            .filter(|&i| b[4 + i] != 0)
            .map(|i| (i + 1).to_string())
            .collect();
        p.text = format!(
            "{} of 24 packets received{}{}",
            list.len(),
            if list.is_empty() { "" } else { ": " },
            list.join(" ")
        );
    } else if proto == 0 {
        p.crc_ok = (bits & 0xFFF_FFFF_FFFF) == 0xA5A_5A5A_5A5A;
        p.typ = "HDL_EOM".into();
        p.text = format!(
            "end of the datagram (no more HDL_DATA){}",
            if p.crc_ok {
                ""
            } else {
                ", check pattern wrong"
            }
        );
    } else {
        p.typ = "BW1 PDU".into();
        p.text = format!("protocol {proto}, bits {bits:012X}");
    }
    p
}

fn bw1_order() -> &'static [i32] {
    static O: OnceLock<Vec<i32>> = OnceLock::new();
    O.get_or_init(|| ilv_order(16, 9, 0, 1, 1, 0, 1, 0, 0, 1))
}

pub fn bw1_encode(bits48: u64) -> Vec<u8> {
    let coded = conv_encode(&CODE9, &bits_of(bits48 & 0xFFFF_FFFF_FFFF, 48), true);
    bw1_order().iter().map(|&o| coded[o as usize]).collect()
}

pub fn bw1_decode(soft: &[f32]) -> u64 {
    if soft.len() != 144 {
        return 0;
    }
    let mut c = vec![0.0f32; 144];
    for (f, &o) in bw1_order().iter().enumerate() {
        c[o as usize] = soft[f];
    }
    let d = viterbi(&CODE9, &c, true);
    if d.len() == 48 {
        get_bits(&d, 0, 48)
    } else {
        0
    }
}

// ---- BW2 / BW3 packets ----

fn with_crc32(mut b: Vec<u8>) -> Vec<u8> {
    let c = crc_bits(&b, CRC32, 32);
    put_bits(&mut b, c as u64, 32);
    b
}

/// One HDL packet: 233 payload bytes (zero filled), the 17-bit sequence number, CRC-32: 1913 bits.
pub fn hdl_packet(data: &[u8], seq: u32) -> Vec<u8> {
    let mut b = Vec::new();
    for i in 0..HDL_PAYLOAD_BYTES {
        put_bits(&mut b, data.get(i).copied().unwrap_or(0) as u64, 8);
    }
    put_bits(&mut b, (seq & 0x1FFFF) as u64, 17);
    with_crc32(b)
}

/// One LDL packet: n payload bytes, the sequence number and the control byte: 8n + 25 bits.
pub fn ldl_packet(data: &[u8], n: usize, seq: u32) -> Vec<u8> {
    let mut b = Vec::new();
    for i in 0..n {
        put_bits(&mut b, data.get(i).copied().unwrap_or(0) as u64, 8);
    }
    put_bits(&mut b, (seq & 0x1FFFF) as u64, 17);
    put_bits(&mut b, 0, 8);
    b
}

pub fn seq_only(bytes: u32) -> u32 {
    (1 << 16) | (1 << 15) | (bytes & 0x7FFF)
}
pub fn seq_first(packets: u32) -> u32 {
    (1 << 15) | (packets.saturating_sub(1) & 0x7FFF)
}
pub fn seq_interior(following: u32) -> u32 {
    following & 0x7FFF
}
pub fn seq_last(bytes: u32) -> u32 {
    (1 << 16) | (bytes & 0x7FFF)
}

pub fn seq_text(s: u32) -> String {
    let eom = (s >> 16) & 1 == 1;
    let som = (s >> 15) & 1 == 1;
    let v = s & 0x7FFF;
    match (eom, som) {
        (true, true) => format!("only packet of the datagram, {v} bytes"),
        (true, false) => format!("last packet of the datagram, {v} bytes"),
        (false, true) => format!("first packet of a datagram of {} packets", v + 1),
        _ => format!("packet with {v} more to follow"),
    }
}

/// C.5.1.5.8 (figure C-12 as drawn): spreading tribits for an FTcount.
pub fn bw2_pn(ft: u32, n: usize) -> Vec<u8> {
    let mut s = (0xAB91 + ft) & 0xFFFF;
    (0..n)
        .map(|_| {
            for _ in 0..3 {
                let nb = ((s >> 15) ^ (s >> 14) ^ (s >> 5) ^ s) & 1;
                s = (s >> 1) | (nb << 15);
            }
            (s & 7) as u8
        })
        .collect()
}

fn bw2_rot(mut m: u32, ft: u32) -> u32 {
    for _ in 0..ft % 3 {
        m = ((m & 1) << 2) | (m >> 1);
    }
    m
}

/// The 640 gray-coded modulation symbols of one packet.
fn bw2_symbols(packet: &[u8], ft: u32) -> Vec<u8> {
    let mut e = packet.to_vec();
    e.resize(1920, 0);
    let c = conv_encode(&CODE8, &e, false);
    let blk = (ft % 4) as usize;
    (0..640)
        .map(|i| {
            let m = ((c[4 * (3 * i) + blk] as u32) << 2)
                | ((c[4 * (3 * i + 1) + blk] as u32) << 1)
                | c[4 * (3 * i + 2) + blk] as u32;
            GRAY[bw2_rot(m, ft) as usize]
        })
        .collect()
}

fn bw2_label(m: u32, ft: u32) -> u8 {
    GRAY[bw2_rot(m, ft) as usize]
}

fn bw3_idx(n: usize) -> Option<usize> {
    BW3_N.iter().position(|&v| v == n)
}

fn bw3_order(n: usize) -> &'static [i32] {
    static O: OnceLock<Vec<Vec<i32>>> = OnceLock::new();
    let o = O.get_or_init(|| {
        [(24, 24), (32, 34), (44, 48), (64, 65)]
            .iter()
            .map(|&(r, c)| ilv_order(r, c, 7, 0, 0, 1, 1, -7, 0, -7))
            .collect()
    });
    &o[bw3_idx(n).unwrap_or(0)]
}

/// The fetch of table C-XVI reads every cell once for n = 64 and 128; for 256 and 512 the printed parameters read
/// some cells twice.
fn bw3_decodable(n: usize) -> bool {
    let o = bw3_order(n);
    let mut seen = vec![false; o.len()];
    for &v in o {
        if v < 0 || seen[v as usize] {
            return false;
        }
        seen[v as usize] = true;
    }
    true
}

// ---- generators ----

pub fn gen_bw1(bits48: u64, lead: f64, tail: f64) -> Vec<Cf> {
    let mut sy: Vec<u8> = TLC.to_vec();
    sy.extend_from_slice(&PRE1);
    let c = bw1_encode(bits48);
    for g in 0..36 {
        let n = ((c[4 * g] as u32) << 3)
            | ((c[4 * g + 1] as u32) << 2)
            | ((c[4 * g + 2] as u32) << 1)
            | c[4 * g + 3] as u32;
        for i in 0..64 {
            sy.push((walsh_chip(n, (i & 15) as u32) + PN[(64 * g + i) & 255]) & 7);
        }
    }
    modulate(&sy, lead, tail)
}

/// 3, 6, 12 or 24 packets of 1913 bits.
pub fn gen_bw2(packets: &[Vec<u8>], ft: u32, lead: f64, tail: f64) -> Vec<Cf> {
    let np = packets.len();
    if ![3, 6, 12, 24].contains(&np) || packets.iter().any(|p| p.len() != 1913) {
        return Vec::new();
    }
    let mut sy: Vec<u8> = TLC[..N_TLC2].to_vec();
    let pn = bw2_pn(ft, N_PRE2 + 960 * np);
    sy.extend_from_slice(&pn[..N_PRE2]);
    let mut k = N_PRE2;
    for p in packets {
        let ms = bw2_symbols(p, ft);
        for f in 0..20 {
            for i in 0..32 {
                sy.push((ms[32 * f + i] + pn[k]) & 7);
                k += 1;
            }
            for _ in 0..16 {
                sy.push(pn[k]);
                k += 1;
            }
        }
    }
    modulate(&sy, lead, tail)
}

pub fn gen_bw3(packet: &[u8], n: usize, ft: u32, lead: f64, tail: f64) -> Vec<Cf> {
    if bw3_idx(n).is_none() || !bw3_decodable(n) || packet.len() != 8 * n + 25 {
        return Vec::new();
    }
    let mut e = with_crc32(packet.to_vec());
    e.resize(8 * n + 64, 0);
    let c = conv_encode(&CODE7, &e, false);
    let blk = (ft % 2) as usize;
    let eb: Vec<u8> = (0..e.len()).map(|i| c[2 * i + blk]).collect();
    let o = bw3_order(n);
    let fetched: Vec<u8> = (0..eb.len()).map(|f| eb[o[f].max(0) as usize]).collect();
    let mut sy: Vec<u8> = PRE3.to_vec();
    for g in 0..2 * n + 16 {
        let w = ((fetched[4 * g] as u32) << 3)
            | ((fetched[4 * g + 1] as u32) << 2)
            | ((fetched[4 * g + 2] as u32) << 1)
            | fetched[4 * g + 3] as u32;
        for i in 0..16 {
            sy.push((walsh_chip(w, i as u32) + PN3[(16 * g + i) & 31]) & 7);
        }
    }
    modulate(&sy, lead, tail)
}

/// b1 (sent first) in bit 1.
pub fn gen_bw4(two: u32, lead: f64, tail: f64) -> Vec<Cf> {
    let mut sy: Vec<u8> = TLC.to_vec();
    for i in 0..N_DATA4 {
        sy.push((walsh_chip(two & 3, (i & 3) as u32) + PN4[i]) & 7);
    }
    modulate(&sy, lead, tail)
}

// ---- receiver ----

const HYP: usize = 5;
const SEG: usize = 48;
const STRIDE: i64 = 5;
const DET_LEN: usize = 288;

struct Det {
    /// 0 the TLC/AGC sequence (BW2, BW4), 1 the BW1 preamble, 3 the BW3 preamble.
    id: i32,
    seq: &'static [u8],
    len: usize,
    full: usize,
    rh: Vec<Vec<Cf>>,
    cand_m: f64,
    cand_t: i64,
    cand_c: Cf,
    cand_h: usize,
}

#[derive(Clone)]
struct Pending {
    id: i32,
    t: f64,
    noise: f64,
    snr: f64,
    hh: Cf,
    stage: usize,
    ft: u32,
    packets: usize,
    good: usize,
    soft: Vec<f32>,
    fail_soft: [Vec<f32>; 4],
    h_track: Cf,
    h_known_prev: Cf,
    nf: usize,
    f_off: [f64; 3],
    f_h: [Cf; 3],
}

mod mk_det;
mod rx;
mod rx_reassemble;

pub use mk_det::*;

#[cfg(test)]
mod tests;
