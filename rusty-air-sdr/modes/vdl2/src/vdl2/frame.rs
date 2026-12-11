// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Builders of the VDL Mode 2 test signal: the burst bits (header, Reed-Solomon blocks, scrambling), AVLC frames, ACARS blocks,
//! X.25 / CLNP packets and XID parameter groups (the C++ `vdl2_proto.cpp` builders).

use rusty_air_sdr_vdl2::avlc::{Addr, put_addr};
use rusty_air_sdr_vdl2::bits::{RS_K, RS_N, header_word, layout, scramble};

/// The training sequence: the phase of each of the 16 symbols relative to the first, in units of pi/4 (mod 8).
pub const PREAMBLE: [u8; 16] = [0, 3, 5, 1, 1, 2, 0, 4, 5, 4, 6, 3, 1, 6, 5, 0];
/// Bits of the burst header.
pub const HEADER_BITS: usize = 25;

/// U frame control of an XID.
pub const CTRL_XID: u8 = 0xAF;

fn put_octet(bits: &mut Vec<u8>, v: u8) {
    (0..8).for_each(|b| bits.push((v >> b) & 1));
}

/// The bits of a burst after the training sequence: header word, the data in Reed-Solomon blocks column by column, the parity, all
/// scrambled. Empty when the data is too long.
pub fn burst_bits(data_bits: &[u8]) -> Vec<u8> {
    let len = data_bits.len() as u32;
    let (l, ok) = layout(len);
    let mut out = Vec::new();
    if !ok || l.blocks as usize > rusty_air_sdr_vdl2::burst::MAX_BLOCKS || len > 0x3FFF {
        return out;
    }
    let blocks = l.blocks as usize;
    let (last_len, last_fec) = (l.last_len as usize, l.last_fec as usize);
    let mut data = vec![0u8; l.data_oct as usize];
    for (i, &b) in data_bits.iter().enumerate() {
        data[i / 8] |= (b & 1) << (i % 8);
    }
    let mut rows = vec![[0u8; RS_N]; blocks];
    for (i, &d) in data.iter().enumerate() {
        rows[i / RS_K][i % RS_K] = d;
    }
    for r in rows.iter_mut() {
        let mut d = [0u8; RS_K];
        d.copy_from_slice(&r[..RS_K]);
        let p = rusty_air_sdr_vdl2::rs::encode(&d);
        r[RS_K..].copy_from_slice(&p);
    }
    let hw = header_word(len);
    for b in (0..25).rev() {
        out.push(((hw >> b) & 1) as u8);
    }
    for c in 0..RS_K {
        for (r, row) in rows.iter().enumerate() {
            if r == blocks - 1 && c >= last_len {
                continue;
            }
            put_octet(&mut out, row[c]);
        }
    }
    let fec_rows = if last_fec != 0 { blocks } else { blocks - 1 };
    for c in 0..RS_N - RS_K {
        for (r, row) in rows.iter().enumerate().take(fec_rows) {
            if r == blocks - 1 && c >= last_fec {
                continue;
            }
            put_octet(&mut out, row[RS_K + c]);
        }
    }
    scramble(&mut out);
    out
}

/// The control octet of an I frame.
pub fn control_i(ns: u8, nr: u8, p: bool) -> u8 {
    ((ns & 7) << 1) | if p { 0x10 } else { 0 } | ((nr & 7) << 5)
}

/// An AVLC frame with its FCS.
pub fn frame(dst: Addr, src: Addr, control: u8, info: &[u8]) -> Vec<u8> {
    let mut f = Vec::with_capacity(11 + info.len());
    f.extend_from_slice(&put_addr(&dst, false));
    f.extend_from_slice(&put_addr(&src, true));
    f.push(control);
    f.extend_from_slice(info);
    let c = rusty_air_sdr_vdl2::burst::fcs(&f);
    f.push(c as u8);
    f.push((c >> 8) as u8);
    f
}

fn odd_parity(c: u8) -> u8 {
    let c = c & 0x7F;
    if c.count_ones().is_multiple_of(2) {
        c | 0x80
    } else {
        c
    }
}

/// The information field of an ACARS frame: 0xFF 0xFF, SOH, mode, address, technical acknowledgement, label, block id, STX, text,
/// ETX (or ETB when more blocks follow), the check sequence and DEL. Every character carries odd parity.
pub fn acars_info(
    reg: &str,
    label: &str,
    block_id: u8,
    text: &str,
    ack: u8,
    mode: u8,
    last: bool,
) -> Vec<u8> {
    let mut b = vec![mode];
    let r: Vec<u8> = reg.bytes().take(7).collect();
    b.extend(std::iter::repeat_n(b'.', 7 - r.len()));
    b.extend_from_slice(&r);
    b.push(ack);
    let l = label.as_bytes();
    b.push(*l.first().unwrap_or(&b'H'));
    b.push(*l.get(1).unwrap_or(&b'1'));
    b.push(block_id);
    if !text.is_empty() {
        b.push(0x02);
        b.extend(text.bytes().take(220));
    }
    b.push(if last { 0x03 } else { 0x17 });
    let mut b: Vec<u8> = b.into_iter().map(odd_parity).collect();
    let c = rusty_air_sdr_acars::crc::crc(&b, 0);
    b.push(c as u8);
    b.push((c >> 8) as u8);
    let mut out = vec![0xFF, 0xFF, 0x01];
    out.extend(b);
    out.push(0x7F);
    out
}

/// An X.25 data packet carrying a CLNP data PDU with a COTP DT TPDU around `user`.
pub fn x25_clnp_data(lcn: u16, ps: u8, pr: u8, src: &[u8], dst: &[u8], user: &[u8]) -> Vec<u8> {
    let mut o = vec![
        0x10 | ((lcn >> 8) & 0xF) as u8,
        lcn as u8,
        ((pr & 7) << 5) | ((ps & 7) << 1),
    ];
    let mut h = vec![0x81, 0, 0x01, 60, 0x1C, 0, 0, 0, 0];
    h.push(dst.len() as u8);
    h.extend_from_slice(dst);
    h.push(src.len() as u8);
    h.extend_from_slice(src);
    h[1] = h.len() as u8;
    let mut tp = vec![2, 0xF0, 0x80];
    tp.extend_from_slice(user);
    let seg = h.len() + tp.len();
    h[5] = (seg >> 8) as u8;
    h[6] = seg as u8;
    o.extend(h);
    o.extend(tp);
    o
}

/// An X.25 call request (BCD addresses, no facilities, the ICAO SNDCF call user data).
pub fn x25_call_request(lcn: u16, called: &str, calling: &str) -> Vec<u8> {
    let mut o = vec![
        0x10 | ((lcn >> 8) & 0xF) as u8,
        lcn as u8,
        0x0B,
        ((calling.len() as u8) << 4) | (called.len() as u8 & 0xF),
    ];
    let all: Vec<u8> = called
        .bytes()
        .chain(calling.bytes())
        .map(|c| c.wrapping_sub(b'0') & 0xF)
        .collect();
    for p in all.chunks(2) {
        o.push((p[0] << 4) | p.get(1).copied().unwrap_or(0));
    }
    o.push(0);
    o.push(0xC1);
    o.push(0x00);
    o
}

fn put_loc(g: &mut Vec<u8>, lat: f64, lon: f64) {
    let la = ((lat * 10.0).round() as i32) & 0xFFF;
    let lo = ((lon * 10.0).round() as i32) & 0xFFF;
    g.push((la >> 4) as u8);
    g.push((((la & 0xF) << 4) | (lo >> 8)) as u8);
    g.push(lo as u8);
}

fn xid(vdl: &[u8]) -> Vec<u8> {
    let mut o = vec![0x82, 0x80, 0x00, 0x03, 0x01, 0x01, 0x00];
    o.push(0xF0);
    o.push((vdl.len() >> 8) as u8);
    o.push(vdl.len() as u8);
    o.extend_from_slice(vdl);
    o
}

fn param(g: &mut Vec<u8>, id: u8, v: &[u8]) {
    g.push(id);
    g.push(v.len() as u8);
    g.extend_from_slice(v);
}

/// The XID of a ground station information frame: parameter set, location, airports.
pub fn xid_gsif(lat: f64, lon: f64, airports: &str) -> Vec<u8> {
    let mut g = Vec::new();
    param(&mut g, 0x00, b"V2");
    let mut loc = Vec::new();
    put_loc(&mut loc, lat, lon);
    param(&mut g, 0xC8, &loc);
    param(&mut g, 0xC1, airports.as_bytes());
    xid(&g)
}

/// The XID of an aircraft's link establishment: parameter set, connection management, location and altitude, destination.
pub fn xid_aircraft_le(lat: f64, lon: f64, alt_ft: i32, dest: &str) -> Vec<u8> {
    let mut g = Vec::new();
    param(&mut g, 0x00, b"V2");
    param(&mut g, 0x01, &[0x00]);
    let mut loc = Vec::new();
    put_loc(&mut loc, lat, lon);
    loc.push(((alt_ft + 500) / 1000).clamp(0, 255) as u8);
    param(&mut g, 0x84, &loc);
    param(&mut g, 0x83, dest.as_bytes());
    xid(&g)
}
