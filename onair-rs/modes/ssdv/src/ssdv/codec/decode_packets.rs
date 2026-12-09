// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright 2011-2016 Philip Heron <phil@sanslogic.co.uk>
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// SSDV - Slow Scan Digital Video. Translation to Rust of third_party/ssdv/ssdv.c (fsphil/ssdv, GPL-3.0-or-later,
// credited in THIRD_PARTY.md): the packet check (CRC-32 and the Reed-Solomon code), the encoder (a baseline JPEG to
// 256-byte packets, re-coded with the standard tables) and the decoder (packets back to a JPEG, missing MCUs filled).
//
// Changes against the C: every table read and write is bounds checked, the MCU count is 32 bits (the C's 16-bit
// count wrapped for big pictures), a Huffman symbol that asks for more than 16 integer bits is an error (the C kept
// reading bits into a 32-bit word that overflowed), the output buffer is a Vec, the diagnostics are left out.

use super::*;

/// Rebuild the JPEG from packets of one picture, in packet order (C `ssdv_dec_*`). Missing packets leave grey MCUs.
pub fn decode_packets<'a>(packets: impl IntoIterator<Item = &'a [u8; PKT_SIZE]>) -> Vec<u8> {
    let mut it = packets.into_iter().peekable();
    let Some(first) = it.peek() else {
        return Vec::new();
    };
    let cap = ((first[9] as usize) << 4) * ((first[10] as usize) << 4) * 2 + 65536;
    let mut s = Ssdv::blank(Mode::Decoding);
    s.state = St::Huff;
    s.sdht = [
        [STD_DHT00.to_vec(), STD_DHT01.to_vec()],
        [STD_DHT10.to_vec(), STD_DHT11.to_vec()],
    ];
    s.out = vec![0; cap];
    s.outp = 0;
    s.out_len = cap;
    for p in it {
        if s.dec_feed(p) == R::Ok {
            break;
        }
    }
    let j = s.dec_get_jpeg();
    if j.len() < 4 { Vec::new() } else { j }
}
