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

impl Ssdv {
    pub(super) fn marker_data_inner(&mut self, d: &[u8]) -> R {
        let g = |i: usize| d.get(i).copied().unwrap_or(0);
        match self.marker {
            J_SOF0 => {
                self.width = ((g(3) as u32) << 8) | g(4) as u32;
                self.height = ((g(1) as u32) << 8) | g(2) as u32;
                if g(0) != 8 || (g(5) != 1 && g(5) != 3) {
                    return R::Error;
                }
                if self.width > 4080
                    || self.height > 4080
                    || self.width & 15 != 0
                    || self.height & 15 != 0
                {
                    return R::Error;
                }
                for i in 0..g(5) as usize {
                    let f = g(i * 3 + 7);
                    if i == 0 {
                        (self.mcu_mode, self.ycparts) = match f {
                            0x22 => (0, 4),
                            0x12 => (1, 2),
                            0x21 => (2, 2),
                            0x11 => (3, 1),
                            _ => return R::Error,
                        };
                    } else if f != 0x11 {
                        return R::Error;
                    }
                }
                if g(5) == 1 {
                    // greyscale pictures are turned into 2x1 colour pictures
                    self.greyscale = true;
                    self.mcu_mode = 2;
                    self.ycparts = 2;
                }
                let l = match self.mcu_mode {
                    0 => (self.width >> 4) * (self.height >> 4),
                    1 => (self.width >> 4) * (self.height >> 3),
                    2 => (self.width >> 3) * (self.height >> 4),
                    _ => (self.width >> 3) * (self.height >> 3),
                };
                if l > 0xFFFF {
                    return R::Error;
                }
                self.mcu_count = l;
            }
            J_SOS => {
                let n = g(0);
                if n != 1 && n != 3 {
                    return R::Error;
                }
                if self.sdqt[0].is_empty() || (n > 1 && self.sdqt[1].is_empty()) {
                    return R::Error;
                }
                if self.sdht[0][0].is_empty()
                    || (n > 1 && self.sdht[0][1].is_empty())
                    || self.sdht[1][0].is_empty()
                    || (n > 1 && self.sdht[1][1].is_empty())
                {
                    return R::Error;
                }
                self.state = St::Huff;
                return R::Ok;
            }
            J_DHT => {
                self.stbl_len += d.len();
                let mut p = 0;
                while p < d.len() {
                    let j = 17 + (1..=16).map(|i| g(p + i) as usize).sum::<usize>();
                    if p + j > d.len() {
                        return R::Error;
                    }
                    let t = d[p..p + j].to_vec();
                    match d[p] {
                        0x00 => self.sdht[0][0] = t,
                        0x01 => self.sdht[0][1] = t,
                        0x10 => self.sdht[1][0] = t,
                        0x11 => self.sdht[1][1] = t,
                        _ => {}
                    }
                    p += j;
                }
            }
            J_DQT => {
                self.stbl_len += d.len();
                let mut p = 0;
                while p < d.len() {
                    if p + 65 > d.len() {
                        return R::Error;
                    }
                    match d[p] {
                        0x00 => self.sdqt[0] = d[p..p + 65].to_vec(),
                        0x01 => self.sdqt[1] = d[p..p + 65].to_vec(),
                        _ => {}
                    }
                    p += 65;
                }
            }
            J_DRI => self.dri = ((g(0) as u32) << 8) + g(1) as u32,
            _ => {}
        }
        self.state = St::Marker;
        R::Ok
    }

    pub(super) fn enc_set_buffer(&mut self) {
        self.out = vec![0; self.pkt_size];
        self.outp = HEADER;
        self.out_len = self.pkt_size_payload;
        self.outbits(0, 0);
    }

    /// One packet from the input (C `ssdv_enc_get_packet`). `pos` is the read position in `jpeg`.
    pub(super) fn enc_get_packet(
        &mut self,
        jpeg: &[u8],
        pos: &mut usize,
    ) -> std::result::Result<Option<[u8; PKT_SIZE]>, ()> {
        if self.state == St::Eoi {
            return Ok(None);
        }
        if self.out_len == 0 {
            self.enc_set_buffer();
        }
        while *pos < jpeg.len() {
            let b = jpeg[*pos];
            *pos += 1;
            if self.in_skip > 0 {
                self.in_skip -= 1;
                continue;
            }
            match self.state {
                St::Marker => {
                    self.marker = (self.marker << 8) | b as u16;
                    if self.marker == J_TEM || (J_RST0..=J_EOI).contains(&self.marker) {
                        self.marker_len = 0;
                        if self.have_marker() != R::Ok {
                            return Err(());
                        }
                    } else if (J_SOF0..=J_COM).contains(&self.marker) {
                        self.marker_len = 0;
                        self.state = St::MarkerLen;
                        self.needbits = 16;
                    }
                }
                St::MarkerLen => {
                    self.marker_len = (self.marker_len << 8) | b as usize;
                    self.needbits = self.needbits.saturating_sub(8);
                    if self.needbits == 0 {
                        if self.marker_len < 2 {
                            return Err(());
                        }
                        self.marker_len -= 2;
                        if self.have_marker() != R::Ok {
                            return Err(());
                        }
                    }
                }
                St::MarkerData => {
                    self.marker_data.push(b);
                    if self.marker_data.len() >= self.marker_len && self.have_marker_data() != R::Ok
                    {
                        return Err(());
                    }
                }
                St::Huff | St::Int => {
                    if b == 0xFF {
                        self.in_skip += 1;
                    }
                    self.workbits = (self.workbits << 8) | b as u64;
                    self.worklen += 8;
                    if self.worklen > 56 {
                        return Err(());
                    }
                    let r = loop {
                        let r = self.process();
                        if r != R::Ok {
                            break r;
                        }
                    };
                    if r == R::BufferFull || r == R::Eoi {
                        return Ok(Some(self.finish_packet(r == R::Eoi)));
                    } else if r != R::FeedMe {
                        return Err(());
                    }
                }
                St::Eoi => {}
            }
        }
        // the input ended before the last MCU (as the C++ driver: no packet from what is left)
        Ok(None)
    }

    pub(super) fn finish_packet(&mut self, eoi: bool) -> [u8; PKT_SIZE] {
        let mut mcu_id = self.packet_mcu_id;
        let mut mcu_offset = self.packet_mcu_offset;
        if mcu_offset != 0xFF && mcu_offset as usize >= self.pkt_size_payload {
            // the first MCU begins in the next packet
            mcu_id = 0xFFFF;
            mcu_offset = 0xFF;
            self.packet_mcu_offset = self
                .packet_mcu_offset
                .wrapping_sub(self.pkt_size_payload as u8);
        } else {
            self.packet_mcu_id = 0xFFFF;
            self.packet_mcu_offset = 0xFF;
        }
        let o = &mut self.out;
        o[0] = 0x55;
        o[1] = 0x66 + self.typ;
        o[2..6].copy_from_slice(&self.callsign.to_be_bytes());
        o[6] = self.image_id;
        o[7..9].copy_from_slice(&self.packet_id.to_be_bytes());
        o[9] = (self.width >> 4) as u8;
        o[10] = (self.height >> 4) as u8;
        o[11] =
            ((self.quality.wrapping_sub(4) & 7) << 3) | ((eoi as u8) << 2) | (self.mcu_mode & 3);
        o[12] = mcu_offset;
        o[13..15].copy_from_slice(&mcu_id.to_be_bytes());
        // fill what is left of the payload with noise
        let mut l = 0u8;
        let end = HEADER + self.pkt_size_payload;
        for v in &mut o[self.outp.min(end)..end] {
            l = l.wrapping_mul(245).wrapping_add(45);
            *v = l;
        }
        let x = crc32(&o[1..1 + self.pkt_size_crcdata]);
        let i = 1 + self.pkt_size_crcdata;
        o[i..i + 4].copy_from_slice(&x.to_be_bytes());
        if self.typ == TYPE_NORMAL {
            let mut parity = [0u8; 32];
            rs8::encode(&o[1..], &mut parity, PKT_SIZE - self.pkt_size);
            o[i + 4..i + 36].copy_from_slice(&parity);
        }
        self.packet_id = self.packet_id.wrapping_add(1);
        if eoi {
            self.state = St::Eoi;
        }
        let mut p = [0u8; PKT_SIZE];
        p.copy_from_slice(&o[..PKT_SIZE]);
        self.out_len = 0;
        p
    }

    // -------------------------------------------------------------------------------------------- decoder

    pub(super) fn write_marker(&mut self, id: u16, data: &[u8]) {
        self.outbits(id as u32, 16);
        if !data.is_empty() {
            self.outbits(data.len() as u32 + 2, 16);
            for &b in data {
                self.outbits(b as u32, 8);
            }
        }
    }

    pub(super) fn out_headers(&mut self) {
        self.write_marker(J_SOI, &[]);
        self.write_marker(J_APP0, &APP0);
        let q0 = self.ddqt[0].clone();
        let q1 = self.ddqt[1].clone();
        self.write_marker(J_DQT, &q0);
        self.write_marker(J_DQT, &q1);
        let f = match self.mcu_mode {
            0 => 0x22,
            1 => 0x12,
            2 => 0x21,
            _ => 0x11,
        };
        let b = [
            8,
            (self.height >> 8) as u8,
            self.height as u8,
            (self.width >> 8) as u8,
            self.width as u8,
            3,
            1,
            f,
            0x00,
            2,
            0x11,
            0x01,
            3,
            0x11,
            0x01,
        ];
        self.write_marker(J_SOF0, &b);
        self.write_marker(J_DHT, &STD_DHT00);
        self.write_marker(J_DHT, &STD_DHT10);
        self.write_marker(J_DHT, &STD_DHT01);
        self.write_marker(J_DHT, &STD_DHT11);
        self.write_marker(J_SOS, &SOS);
    }

    pub(super) fn empty_block(&mut self) {
        self.component = if self.mcupart < self.ycparts {
            0
        } else {
            (self.mcupart - self.ycparts + 1) as usize
        };
        self.acpart = 0;
        self.out_jpeg_int(0, 0);
        self.acpart = 1;
        self.out_jpeg_int(0, 0);
    }

    pub(super) fn fill_gap(&mut self, next_mcu: u32) {
        if self.mcupart > 0 || self.acpart > 0 {
            if self.acpart > 0 {
                self.out_jpeg_int(0, 0);
                self.mcupart += 1;
            }
            while self.mcupart < self.ycparts + 2 {
                self.empty_block();
                self.mcupart += 1;
            }
            self.mcu_id += 1;
        }
        let next = next_mcu.min(self.mcu_count);
        while self.mcu_id < next {
            self.mcupart = 0;
            while self.mcupart < self.ycparts + 2 {
                self.empty_block();
                self.mcupart += 1;
            }
            self.mcu_id += 1;
            if self.out_len == 0 {
                break;
            }
        }
    }

    pub(super) fn dec_feed(&mut self, packet: &[u8; PKT_SIZE]) -> R {
        let packet_id = u16::from_be_bytes([packet[7], packet[8]]);
        self.packet_mcu_offset = packet[12];
        self.packet_mcu_id = u16::from_be_bytes([packet[13], packet[14]]);
        if self.packet_mcu_id != 0xFFFF {
            self.next_reset_mcu = self.packet_mcu_id as u32;
        }
        let mut i = 0usize;
        if self.packet_id == 0 && self.out_len == self.out.len() {
            // the first packet: the JPEG headers
            self.typ = packet[1].wrapping_sub(0x66);
            self.callsign = u32::from_be_bytes([packet[2], packet[3], packet[4], packet[5]]);
            self.image_id = packet[6];
            self.width = (packet[9] as u32) << 4;
            self.height = (packet[10] as u32) << 4;
            self.mcu_count = packet[9] as u32 * packet[10] as u32;
            self.quality = ((packet[11] >> 3) & 7) ^ 4;
            self.mcu_mode = packet[11] & 3;
            self.set_packet_conf();
            self.sdqt = [
                load_standard_dqt(&STD_DQT0, self.quality),
                load_standard_dqt(&STD_DQT1, self.quality),
            ];
            self.ddqt = self.sdqt.clone();
            match self.mcu_mode {
                0 => self.ycparts = 4,
                1 | 2 => {
                    self.ycparts = 2;
                    self.mcu_count *= 2;
                }
                _ => {
                    self.ycparts = 1;
                    self.mcu_count *= 4;
                }
            }
            self.out_headers();
            self.out_stuff = true;
        }
        if packet_id != self.packet_id {
            if packet_id < self.packet_id {
                // only packets in order
                return R::FeedMe;
            }
            // one or more packets were lost
            if self.packet_mcu_id == 0xFFFF {
                return R::FeedMe;
            }
            self.fill_gap(self.packet_mcu_id as u32);
            i = self.packet_mcu_offset as usize;
            self.state = St::Huff;
            self.component = 0;
            self.mcupart = 0;
            self.acpart = 0;
            self.accrle = 0;
            self.packet_id = packet_id;
        }
        while i < self.pkt_size_payload {
            if i == self.packet_mcu_offset as usize {
                // the first MCU in a packet is byte aligned: old bits are dropped
                self.workbits = 0;
                self.worklen = 0;
                if self.mcu_id != self.packet_mcu_id as u32 {
                    return R::FeedMe;
                }
            }
            let b = packet[HEADER + i];
            self.workbits = (self.workbits << 8) | b as u64;
            self.worklen += 8;
            if self.worklen > 56 {
                return R::Error;
            }
            let r = loop {
                let r = self.process();
                if r != R::Ok {
                    break r;
                }
            };
            match r {
                R::BufferFull => return R::Error,
                R::Eoi => return R::Ok,
                R::FeedMe => {}
                _ => return R::Error,
            }
            i += 1;
        }
        self.packet_id = self.packet_id.wrapping_add(1);
        R::FeedMe
    }

    pub(super) fn dec_get_jpeg(&mut self) -> Vec<u8> {
        if self.mcu_id < self.mcu_count {
            self.fill_gap(self.mcu_count);
        }
        self.outbits_sync();
        self.out_stuff = false;
        self.write_marker(J_EOI, &[]);
        let n = self.outp.min(self.out.len());
        self.out.truncate(n);
        std::mem::take(&mut self.out)
    }
}

/// Encode a baseline JPEG into SSDV packets (C `ssdv_enc_*`). `quality` 0..7. Empty on a JPEG SSDV cannot take
/// (progressive, dimensions not a multiple of 16, over 4080 pixels, unusual sampling).
pub fn encode_packets(
    jpeg: &[u8],
    call: &str,
    image_id: u8,
    quality: u8,
    no_fec: bool,
) -> Vec<[u8; PKT_SIZE]> {
    let mut s = Ssdv::blank(Mode::Encoding);
    s.image_id = image_id;
    s.callsign = encode_callsign(call);
    s.typ = if no_fec { TYPE_NOFEC } else { TYPE_NORMAL };
    s.quality = quality.min(7);
    s.pkt_size = PKT_SIZE;
    s.set_packet_conf();
    s.ddqt = [
        load_standard_dqt(&STD_DQT0, s.quality),
        load_standard_dqt(&STD_DQT1, s.quality),
    ];
    s.packet_mcu_id = 0;
    s.packet_mcu_offset = 0;
    s.enc_set_buffer();
    let mut pos = 0;
    let mut out = Vec::new();
    for _ in 0..100_000 {
        match s.enc_get_packet(jpeg, &mut pos) {
            Ok(Some(p)) => out.push(p),
            Ok(None) => break,
            Err(()) => return Vec::new(),
        }
    }
    out
}
