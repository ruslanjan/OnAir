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
    pub(super) fn blank(mode: Mode) -> Ssdv {
        Ssdv {
            typ: 0,
            pkt_size_payload: 0,
            pkt_size_crcdata: 0,
            pkt_size: PKT_SIZE,
            width: 0,
            height: 0,
            callsign: 0,
            image_id: 0,
            packet_id: 0,
            mcu_mode: 0,
            mcu_id: 0,
            mcu_count: 0,
            quality: 0,
            packet_mcu_id: 0,
            packet_mcu_offset: 0,
            in_skip: 0,
            workbits: 0,
            worklen: 0,
            out: Vec::new(),
            outp: 0,
            out_len: 0,
            out_stuff: false,
            outbits: 0,
            outlen: 0,
            state: St::Marker,
            marker: 0,
            marker_len: 0,
            marker_data: Vec::new(),
            greyscale: false,
            component: 0,
            ycparts: 0,
            mcupart: 0,
            acpart: 0,
            dc: [0; 3],
            adc: [0; 3],
            acrle: 0,
            accrle: 0,
            dri: 0,
            mode,
            reset_mcu: 0,
            next_reset_mcu: 0,
            needbits: 0,
            stbl_len: 0,
            sdht: Default::default(),
            sdqt: Default::default(),
            ddht: [
                [STD_DHT00.to_vec(), STD_DHT01.to_vec()],
                [STD_DHT10.to_vec(), STD_DHT11.to_vec()],
            ],
            ddqt: Default::default(),
        }
    }

    pub(super) fn set_packet_conf(&mut self) {
        self.pkt_size_payload = match self.typ {
            TYPE_NOFEC => self.pkt_size - HEADER - CRC_LEN,
            _ => self.pkt_size - HEADER - CRC_LEN - RS_LEN,
        };
        self.pkt_size_crcdata = HEADER + self.pkt_size_payload - 1;
    }

    pub(super) fn sdqt_v(&self) -> i32 {
        let t = &self.sdqt[(self.component != 0) as usize];
        *t.get(1 + self.acpart.min(63) as usize).unwrap_or(&1) as i32
    }
    pub(super) fn ddqt_v(&self) -> i32 {
        let t = &self.ddqt[(self.component != 0) as usize];
        (*t.get(1 + self.acpart.min(63) as usize).unwrap_or(&1) as i32).max(1)
    }
    pub(super) fn aadj(&self, i: i32) -> i32 {
        if self.sdqt_v() == self.ddqt_v() {
            i
        } else {
            irdiv(i, self.ddqt_v())
        }
    }
    pub(super) fn uadj(&self, i: i32) -> i32 {
        if self.sdqt_v() == self.ddqt_v() {
            i
        } else {
            i.saturating_mul(self.sdqt_v())
        }
    }
    pub(super) fn badj(&self, i: i32) -> i32 {
        if self.sdqt_v() == self.ddqt_v() {
            i
        } else {
            irdiv(i.saturating_mul(self.sdqt_v()), self.ddqt_v())
        }
    }

    pub(super) fn dht_lookup(&self) -> std::result::Result<(u8, u32), R> {
        let dht = &self.sdht[(self.acpart != 0) as usize][(self.component != 0) as usize];
        if dht.len() < 17 {
            return Err(R::Error);
        }
        let mut code: u32 = 0;
        let mut ss = 17;
        for cw in 1..=16u32 {
            if cw > self.worklen {
                return Err(R::FeedMe);
            }
            for _ in 0..dht[cw as usize] {
                if (self.workbits >> (self.worklen - cw)) as u32 == code {
                    return dht.get(ss).map(|&s| (s, cw)).ok_or(R::Error);
                }
                ss += 1;
                code += 1;
            }
            code <<= 1;
        }
        Err(R::Error)
    }

    pub(super) fn dht_lookup_symbol(&self, symbol: u8) -> Option<(u32, u32)> {
        let dht = &self.ddht[(self.acpart != 0) as usize][(self.component != 0) as usize];
        let mut code = 0u32;
        let mut ss = 17;
        for cw in 1..=16u32 {
            for _ in 0..*dht.get(cw as usize)? {
                if *dht.get(ss)? == symbol {
                    return Some((code, cw));
                }
                ss += 1;
                code += 1;
            }
            code <<= 1;
        }
        None
    }

    pub(super) fn outbits(&mut self, bits: u32, length: u32) -> R {
        if length > 0 {
            self.outbits = (self.outbits << length) | (bits as u64 & ((1u64 << length) - 1));
            self.outlen += length;
        }
        while self.outlen >= 8 && self.out_len > 0 {
            let b = (self.outbits >> (self.outlen - 8)) as u8;
            if let Some(o) = self.out.get_mut(self.outp) {
                *o = b;
            }
            self.outp += 1;
            self.outlen -= 8;
            self.out_len -= 1;
            if self.out_stuff && b == 0xFF {
                self.outbits &= (1u64 << self.outlen) - 1;
                self.outlen += 8;
            }
        }
        // keep the bit buffer bounded when the output is full
        if self.outlen > 48 {
            self.outlen = 48;
            self.outbits &= (1u64 << 48) - 1;
        }
        if self.out_len > 0 {
            R::Ok
        } else {
            R::BufferFull
        }
    }

    pub(super) fn outbits_sync(&mut self) -> R {
        let b = self.outlen % 8;
        if b != 0 {
            self.outbits(0xFF, 8 - b)
        } else {
            R::Ok
        }
    }

    pub(super) fn out_jpeg_int(&mut self, rle: u32, value: i32) {
        let (intbits, intlen) = jpeg_encode_int(value);
        let (hb, hl) = self
            .dht_lookup_symbol((((rle & 15) << 4) | (intlen as u32 & 0x0F)) as u8)
            .unwrap_or((0, 0));
        self.outbits(hb, hl);
        if intlen > 0 {
            self.outbits(intbits as u32, intlen.min(16) as u32);
        }
    }

    pub(super) fn dc_reset_part(&self) -> bool {
        self.reset_mcu == self.mcu_id && (self.mcupart == 0 || self.mcupart >= self.ycparts)
    }

    pub(super) fn process(&mut self) -> R {
        if self.state == St::Huff {
            if self.mcupart == 0 && self.acpart == 0 && self.next_reset_mcu > self.reset_mcu {
                self.reset_mcu = self.next_reset_mcu;
            }
            let (symbol, width) = match self.dht_lookup() {
                Ok(v) => v,
                Err(r) => return r,
            };
            let c = self.component.min(2);
            if self.acpart == 0 {
                if symbol == 0 {
                    if self.dc_reset_part() {
                        if self.mode == Mode::Encoding {
                            self.out_jpeg_int(0, self.adc[c]);
                        } else {
                            self.out_jpeg_int(0, -self.dc[c]);
                            self.dc[c] = 0;
                        }
                    } else {
                        self.out_jpeg_int(0, 0);
                    }
                    self.acpart += 1;
                } else {
                    self.state = St::Int;
                    self.needbits = symbol as u32;
                }
            } else {
                self.acrle = 0;
                if symbol == 0x00 {
                    self.out_jpeg_int(0, 0);
                    self.acpart = 64;
                } else if symbol == 0xF0 {
                    self.out_jpeg_int(15, 0);
                    self.acpart += 16;
                } else {
                    self.state = St::Int;
                    self.acrle = (symbol >> 4) as u32;
                    self.acpart += self.acrle;
                    self.needbits = (symbol & 0x0F) as u32;
                }
            }
            if self.needbits > 16 {
                return R::Error;
            }
            self.worklen -= width;
            self.workbits &= (1u64 << self.worklen) - 1;
        } else if self.state == St::Int {
            if self.worklen < self.needbits {
                return R::FeedMe;
            }
            let raw = (self.workbits >> (self.worklen - self.needbits)) as i32;
            let mut i = jpeg_int(raw, self.needbits);
            let c = self.component.min(2);
            if self.acpart == 0 {
                if self.dc_reset_part() {
                    if self.mode == Mode::Encoding {
                        self.dc[c] = self.dc[c].saturating_add(self.uadj(i));
                        self.adc[c] = self.aadj(self.dc[c]);
                        self.out_jpeg_int(0, self.adc[c]);
                    } else {
                        self.out_jpeg_int(0, i.saturating_sub(self.dc[c]));
                        self.dc[c] = i;
                    }
                } else if self.mode == Mode::Decoding {
                    self.dc[c] = self.dc[c].saturating_add(self.uadj(i));
                    self.out_jpeg_int(0, i);
                } else {
                    self.dc[c] = self.dc[c].saturating_add(self.uadj(i));
                    i = self.aadj(self.dc[c]);
                    self.out_jpeg_int(0, i.saturating_sub(self.adc[c]));
                    self.adc[c] = i;
                }
            } else {
                i = self.badj(i);
                if i != 0 {
                    self.accrle += self.acrle;
                    while self.accrle >= 16 {
                        self.out_jpeg_int(15, 0);
                        self.accrle -= 16;
                    }
                    self.out_jpeg_int(self.accrle, i);
                    self.accrle = 0;
                } else if self.acpart >= 63 {
                    // the AC value got reduced to 0 in the table conversion
                    self.out_jpeg_int(0, 0);
                    self.accrle = 0;
                } else {
                    self.accrle += self.acrle + 1;
                }
            }
            self.acpart += 1;
            self.state = St::Huff;
            self.worklen -= self.needbits;
            self.workbits &= (1u64 << self.worklen) - 1;
        }

        if self.acpart >= 64 {
            self.mcupart += 1;
            if self.greyscale && self.mcupart == self.ycparts {
                // greyscale pictures: pad the 2x1 MCUs with empty colour blocks
                while self.mcupart < self.ycparts + 2 {
                    self.component = (self.mcupart - self.ycparts + 1) as usize;
                    self.acpart = 0;
                    self.out_jpeg_int(0, 0);
                    self.acpart = 1;
                    self.out_jpeg_int(0, 0);
                    self.mcupart += 1;
                }
            }
            if self.mcupart >= self.ycparts + 2 {
                self.mcupart = 0;
                self.mcu_id += 1;
                if self.mcu_id >= self.mcu_count {
                    self.outbits_sync();
                    return R::Eoi;
                }
                if self.mode == Mode::Encoding && self.packet_mcu_id == 0xFFFF {
                    // the first MCU of each packet is byte aligned
                    self.outbits_sync();
                    self.next_reset_mcu = self.mcu_id;
                    self.packet_mcu_id = self.mcu_id as u16;
                    self.packet_mcu_offset = (self.pkt_size_payload as i64 - self.out_len as i64
                        + (self.outlen as i64 + 7) / 8)
                        as u8;
                }
                if self.dri > 0 && self.mcu_id > 0 && self.mcu_id.is_multiple_of(self.dri) {
                    self.state = St::Marker;
                    return R::FeedMe;
                }
            }
            self.component = if self.mcupart < self.ycparts {
                0
            } else {
                (self.mcupart - self.ycparts + 1) as usize
            };
            self.acpart = 0;
            self.accrle = 0;
        }
        if self.out_len == 0 {
            return R::BufferFull;
        }
        R::Ok
    }

    // -------------------------------------------------------------------------------------------- encoder markers

    pub(super) fn have_marker(&mut self) -> R {
        match self.marker {
            J_SOF0 | J_SOS | J_DRI | J_DHT | J_DQT => {
                if self.marker_len > TBL_LEN + HBUFF_LEN - self.stbl_len.min(TBL_LEN + HBUFF_LEN) {
                    return R::Error;
                }
                self.marker_data.clear();
                self.state = St::MarkerData;
                if self.marker_len == 0 {
                    return self.have_marker_data();
                }
            }
            J_SOF2 => return R::Error,
            J_EOI => self.state = St::Eoi,
            J_RST0..=J_RST7 => {
                self.dc = [0; 3];
                self.mcupart = 0;
                self.acpart = 0;
                self.component = 0;
                self.acrle = 0;
                self.accrle = 0;
                self.workbits = 0;
                self.worklen = 0;
                self.state = St::Huff;
            }
            _ => {
                self.in_skip = self.marker_len;
                self.state = St::Marker;
            }
        }
        R::Ok
    }

    pub(super) fn have_marker_data(&mut self) -> R {
        let d = std::mem::take(&mut self.marker_data);
        let r = self.marker_data_inner(&d);
        self.marker_data = d;
        r
    }
}
