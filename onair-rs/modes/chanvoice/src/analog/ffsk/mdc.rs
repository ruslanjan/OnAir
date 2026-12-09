// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Motorola MDC-1200: CRC, encoder and decoder.

use super::*;

pub(super) const MDC_SYNC: [u8; 5] = [0x07, 0x09, 0x2A, 0x44, 0x6F];
pub(super) const MASK40: u64 = (1 << 40) - 1;

/// One MDC-1200 packet.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MdcPacket {
    pub op: u8,
    pub arg: u8,
    pub unit: u16,
    /// A double packet: `extra` holds the second block's four data bytes.
    pub dbl: bool,
    pub extra: [u8; 4],
}

impl MdcPacket {
    pub fn op_text(&self) -> String {
        if self.op == 0x01 {
            let w = match self.arg {
                0x80 => " (start of transmission)",
                0x00 => " (end of transmission)",
                _ => "",
            };
            format!("PTT ID{w}")
        } else {
            format!(
                "op 0x{:02X} arg 0x{:02X}{}",
                self.op,
                self.arg,
                if self.dbl { " (double packet)" } else { "" }
            )
        }
    }
}

/// CRC-16 of MDC-1200: polynomial 0x1021 reflected, start 0, final xor 0xFFFF.
pub fn mdc_crc(d: &[u8]) -> u16 {
    let mut crc = 0u16;
    for &b in d {
        crc ^= b as u16;
        for _ in 0..8 {
            crc = if crc & 1 != 0 {
                (crc >> 1) ^ 0x8408
            } else {
                crc >> 1
            };
        }
    }
    crc ^ 0xFFFF
}

pub(super) fn mdc_sync_pattern() -> u64 {
    let mut p = 0u64;
    let mut prev = 1u64;
    for i in 0..40 {
        let b = ((MDC_SYNC[i / 8] >> (7 - i % 8)) & 1) as u64;
        p = (p << 1) | (b ^ prev);
        prev = b;
    }
    p
}

pub(super) fn mdc_block_bits(d7: &[u8; 7]) -> [u8; 112] {
    let mut data = [0u8; 14];
    data[..7].copy_from_slice(d7);
    let mut csr = [0u8; 7];
    for i in 0..7 {
        for j in 0..8 {
            for k in (1..7).rev() {
                csr[k] = csr[k - 1];
            }
            csr[0] = (data[i] >> j) & 1;
            data[i + 7] |= ((csr[0] + csr[2] + csr[5] + csr[6]) & 1) << j;
        }
    }
    let mut out = [0u8; 112];
    for n in 0..112 {
        out[16 * (n % 7) + n / 7] = (data[n / 8] >> (n % 8)) & 1;
    }
    out
}

pub(super) fn mdc_data(b: [u8; 4]) -> [u8; 7] {
    let c = mdc_crc(&b);
    [b[0], b[1], b[2], b[3], c as u8, (c >> 8) as u8, 0]
}

/// The burst as 48 kHz audio: `lead_bytes` of 0x55 (7 on the air), the sync and the data.
pub fn mdc_encode(p: &MdcPacket, amp: f32, lead_bytes: usize) -> Vec<f32> {
    let mut bits = Vec::new();
    for _ in 0..lead_bytes {
        bits.extend((0..8).rev().map(|k| (0x55u8 >> k) & 1));
    }
    for s in MDC_SYNC {
        bits.extend((0..8).rev().map(|k| (s >> k) & 1));
    }
    bits.extend(mdc_block_bits(&mdc_data([
        p.op,
        p.arg,
        (p.unit >> 8) as u8,
        p.unit as u8,
    ])));
    if p.dbl {
        bits.extend(mdc_block_bits(&mdc_data(p.extra)));
    }
    let mut prev = 0u8;
    let hz: Vec<f64> = bits
        .iter()
        .map(|&b| {
            let f = if b != prev { 1800.0 } else { 1200.0 };
            prev = b;
            f
        })
        .collect();
    tones(hz.into_iter(), amp)
}

#[derive(Clone, Copy)]
pub(super) struct MdcPhase {
    pub(super) reg: u64,
    pub(super) state: u8,
    pub(super) got: usize,
    pub(super) blk: [u8; 112],
    pub(super) first: MdcPacket,
    pub(super) carry: u8,
}

impl Default for MdcPhase {
    fn default() -> Self {
        MdcPhase {
            reg: 0,
            state: 0,
            got: 0,
            blk: [0; 112],
            first: MdcPacket::default(),
            carry: 1,
        }
    }
}

/// MDC-1200 decoder on 48 kHz flat discriminator audio.
pub struct MdcDecoder {
    pub(super) sl: Slicer,
    pub(super) ph: [MdcPhase; PHASES],
    pub(super) pat: u64,
    pub(super) last: Option<(MdcPacket, u64)>,
    pub crc_bad: u64,
    pub(super) out: Vec<MdcPacket>,
}

impl Default for MdcDecoder {
    fn default() -> Self {
        Self::new()
    }
}

impl MdcDecoder {
    pub fn new() -> Self {
        MdcDecoder {
            sl: Slicer::new(),
            ph: [MdcPhase::default(); PHASES],
            pat: mdc_sync_pattern(),
            last: None,
            crc_bad: 0,
            out: Vec::new(),
        }
    }
    pub fn reset(&mut self) {
        self.sl.reset();
        self.ph = [MdcPhase::default(); PHASES];
        self.last = None;
    }

    fn block(bits: &[u8; 112]) -> Option<[u8; 14]> {
        let mut d = [0u8; 14];
        for n in 0..112 {
            if bits[16 * (n % 7) + n / 7] != 0 {
                d[n / 8] |= 1 << (n % 8);
            }
        }
        (mdc_crc(&d[..4]) == u16::from_le_bytes([d[4], d[5]])).then_some(d)
    }

    fn emit(out: &mut Vec<MdcPacket>, last: &mut Option<(MdcPacket, u64)>, p: MdcPacket, t: u64) {
        if let Some((lp, lt)) = last
            && *lp == p
            && t.saturating_sub(*lt) < 2400
        {
            return;
        }
        *last = Some((p, t));
        out.push(p);
    }

    /// Feed audio; the packets found are returned (each burst once).
    pub fn feed(&mut self, x: &[f32]) -> Vec<MdcPacket> {
        for &v in x {
            let (ph, pat, last, out, bad) = (
                &mut self.ph,
                self.pat,
                &mut self.last,
                &mut self.out,
                &mut self.crc_bad,
            );
            self.sl.push(v, |p, xbit, t| {
                let s = &mut ph[p];
                let xbit = u8::from(xbit);
                s.reg = (s.reg << 1) | xbit as u64;
                if s.state == 0 {
                    if ((s.reg ^ pat) & MASK40).count_ones() <= 3 {
                        s.state = 1;
                        s.got = 0;
                        s.carry = 1;
                    }
                    return;
                }
                s.blk[s.got] = xbit;
                s.got += 1;
                if s.got < 112 {
                    return;
                }
                let mut bits = [0u8; 112];
                let mut prev = s.carry;
                for k in 0..112 {
                    prev ^= s.blk[k];
                    bits[k] = prev;
                }
                let d = Self::block(&bits);
                match (d, s.state) {
                    (Some(d), 1) => {
                        let pk = MdcPacket {
                            op: d[0],
                            arg: d[1],
                            unit: u16::from_be_bytes([d[2], d[3]]),
                            ..Default::default()
                        };
                        if pk.op == 0x35 || pk.op == 0x55 {
                            s.first = MdcPacket { dbl: true, ..pk };
                            s.carry = prev;
                            s.state = 2;
                            s.got = 0;
                        } else {
                            Self::emit(out, last, pk, t);
                            s.state = 0;
                            s.reg = 0;
                        }
                    }
                    (Some(d), _) => {
                        let mut pk = s.first;
                        pk.extra.copy_from_slice(&d[..4]);
                        Self::emit(out, last, pk, t);
                        s.state = 0;
                        s.reg = 0;
                    }
                    (None, st) => {
                        if st == 1 {
                            *bad += 1;
                        } else {
                            Self::emit(out, last, s.first, t);
                        }
                        s.state = 0;
                        s.reg = 0;
                    }
                }
            });
        }
        std::mem::take(&mut self.out)
    }
}

// ------------------------------------------------------------------------------------------------ FleetSync
