// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The message layer (`kapp_arq.cpp`): the 4-byte block header and the receive side.

use super::get;
use rusty_air_sdr_mode_kaal::kris;

// ---- message layer (kapp_arq.cpp): 4-byte block header ----
pub const ARQ_HEADER: usize = 4;
pub const ARQ_MAX_MESSAGE: usize = 1 << 23;

pub fn pack_arq_block(offset: u32, last: bool, data: &[u8], cap: usize) -> Option<Vec<u8>> {
    if cap < ARQ_HEADER || data.len() > cap - ARQ_HEADER || data.len() > 255 || offset >= (1 << 23)
    {
        return None;
    }
    let mut out = vec![0u8; cap];
    out[0] = (if last { 0x80 } else { 0 }) | ((offset >> 16) & 0x7F) as u8;
    out[1] = (offset >> 8) as u8;
    out[2] = offset as u8;
    out[3] = data.len() as u8;
    out[ARQ_HEADER..ARQ_HEADER + data.len()].copy_from_slice(data);
    Some(out)
}

/// (offset, last, data).
pub fn unpack_arq_block(b: &[u8]) -> Option<(u32, bool, &[u8])> {
    if b.len() < ARQ_HEADER {
        return None;
    }
    let last = b[0] & 0x80 != 0;
    let off = (u32::from(b[0] & 0x7F) << 16) | (u32::from(b[1]) << 8) | u32::from(b[2]);
    let len = usize::from(b[3]);
    if len > b.len() - ARQ_HEADER {
        return None;
    }
    Some((off, last, &b[ARQ_HEADER..ARQ_HEADER + len]))
}

/// The ACK payload: SNR code (6 bits) and a bitmap of 512 blocks.
pub fn decode_ack_payload(d: &[u8]) -> Option<(f32, usize)> {
    if d.len() < 70 {
        return None;
    }
    let bits = kris::unpack_bits(&d[..70]);
    let code = get(&bits, 6) as i32;
    let ok = bits[6..6 + 512].iter().filter(|&&b| b == 1).count();
    Some((code as f32 - 10.0, ok))
}

/// Receive side of the selective-repeat message layer (`ArqReceiver`): bytes placed by offset; complete when [0, total) is covered.
#[derive(Default)]
pub struct Assembly {
    buf: Vec<u8>,
    have: std::collections::BTreeMap<u32, u32>,
    total: Option<u32>,
}

impl Assembly {
    pub fn add(&mut self, off: u32, last: bool, data: &[u8]) {
        let end = off as usize + data.len();
        if end > ARQ_MAX_MESSAGE {
            return;
        }
        if self.buf.len() < end {
            self.buf.resize(end, 0);
        }
        self.buf[off as usize..end].copy_from_slice(data);
        self.add_interval(off, end as u32);
        if last {
            self.total = Some(end as u32);
        }
    }

    fn add_interval(&mut self, mut a: u32, mut b: u32) {
        if a >= b {
            return;
        }
        let over: Vec<(u32, u32)> = self
            .have
            .range(..=b)
            .filter(|(_, e)| **e >= a)
            .map(|(s, e)| (*s, *e))
            .collect();
        for (s, e) in over {
            self.have.remove(&s);
            a = a.min(s);
            b = b.max(e);
        }
        self.have.insert(a, b);
    }

    pub fn complete(&self) -> bool {
        match self.total {
            Some(t) => self.have.len() == 1 && self.have.get(&0) == Some(&t),
            None => false,
        }
    }

    pub fn message(&self) -> &[u8] {
        let t = self.total.unwrap_or(0) as usize;
        &self.buf[..t.min(self.buf.len())]
    }

    pub fn bytes(&self) -> usize {
        self.have.iter().map(|(a, b)| (b - a) as usize).sum()
    }
}
