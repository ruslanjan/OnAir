// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl PacketDemux {
    pub fn reset(&mut self) {
        self.buf.clear();
        self.have = false;
        self.last = None;
    }
    pub(super) fn take(&mut self, p: &[u8], out: &mut Vec<Packet>) {
        self.buf.extend_from_slice(p);
        let mut at = 0usize;
        while self.buf.len() - at >= 6 {
            let h = &self.buf[at..at + 6];
            if self.strict_version && h[0] >> 5 != 0 {
                self.have = false;
                self.buf.clear();
                self.dropped += 1;
                return;
            }
            let len = (((h[4] as usize) << 8) | h[5] as usize) + 7;
            if self.buf.len() - at < len {
                break;
            }
            let apid = ((h[0] as u16 & 7) << 8) | h[1] as u16;
            if apid != 0x7FF || self.keep_idle {
                self.packets += 1;
                out.push(Packet {
                    apid,
                    seq_flag: h[2] >> 6,
                    seq: ((h[2] as u16 & 0x3F) << 8) | h[3] as u16,
                    data: self.buf[at + 6..at + len].to_vec(),
                });
            }
            at += len;
        }
        self.buf.drain(..at);
        if self.buf.len() > MAX_PACKET {
            self.buf.clear();
            self.have = false;
            self.dropped += 1;
        }
    }
    /// One zone: the frame counter, the first header pointer (0x7FF none) and the zone bytes.
    pub fn push(
        &mut self,
        counter: u32,
        counter_mod: u32,
        fhp: usize,
        zone: &[u8],
        out: &mut Vec<Packet>,
    ) {
        if let Some(l) = self.last {
            if counter != (l + 1) % counter_mod {
                if self.have && !self.buf.is_empty() {
                    self.dropped += 1;
                }
                self.have = false;
                self.buf.clear();
            }
        }
        self.last = Some(counter);
        if fhp == 0x7FF {
            if self.have {
                self.take(zone, out);
            }
            return;
        }
        if fhp >= zone.len() {
            return;
        }
        if self.have {
            self.take(&zone[..fhp], out);
        }
        if !self.buf.is_empty() {
            self.dropped += 1;
        }
        self.buf.clear();
        self.have = true;
        self.take(&zone[fhp..], out);
    }
}

impl PacketMux {
    pub fn new(zone: usize) -> Self {
        PacketMux {
            zone,
            ..Default::default()
        }
    }
    pub fn add(&mut self, apid: u16, seq_flag: u8, seq: u16, user: &[u8]) {
        self.starts.push(self.q.len());
        let len = user.len().max(1) - 1;
        self.q.push((1 << 3) | (apid >> 8 & 7) as u8);
        self.q.push(apid as u8);
        self.q.push((seq_flag << 6) | (seq >> 8 & 0x3F) as u8);
        self.q.push(seq as u8);
        self.q.push((len >> 8) as u8);
        self.q.push(len as u8);
        if user.is_empty() {
            self.q.push(0);
        } else {
            self.q.extend_from_slice(user);
        }
    }
    pub fn waiting(&self) -> usize {
        self.q.len()
    }
    /// Pad the last zone with an idle packet.
    pub fn flush(&mut self) {
        let z = self.zone;
        let mut pad = z - self.q.len() % z;
        if pad == z && !self.q.is_empty() {
            return;
        }
        if pad < 7 {
            pad += z;
        }
        let fill = vec![0x55u8; pad - 6];
        self.add(0x7FF, 3, 0, &fill);
    }
    /// The next zone and its first header pointer, None when less than a zone waits.
    pub fn next(&mut self) -> Option<(usize, Vec<u8>)> {
        let z = self.zone;
        if self.q.len() < z {
            return None;
        }
        let fhp = self
            .starts
            .iter()
            .copied()
            .find(|&s| s < z)
            .unwrap_or(0x7FF);
        let zone: Vec<u8> = self.q.drain(..z).collect();
        self.starts = self
            .starts
            .iter()
            .filter(|&&s| s >= z)
            .map(|s| s - z)
            .collect();
        Some((fhp, zone))
    }
}

pub(super) fn id_length(bps: u32) -> u32 {
    if bps <= 8 {
        3
    } else if bps <= 16 {
        4
    } else {
        5
    }
}

pub(super) fn map_residual(x: i64, xhat: i64, xmax: i64) -> u32 {
    let d = x - xhat;
    let theta = xhat.min(xmax - xhat);
    if d >= 0 && d <= theta {
        (2 * d) as u32
    } else if d < 0 && -d <= theta {
        (-2 * d - 1) as u32
    } else {
        (theta + d.abs()) as u32
    }
}

pub(super) fn unmap_residual(m: u32, xhat: i64, xmax: i64) -> i64 {
    let theta = xhat.min(xmax - xhat);
    if m as i64 <= 2 * theta {
        if m & 1 != 0 {
            xhat - (m as i64 + 1) / 2
        } else {
            xhat + m as i64 / 2
        }
    } else {
        let a = m as i64 - theta;
        if xhat - theta == 0 {
            xhat + a
        } else {
            xhat - a
        }
    }
}

impl BitRd<'_> {
    pub(super) fn get(&mut self, k: u32) -> u32 {
        let mut v = 0u32;
        for _ in 0..k {
            if self.pos >= self.p.len() * 8 {
                self.bad = true;
                return 0;
            }
            v = (v << 1) | ((self.p[self.pos >> 3] >> (7 - (self.pos & 7))) & 1) as u32;
            self.pos += 1;
        }
        v
    }
    pub(super) fn fs(&mut self) -> u32 {
        let mut z = 0u32;
        loop {
            if self.pos >= self.p.len() * 8 {
                self.bad = true;
                return 0;
            }
            let b = (self.p[self.pos >> 3] >> (7 - (self.pos & 7))) & 1;
            self.pos += 1;
            if b != 0 {
                return z;
            }
            z += 1;
            if z > (1 << 20) {
                self.bad = true;
                return 0;
            }
        }
    }
    pub(super) fn align(&mut self) {
        self.pos = (self.pos + 7) & !7;
    }
}

impl BitWr {
    pub(super) fn put(&mut self, v: u32, k: u32) {
        for i in (0..k).rev() {
            if self.fill == 0 {
                self.out.push(0);
            }
            if (v >> i) & 1 != 0 {
                if let Some(l) = self.out.last_mut() {
                    *l |= 0x80 >> self.fill;
                }
            }
            self.fill = (self.fill + 1) & 7;
        }
    }
    pub(super) fn fs(&mut self, z: u32) {
        for _ in 0..z {
            self.put(0, 1);
        }
        self.put(1, 1);
    }
    pub(super) fn align(&mut self) {
        self.fill = 0;
    }
}

/// Decodes up to `samples` samples (each reference sample interval byte aligned, as SZIP). Returns
/// the samples decoded (fewer when the data ran out or were corrupt).
pub fn rice_decode(input: &[u8], p: &RiceParams, samples: usize) -> Vec<u16> {
    let bps = p.bits_per_sample.clamp(1, 16);
    let j = p.block_size.clamp(1, 64);
    let rsi_b = p.rsi_blocks.clamp(1, 4096);
    let id_len = id_length(bps);
    let id_uncomp = (1u32 << id_len) - 1;
    let xmax = (1i64 << bps) - 1;
    let mut br = BitRd {
        p: input,
        pos: 0,
        bad: false,
    };
    let samples = samples.min(1 << 24);
    let mut out = Vec::with_capacity(samples);
    let mut res = vec![0u32; rsi_b * j];
    while out.len() < samples {
        let left = samples - out.len();
        let want = (rsi_b * j).min(left.div_ceil(j) * j);
        let blocks = want / j;
        let mut got = 0usize;
        let mut b = 0usize;
        while b < blocks && !br.bad {
            let reference = p.preprocess && b == 0;
            let base = b * j;
            let id = br.get(id_len);
            if id == 0 {
                let se = br.get(1);
                if reference {
                    res[base] = br.get(bps);
                }
                if se != 0 {
                    let mut i = if reference { 1 } else { 0 };
                    while i < j {
                        let m = br.fs();
                        if m > SE_MAX || br.bad {
                            br.bad = true;
                            break;
                        }
                        let mut s = 0u32;
                        while (s + 1) * (s + 2) / 2 <= m {
                            s += 1;
                        }
                        let bb = m - s * (s + 1) / 2;
                        let aa = s - bb;
                        if i & 1 == 0 {
                            res[base + i] = aa;
                            i += 1;
                            if i < j {
                                res[base + i] = bb;
                                i += 1;
                            }
                        } else {
                            res[base + i] = bb;
                            i += 1;
                        }
                    }
                    b += 1;
                } else {
                    let f = br.fs() as usize;
                    let mut zb = f + 1;
                    if zb == ROS {
                        zb = (blocks - b).min(SEGMENT - (b % SEGMENT));
                    } else if zb > ROS {
                        zb -= 1;
                    }
                    zb = zb.min(blocks - b).max(1);
                    let from = if reference { 1 } else { 0 };
                    for v in res[base + from..base + zb * j].iter_mut() {
                        *v = 0;
                    }
                    b += zb;
                }
            } else if id == id_uncomp {
                for i in 0..j {
                    res[base + i] = br.get(bps);
                }
                b += 1;
            } else {
                let k = id - 1;
                let mut i0 = 0;
                if reference {
                    res[base] = br.get(bps);
                    i0 = 1;
                }
                for i in i0..j {
                    let f = br.fs();
                    res[base + i] = if k < 32 {
                        f.checked_shl(k).unwrap_or(0)
                    } else {
                        0
                    };
                }
                if k > 0 {
                    for i in i0..j {
                        res[base + i] |= br.get(k);
                    }
                }
                b += 1;
            }
            if !br.bad {
                got = b.min(blocks) * j;
            }
        }
        let take = got.min(want).min(left);
        if p.preprocess {
            let mut x = 0i64;
            for (i, &r) in res.iter().enumerate().take(take) {
                x = if i == 0 {
                    (r as i64).min(xmax)
                } else {
                    unmap_residual(r, x, xmax)
                };
                x = x.clamp(0, xmax);
                out.push(x as u16);
            }
        } else {
            for &r in res.iter().take(take) {
                out.push((r as i64).min(xmax) as u16);
            }
        }
        if br.bad || got < want {
            break;
        }
        if p.byte_align_rsi {
            br.align();
        }
    }
    out
}
