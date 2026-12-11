// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Bluetooth LE 1M advertising, the part Remote ID needs: CRC-24, whitening and packet bits (after `core/src/ble/ble_proto.cpp`),
//! a GFSK modulator for the test signal, and a demodulator for advertising packets on one channel of a wide capture.
//!
//! Demodulator: the channel is mixed to 0 Hz and decimated to 4 Msps (4 samples per bit), FM discriminated and integrated over
//! one bit at every sample position. The preamble and the advertising access address (40 bits) are hunted at every phase with
//! up to 3 bit errors, the carrier offset taken out by the mean over the last 40 bits; the best phase reads the PDU, which is
//! de-whitened for the channel (all three advertising channels when it is not known) and kept when its CRC-24 holds.

use crate::util::clean;
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_dsp::FirDecimator;
use std::collections::VecDeque;
use std::f64::consts::TAU;

pub const ADV_ACCESS: u32 = 0x8E89_BED6;
pub const ADV_NONCONN_IND: u8 = 2;
pub const CRC_INIT: u32 = 0x55_5555;
const MAX_PDU: usize = 2 + 37;

/// RF channel index to MHz.
pub fn channel_mhz(ch: u32) -> f64 {
    match ch {
        37 => 2402.0,
        38 => 2426.0,
        39 => 2480.0,
        0..=10 => 2404.0 + 2.0 * f64::from(ch),
        _ => 2428.0 + 2.0 * (f64::from(ch) - 11.0),
    }
}

/// CRC-24 (vol 6 part B 3.1.1), the LFSR held reversed: bit 0 is the bit that goes out first.
pub fn crc24(d: &[u8], init: u32) -> u32 {
    let mut s = 0u32;
    for i in 0..24 {
        if init >> i & 1 != 0 {
            s |= 1 << (23 - i);
        }
    }
    for &b in d {
        let mut c = b;
        for _ in 0..8 {
            let nb = (s ^ u32::from(c)) & 1;
            c >>= 1;
            s >>= 1;
            if nb != 0 {
                s |= 1 << 23;
                s ^= 0x5A_6000;
            }
        }
    }
    s
}

/// Whitening (x^7 + x^4 + 1, position 0 one and positions 1 - 6 the channel index), in place; it is its own inverse.
pub fn whiten(d: &mut [u8], channel: u32) {
    let mut w = (channel as u8).reverse_bits() | 2;
    for v in d.iter_mut() {
        let mut m = 1u16;
        while m < 256 {
            if w & 0x80 != 0 {
                w ^= 0x11;
                *v ^= m as u8;
            }
            w <<= 1;
            m <<= 1;
        }
    }
}

/// Header + payload of a PDU.
pub fn make_pdu(typ: u8, tx_random: bool, payload: &[u8]) -> Vec<u8> {
    let mut p = vec![
        (typ & 0x0F) | if tx_random { 0x40 } else { 0 },
        payload.len() as u8,
    ];
    p.extend_from_slice(payload);
    p
}

/// The air bits of a packet (preamble, access address, whitened PDU and CRC), in transmission order.
pub fn packet_bits(pdu: &[u8], channel: u32) -> Vec<u8> {
    let mut air = pdu.to_vec();
    let c = crc24(pdu, CRC_INIT);
    air.extend_from_slice(&[c as u8, (c >> 8) as u8, (c >> 16) as u8]);
    whiten(&mut air, channel);
    let pre: u8 = if ADV_ACCESS & 1 != 0 { 0x55 } else { 0xAA };
    let mut bits: Vec<u8> = (0..8).map(|i| pre >> i & 1).collect();
    bits.extend((0..32).map(|i| (ADV_ACCESS >> i & 1) as u8));
    bits.extend(air.iter().flat_map(|v| (0..8).map(move |i| v >> i & 1)));
    bits
}

/// GFSK (BT 0.5, h 0.5) at `rate`, 1 Mbit/s, with a carrier offset; a few bit times of ramp on both ends.
pub fn modulate(bits: &[u8], rate: f64, cfo_hz: f64, clock_ppm: f64) -> Vec<Complex32> {
    let tb = (1.0 + clock_ppm * 1e-6) / 1e6;
    let sps = rate * tb;
    let lead = 4.0;
    let n = ((bits.len() as f64 + 2.0 * lead) * sps) as usize;
    let sigma = 0.265 * sps; // Gaussian BT 0.5, in samples
    let half = (3.0 * sigma).ceil() as i64;
    let g: Vec<f64> = (-half..=half)
        .map(|k| (-0.5 * (k as f64 / sigma).powi(2)).exp())
        .collect();
    let gs: f64 = g.iter().sum();
    let nrz: Vec<f64> = (0..n)
        .map(|i| {
            let k = (i as f64 / sps - lead).floor();
            let k = k.clamp(0.0, bits.len() as f64 - 1.0) as usize;
            if bits[k] != 0 { 1.0 } else { -1.0 }
        })
        .collect();
    let mut ph = 0.0f64;
    let ramp = (lead * sps * 0.5) as usize;
    (0..n as i64)
        .map(|i| {
            let s: f64 = (-half..=half)
                .map(|k| g[(k + half) as usize] * nrz[(i + k).clamp(0, n as i64 - 1) as usize])
                .sum::<f64>()
                / gs;
            ph = (ph + TAU * (250e3 * s + cfo_hz) / rate) % TAU;
            let i = i as usize;
            let a = if i < ramp {
                i as f64 / ramp as f64
            } else if n - 1 - i < ramp {
                (n - 1 - i) as f64 / ramp as f64
            } else {
                1.0
            };
            Complex32::new((a * ph.cos()) as f32, (a * ph.sin()) as f32)
        })
        .collect()
}

/// A good advertising packet.
#[derive(Clone, Debug)]
pub struct Adv {
    pub pdu_type: u8,
    pub tx_random: bool,
    /// AdvA as sent (least significant byte first).
    pub addr: [u8; 6],
    pub data: Vec<u8>,
    pub channel: u32,
    /// Power over the noise floor, dB.
    pub snr_db: f32,
}

/// "C6:12:34:56:78:9A" from an address sent least significant byte first.
pub fn addr_text(a: &[u8; 6]) -> String {
    a.iter()
        .rev()
        .map(|b| format!("{b:02X}"))
        .collect::<Vec<_>>()
        .join(":")
}

const SPS: usize = 4;
const RING: usize = 4096;
const SYNC_BITS: u32 = 40;
const READ_BITS: usize = (MAX_PDU + 3) * 8;
const CHASE: usize = 8;

/// The advertising demodulator for one channel of a 20 Msps capture (see the module text).
pub struct BleDemod {
    in_rate: f64,
    lo_step: Complex32,
    lo: Complex32,
    lo_n: u32,
    dec: FirDecimator<Complex32>,
    tmp: Vec<Complex32>,
    /// The channel index for de-whitening (0: unknown, try 37, 38 and 39).
    pub channel: u32,
    pattern: u64,
    prev: Complex32,
    n: i64,
    dring: [f32; SPS],
    s: f32,
    d160: [f32; 160],
    dsum: f32,
    raw: Vec<f32>,
    mean: Vec<f32>,
    pw: Vec<f32>,
    reg: [u64; SPS],
    grp: Option<(i64, i64, u32, f32)>,
    jobs: VecDeque<i64>,
    inhibit: i64,
    noise: VecDeque<f64>,
    blk: (f64, usize),
    nf: f64,
    pub packets: u64,
    pub bad: u64,
}

impl BleDemod {
    /// `in_rate`: the capture's rate (a multiple of 4 Msps); `offset_hz`: where the channel lies in it.
    pub fn new(in_rate: f64, offset_hz: f64, channel: u32) -> BleDemod {
        let factor = ((in_rate / 4e6).round() as usize).max(1);
        let w = -TAU * offset_hz / in_rate;
        let bits = packet_bits(&[0, 0], 37);
        let pattern = bits[..SYNC_BITS as usize]
            .iter()
            .fold(0u64, |a, &b| a << 1 | u64::from(b));
        BleDemod {
            in_rate,
            lo_step: Complex32::new(w.cos() as f32, w.sin() as f32),
            lo: Complex32::new(1.0, 0.0),
            lo_n: 0,
            dec: FirDecimator::with_taps(
                factor,
                rusty_air_sdr_dsp::fir::lowpass_taps((0.65e6 / in_rate) as f32, (0.5e6 / in_rate) as f32),
            ),
            tmp: Vec::new(),
            channel,
            pattern,
            prev: Complex32::new(1.0, 0.0),
            n: 0,
            dring: [0.0; SPS],
            s: 0.0,
            d160: [0.0; 160],
            dsum: 0.0,
            raw: vec![0.0; RING],
            mean: vec![0.0; RING],
            pw: vec![0.0; RING],
            reg: [0; SPS],
            grp: None,
            jobs: VecDeque::new(),
            inhibit: 0,
            noise: VecDeque::new(),
            blk: (0.0, 0),
            nf: 0.0,
            packets: 0,
            bad: 0,
        }
    }

    pub fn rate(&self) -> f64 {
        self.in_rate
    }

    /// Feeds capture samples; good packets go to `out`.
    pub fn feed(&mut self, x: &[Complex32], out: &mut Vec<Adv>) {
        let mut m = std::mem::take(&mut self.tmp);
        m.clear();
        for &v in x {
            m.push(clean(v) * self.lo);
            self.lo *= self.lo_step;
            self.lo_n += 1;
            if self.lo_n >= 1024 {
                self.lo_n = 0;
                self.lo /= self.lo.norm().max(1e-6);
            }
        }
        let mut y = Vec::with_capacity(m.len() / 4 + 1);
        self.dec.process(&m, &mut y);
        self.tmp = m;
        for v in y {
            self.step(v, out);
        }
    }

    fn step(&mut self, x: Complex32, out: &mut Vec<Adv>) {
        let rm = RING as i64 - 1;
        let pw = x.norm_sqr();
        let z = x * self.prev.conj();
        self.prev = x;
        let d = z.im.atan2(z.re);
        let p = (self.n & 3) as usize;
        self.s += d - self.dring[p];
        self.dring[p] = d;
        let q = (self.n % 160) as usize;
        self.dsum += d - self.d160[q];
        self.d160[q] = d;
        if self.n & 0xFFFF == 0 {
            self.s = self.dring.iter().sum();
            self.dsum = self.d160.iter().sum();
        }
        let mean = self.dsum * SPS as f32 / 160.0;
        let r = (self.n & rm) as usize;
        self.raw[r] = self.s;
        self.mean[r] = mean;
        self.pw[r] = pw;
        self.blk.0 += f64::from(pw);
        self.blk.1 += 1;
        if self.blk.1 >= 4000 {
            self.noise.push_back(self.blk.0 / self.blk.1 as f64);
            self.blk = (0.0, 0);
            if self.noise.len() > 100 {
                self.noise.pop_front();
            }
            let mut v: Vec<f64> = self.noise.iter().copied().collect();
            v.sort_by(f64::total_cmp);
            self.nf = v[v.len() / 10];
        }
        let reg = &mut self.reg[p];
        *reg = (*reg << 1 | u64::from(self.s - mean > 0.0)) & ((1 << SYNC_BITS) - 1);
        let e = (*reg ^ self.pattern).count_ones();
        if e <= 3 && self.n >= self.inhibit && self.n > 200 {
            let conf: f32 = (0..SYNC_BITS as i64)
                .map(|k| (self.raw[((self.n - 4 * k) & rm) as usize] - mean).abs())
                .sum();
            match self.grp {
                None => self.grp = Some((self.n, self.n, e, conf)),
                Some((n0, _, be, bc)) if e < be || (e == be && conf > bc) => {
                    self.grp = Some((n0, self.n, e, conf))
                }
                _ => {}
            }
        }
        if let Some((n0, best, _, _)) = self.grp
            && self.n >= n0 + SPS as i64
        {
            self.grp = None;
            self.jobs.push_back(best);
            self.inhibit = best + 8 * SPS as i64;
        }
        while let Some(&end) = self.jobs.front() {
            if self.n < end + (SPS * READ_BITS) as i64 {
                break;
            }
            self.jobs.pop_front();
            self.read(end, out);
        }
        self.n += 1;
    }

    fn read(&mut self, end: i64, out: &mut Vec<Adv>) {
        let rm = RING as i64 - 1;
        let off = self.mean[(end & rm) as usize];
        let mut soft = [0f32; READ_BITS];
        let mut air = [0u8; MAX_PDU + 3];
        for k in 0..READ_BITS {
            let q = ((end + (SPS * (k + 1)) as i64) & rm) as usize;
            soft[k] = self.raw[q] - off;
            if soft[k] > 0.0 {
                air[k >> 3] |= 1 << (k & 7);
            }
        }
        let chans: &[u32] = if self.channel == 0 {
            &[37, 38, 39]
        } else {
            std::slice::from_ref(&self.channel)
        };
        for &ch in chans {
            let mut b0 = air;
            whiten(&mut b0, ch);
            let len0 = b0[1] as usize;
            if !(6..=37).contains(&len0) {
                continue;
            }
            // Chase decoding: the CHASE weakest bits of the packet flipped in the order of their summed margins; the
            // CRC-24 accepts at most one (a wrong pick is about 255 in 2^24)
            let nbits = (5 + len0) * 8;
            let mut weak: Vec<(f32, usize)> = (0..nbits).map(|k| (soft[k].abs(), k)).collect();
            weak.sort_by(|a, b| a.0.total_cmp(&b.0));
            weak.truncate(CHASE);
            let mut masks: Vec<(f32, u32)> = (0..1u32 << weak.len())
                .map(|m| {
                    (
                        (0..weak.len())
                            .filter(|j| m >> j & 1 != 0)
                            .map(|j| weak[j].0)
                            .sum(),
                        m,
                    )
                })
                .collect();
            masks.sort_by(|a, b| a.0.total_cmp(&b.0));
            let mut found = None;
            for &(_, m) in &masks {
                let mut b = b0;
                for (j, &(_, k)) in weak.iter().enumerate() {
                    if m >> j & 1 != 0 {
                        b[k >> 3] ^= 1 << (k & 7);
                    }
                }
                let len = b[1] as usize;
                if !(6..=37).contains(&len) {
                    continue;
                }
                let c = crc24(&b[..2 + len], CRC_INIT);
                if b[2 + len..5 + len] == [c as u8, (c >> 8) as u8, (c >> 16) as u8] {
                    found = Some(b);
                    break;
                }
            }
            let Some(b) = found else {
                continue;
            };
            let len = b[1] as usize;
            let pw: f64 = (0..(SPS * (5 + len) * 8) as i64)
                .map(|i| f64::from(self.pw[((end + i) & rm) as usize]))
                .sum::<f64>()
                / (SPS * (5 + len) * 8) as f64;
            let snr = if self.nf > 0.0 {
                10.0 * ((pw - self.nf).max(self.nf * 0.01) / self.nf).log10()
            } else {
                0.0
            };
            self.packets += 1;
            out.push(Adv {
                pdu_type: b[0] & 15,
                tx_random: b[0] & 0x40 != 0,
                addr: [b[2], b[3], b[4], b[5], b[6], b[7]],
                data: b[8..2 + len].to_vec(),
                channel: ch,
                snr_db: snr as f32,
            });
            self.inhibit = self.inhibit.max(end + (SPS * (5 + len) * 8) as i64);
            return;
        }
        self.bad += 1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc_whiten_and_loopback() {
        // whitening is its own inverse; the CRC of a PDU followed by its CRC is consistent
        let mut d = [1u8, 2, 3, 4, 5];
        whiten(&mut d, 38);
        assert_ne!(d, [1, 2, 3, 4, 5]);
        whiten(&mut d, 38);
        assert_eq!(d, [1, 2, 3, 4, 5]);
        let pdu = make_pdu(
            ADV_NONCONN_IND,
            true,
            &[0x9A, 0x78, 0x56, 0x34, 0x12, 0xC6, 2, 1, 6],
        );
        let bits = packet_bits(&pdu, 38);
        let mut x = vec![Complex32::default(); 4000];
        let mut b = modulate(&bits, 20e6, 30e3, 0.0);
        crate::util::mix(&mut b, -6e6, 20e6, 0);
        x.extend(b);
        x.extend(vec![Complex32::default(); 8000]);
        let mut dm = BleDemod::new(20e6, -6e6, 38);
        let mut out = Vec::new();
        dm.feed(&x, &mut out);
        assert_eq!(out.len(), 1);
        assert_eq!(addr_text(&out[0].addr), "C6:12:34:56:78:9A");
        assert_eq!(out[0].data, vec![2, 1, 6]);
    }
}
