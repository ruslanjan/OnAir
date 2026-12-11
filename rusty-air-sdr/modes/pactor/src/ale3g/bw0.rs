// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! 3G-ALE BW0 (link setup): the LE PDUs, the BW0 coding, the burst receiver and the test generator (port of
//! core/src/hfutil/hfu_ale3g.cpp). Clean-room from the text of MIL-STD-188-141B Appendix C: C.5.1.2 (interleaver),
//! C.5.1.3 (BW0: 256-symbol TLC/AGC guard, 384-symbol acquisition preamble, 26 payload bits, tail-biting K = 7 rate
//! 1/2 code, 4 x 13 interleaver, 16-ary Walsh symbols repeated 4 times, PN spreading), C.5.1.8 and C.5.2.2.

use super::common::*;
use super::tables::{PN, PRE0, TLC};
use std::f64::consts::PI;
use std::sync::OnceLock;

const N_PRE: usize = 384;
const N_DATA: usize = 832;

/// One 3G-ALE PDU or traffic report.
#[derive(Clone, Debug, Default)]
pub struct Pdu {
    pub bits: u64,
    pub crc_ok: bool,
    pub typ: String,
    /// The burst waveform, 0 .. 4.
    pub waveform: u8,
    pub text: String,
    pub data: Vec<u8>,
    pub snr_db: f64,
    pub cfo_hz: f64,
}

/// C.4.12 over the first `n_bits` of `bits` (most significant first); a 4-bit or 8-bit CRC.
pub fn ale3g_crc(bits: u32, n_bits: u32, crc_bits: u32) -> u32 {
    let poly = if crc_bits == 4 { 0x0B } else { 0x9B };
    let top = 1u32 << (crc_bits - 1);
    let mask = (1u32 << crc_bits) - 1;
    let mut r = 0u32;
    for i in (0..n_bits).rev() {
        let fb = ((bits >> i) & 1) ^ u32::from(r & top != 0);
        r = (r << 1) & mask;
        if fb != 0 {
            r ^= poly;
        }
    }
    r
}

/// C.5.2.2.2.
pub fn link_id(caller: u32, responder: u32) -> u32 {
    let t1 = caller.wrapping_mul(0x13C6EF);
    let t2 = responder.wrapping_mul(0x13C6EF);
    ((t1 >> 4).wrapping_add(t2 >> 15)) & 0x3F
}

pub fn le_call(called_member: u32, call_type: u32, caller_member: u32, caller_group: u32) -> u32 {
    let b = ((called_member & 63) << 14)
        | ((call_type & 7) << 11)
        | ((caller_member & 63) << 5)
        | (caller_group & 31);
    (b << 4) | ale3g_crc(b, 22, 4)
}
pub fn le_notification(status: u32, caller_member: u32, caller_group: u32) -> u32 {
    le_call(63, status, caller_member, caller_group)
}
pub fn le_handshake(link: u32, command: u32, argument: u32) -> u32 {
    let b = (2 << 16) | ((link & 63) << 10) | ((command & 7) << 7) | (argument & 127);
    (b << 8) | ale3g_crc(b, 18, 8)
}
pub fn le_broadcast(countdown: u32, call_type: u32, channel: u32) -> u32 {
    let b = (0x0E << 13) | ((countdown & 7) << 10) | ((call_type & 7) << 7) | (channel & 127);
    (b << 8) | ale3g_crc(b, 18, 8)
}

fn field(b: u32, hi: u32, n: u32) -> u32 {
    (b >> (hi - n + 1)) & ((1 << n) - 1)
}

fn call_type(t: u32) -> &'static str {
    const N: [&str; 8] = [
        "3G ARQ packet data",
        "HF modem circuit",
        "analog voice circuit",
        "high-quality circuit",
        "unicast ARQ packet",
        "unicast circuit",
        "multicast circuit",
        "control",
    ];
    N[(t & 7) as usize]
}

pub fn parse(b: u32) -> Pdu {
    let b = b & 0x3FF_FFFF;
    let mut p = Pdu {
        bits: b as u64,
        ..Pdu::default()
    };
    let pre = field(b, 25, 2);
    if pre == 0 {
        p.crc_ok = ale3g_crc(b >> 4, 22, 4) == (b & 15);
        let called = field(b, 23, 6);
        let ct = field(b, 17, 3);
        let mem = field(b, 14, 6);
        let grp = field(b, 8, 5);
        if called == 63 {
            const ST: [&str; 8] = [
                "nominal",
                "time server",
                "status 2",
                "status 3",
                "status 4",
                "status 5",
                "commencing EMCON",
                "leaving network",
            ];
            p.typ = "LE_Notification".into();
            p.text = format!(
                "station group {grp} member {mem} (address {}): {}",
                (mem << 5) | grp,
                ST[ct as usize]
            );
        } else {
            p.typ = "LE_Call".into();
            p.text = format!(
                "group {grp} member {mem} (address {}) calls member {called} of group {grp}: {}",
                (mem << 5) | grp,
                call_type(ct)
            );
        }
    } else if pre == 2 {
        p.crc_ok = ale3g_crc(b >> 8, 18, 8) == (b & 255);
        const CMD: [&str; 8] = [
            "continue handshake",
            "commence traffic setup",
            "voice traffic",
            "link release",
            "sync check",
            "command 5",
            "data",
            "abort handshake",
        ];
        let lid = field(b, 23, 6);
        let c = field(b, 17, 3);
        let arg = field(b, 14, 7);
        p.typ = "LE_Handshake".into();
        p.text = match c {
            1..=3 => format!("link {lid:02X}: {}, channel {arg}", CMD[c as usize]),
            0 | 7 => {
                const WHY: [&str; 4] = [
                    "no response",
                    "rejected",
                    "no traffic channel",
                    "low quality",
                ];
                format!(
                    "link {lid:02X}: {}, reason {}",
                    CMD[c as usize],
                    WHY.get(arg as usize).copied().unwrap_or("reserved")
                )
            }
            _ => format!("link {lid:02X}: {}, argument {arg}", CMD[c as usize]),
        };
    } else if field(b, 25, 5) == 0x0E {
        p.crc_ok = ale3g_crc(b >> 8, 18, 8) == (b & 255);
        p.typ = "LE_Broadcast".into();
        p.text = format!(
            "countdown {}, {}, channel {}",
            field(b, 20, 3),
            call_type(field(b, 17, 3)),
            field(b, 14, 7)
        );
    } else {
        p.crc_ok = ale3g_crc(b >> 8, 18, 8) == (b & 255);
        p.typ = "3G-ALE PDU".into();
        p.text = format!("bits {b:07X} (fields not read)");
    }
    p
}

/// Table C-VII: the BW0 interleaver (4 x 13).
fn bw0_order() -> &'static [i32] {
    static O: OnceLock<Vec<i32>> = OnceLock::new();
    O.get_or_init(|| ilv_order(4, 13, 0, 1, 1, 0, 1, 0, 0, 1))
}

/// 26 bits to 52 coded bits in interleaver fetch order.
pub fn bw0_encode(bits26: u32) -> Vec<u8> {
    let p: Vec<u8> = (0..26).map(|i| ((bits26 >> (25 - i)) & 1) as u8).collect();
    let coded = conv_encode(&CODE7, &p, true);
    bw0_order().iter().map(|&o| coded[o as usize]).collect()
}

/// Soft values in fetch order (positive favours 0) to the 26 bits.
pub fn bw0_decode(soft: &[f32]) -> u32 {
    if soft.len() != 52 {
        return 0;
    }
    let mut c = vec![0.0f32; 52];
    for (f, &o) in bw0_order().iter().enumerate() {
        c[o as usize] = soft[f];
    }
    let d = viterbi(&CODE7, &c, true);
    d.iter().fold(0u32, |b, &x| (b << 1) | x as u32)
}

/// One BW0 burst (24 kHz complex, the sub-carrier at +1800 Hz, no noise).
pub fn gen_bw0(bits26: u32, lead_sec: f64, tail_sec: f64) -> Vec<Cf> {
    let mut sy: Vec<u8> = TLC.to_vec();
    sy.extend_from_slice(&PRE0);
    let c = bw0_encode(bits26);
    for g in 0..13 {
        let n = ((c[4 * g] as u32) << 3)
            | ((c[4 * g + 1] as u32) << 2)
            | ((c[4 * g + 2] as u32) << 1)
            | c[4 * g + 3] as u32;
        for i in 0..64 {
            sy.push((walsh_chip(n, (i & 15) as u32) + PN[(64 * g + i) & 255]) & 7);
        }
    }
    modulate(&sy, lead_sec, tail_sec)
}

const HYP: usize = 5;
const SEG: usize = 48;
const STRIDE: i64 = 5;

/// The BW0 burst receiver; takes the output of `Front`.
pub struct Bw0Rx {
    y: Vec<Cf>,
    y0: i64,
    ny: i64,
    scan: i64,
    rh: Vec<Vec<Cf>>,
    cand_m: f64,
    cand_t: i64,
    cand_c: Cf,
    cand_h: usize,
    pub bursts: u64,
    pub good: u64,
    pub cfo_last: f64,
    pub snr_last: f64,
    pub out: Vec<Pdu>,
}

impl Default for Bw0Rx {
    fn default() -> Self {
        Self::new()
    }
}

impl Bw0Rx {
    pub fn new() -> Self {
        let rh = (0..HYP)
            .map(|h| {
                let f = -80.0 + 40.0 * h as f64;
                (0..N_PRE)
                    .map(|k| {
                        let a = -2.0 * PI * f * k as f64 / BAUD;
                        psk8(PRE0[k]).conj() * Cf::new(a.cos() as f32, a.sin() as f32)
                    })
                    .collect()
            })
            .collect();
        Bw0Rx {
            y: Vec::new(),
            y0: 0,
            ny: 0,
            scan: 0,
            rh,
            cand_m: 0.0,
            cand_t: -1,
            cand_c: Cf::default(),
            cand_h: 2,
            bursts: 0,
            good: 0,
            cfo_last: 0.0,
            snr_last: 0.0,
            out: Vec::new(),
        }
    }

    fn at(&self, pos: f64, cfo: f64) -> Cf {
        let i = pos.floor() as i64;
        let fr = (pos - i as f64) as f32;
        let a = i - self.y0;
        if a < 0 || a + 1 >= self.y.len() as i64 {
            return Cf::default();
        }
        let v = self.y[a as usize] * (1.0 - fr) + self.y[a as usize + 1] * fr;
        let ph = -2.0 * PI * cfo * pos / FS;
        v * Cf::new(ph.cos() as f32, ph.sin() as f32)
    }

    fn fit(&self, t: f64, cfo: f64, lo: usize, hi: usize) -> Cf {
        (lo..hi)
            .map(|k| self.at(t + (k * SPS) as f64, cfo) * psk8(PRE0[k]).conj())
            .sum()
    }

    /// Filtered samples from `Front`.
    pub fn push(&mut self, y: &[Cf]) {
        self.y.extend_from_slice(y);
        self.ny += y.len() as i64;
        let need = ((N_PRE + N_DATA) * SPS) as i64 + 8;
        let span = (N_PRE * SPS) as i64 + 2;
        if self.scan < self.y0 + SPS as i64 {
            self.scan = self.y0 + SPS as i64;
        }
        while self.scan + span < self.ny {
            let base = (self.scan - self.y0) as usize;
            let mut q = [0.0f32; 4];
            let mut en = 0.0f32;
            for k in 0..N_PRE {
                let e = self.y[base + k * SPS].norm_sqr();
                en += e;
                q[(k / 96).min(3)] += e;
            }
            let qmax = q.iter().cloned().fold(0.0, f32::max);
            let qmin = q.iter().cloned().fold(f32::MAX, f32::min);
            let (mut m, mut slope, mut h_best) = (0.0f64, Cf::default(), 2);
            // the preamble has a constant envelope: uneven quarters are the start or end of a signal
            if en > 0.0 && qmax < 2.0 * qmin {
                for (h, rh) in self.rh.iter().enumerate() {
                    let mut e = 0.0f64;
                    let (mut prev, mut sl) = (Cf::default(), Cf::default());
                    for j in 0..N_PRE / SEG {
                        let mut sj = Cf::default();
                        for k in j * SEG..(j + 1) * SEG {
                            sj += self.y[base + k * SPS] * rh[k];
                        }
                        e += sj.norm_sqr() as f64;
                        if j > 0 {
                            sl += sj * prev.conj();
                        }
                        prev = sj;
                    }
                    let mh = e / (SEG as f64 * en as f64);
                    if mh > m {
                        m = mh;
                        slope = sl;
                        h_best = h;
                    }
                }
            }
            if m > 0.12 && m > self.cand_m {
                self.cand_m = m;
                self.cand_t = self.scan;
                self.cand_c = slope;
                self.cand_h = h_best;
            }
            // the highest peak within a preamble length (the preamble has side peaks)
            if self.cand_t >= 0 && self.scan > self.cand_t + (N_PRE * SPS) as i64 {
                let t = self.cand_t;
                if t + need >= self.ny {
                    break;
                }
                let f0 = -80.0
                    + 40.0 * self.cand_h as f64
                    + (self.cand_c.arg() as f64) * BAUD / (2.0 * PI * SEG as f64);
                self.cand_m = 0.0;
                self.cand_t = -1;
                self.scan = if self.burst(t, f0) {
                    t + ((N_PRE + N_DATA) * SPS) as i64
                } else {
                    t + STRIDE
                };
                continue;
            }
            self.scan += STRIDE;
        }
        let keep_from = (self.ny - 40_000).min(self.scan - 2000);
        if keep_from > self.y0 + 40_000 {
            self.y.drain(..(keep_from - self.y0) as usize);
            self.y0 = keep_from;
        }
    }

    fn burst(&mut self, t: i64, f0: f64) -> bool {
        let (mut best_t, mut best_e) = (t as f64, -1.0f32);
        for i in 0..=24 {
            let dt = -3.0 + 0.25 * i as f64;
            let e = self.fit(t as f64 + dt, f0, 0, N_PRE).norm();
            if e > best_e {
                best_e = e;
                best_t = t as f64 + dt;
            }
        }
        let mut f = f0;
        for span in [96usize, 192] {
            let a = self.fit(best_t, f, 0, span);
            let b = self.fit(best_t, f, span, 2 * span);
            f += (b * a.conj()).arg() as f64 * BAUD / (2.0 * PI * span as f64);
        }
        let mut hh = self.fit(best_t, f, 0, N_PRE) / N_PRE as f32;
        let er: f64 = (0..N_PRE)
            .map(|k| (self.at(best_t + (k * SPS) as f64, f) - hh * psk8(PRE0[k])).norm_sqr() as f64)
            .sum();
        let noise = (er / N_PRE as f64).max(1e-12);
        let snr = 10.0 * (hh.norm_sqr() as f64 / noise).log10();
        // 13 Walsh symbols of 16 chips repeated four times, coherent, the channel followed from symbol to symbol
        let mut soft = Vec::with_capacity(52);
        for g in 0..13 {
            let z: Vec<Cf> = (0..64)
                .map(|i| {
                    let m = N_PRE + 64 * g + i;
                    self.at(best_t + (m * SPS) as f64, f) * psk8(PN[(64 * g + i) & 255]).conj()
                })
                .collect();
            let mut met = [0.0f32; 16];
            let mut cc = [Cf::default(); 16];
            let mut best = 0;
            for n in 0..16u32 {
                let a: Cf = z
                    .iter()
                    .enumerate()
                    .map(|(i, &v)| {
                        if walsh_chip(n, (i & 15) as u32) != 0 {
                            -v
                        } else {
                            v
                        }
                    })
                    .sum();
                cc[n as usize] = a;
                met[n as usize] = (a * hh.conj()).re;
                if met[n as usize] > met[best] {
                    best = n as usize;
                }
            }
            let scale = (1.0 / (32.0 * noise)) as f32;
            for k in 0..4 {
                let (mut m0, mut m1) = (-1e30f32, -1e30f32);
                for n in 0..16 {
                    if (n >> (3 - k)) & 1 == 1 {
                        m1 = m1.max(met[n]);
                    } else {
                        m0 = m0.max(met[n]);
                    }
                }
                soft.push(((m0 - m1) * scale).clamp(-50.0, 50.0));
            }
            hh = hh * 0.5 + cc[best] / 64.0 * 0.5;
        }
        let mut p = parse(bw0_decode(&soft));
        p.snr_db = snr;
        p.cfo_hz = f;
        // a weak preamble match with a bad CRC is noise
        if (!p.crc_ok && snr < 3.0) || snr < -10.0 || !snr.is_finite() {
            return false;
        }
        self.snr_last = snr;
        self.cfo_last = f;
        self.bursts += 1;
        let ok = p.crc_ok;
        if ok {
            self.good += 1;
        }
        self.out.push(p);
        ok
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pdus_and_coding() {
        let c = le_call(5, 2, 17, 3);
        let p = parse(c);
        assert!(p.crc_ok);
        assert_eq!(p.typ, "LE_Call");
        assert!(
            p.text.contains("member 17") && p.text.contains("calls member 5"),
            "{}",
            p.text
        );
        assert!(parse(le_handshake(link_id(547, 163), 2, 12)).crc_ok);
        assert!(parse(le_broadcast(3, 1, 40)).crc_ok);
        assert!(!parse(c ^ 0x100).crc_ok);
        for v in [c, le_notification(0, 5, 3), 0x2AB_CDEF] {
            let mut s: Vec<f32> = bw0_encode(v)
                .iter()
                .map(|&b| if b != 0 { -1.0 } else { 1.0 })
                .collect();
            s[7] = -s[7];
            assert_eq!(bw0_decode(&s), v & 0x3FF_FFFF);
        }
    }
}
