// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The generator: Modbus and DNP3 frames on the air.

use super::*;

// ---------------------------------------------------------------- test signals (written again, not from the receiver)

/// A reflected CRC-16 computed the long way: bytes bit-reversed, MSB-first shift register, result reversed.
pub fn crc_long(p: &[u8], poly: u16, init: u16, xor_out: u16) -> u16 {
    let mut c = init.reverse_bits();
    for &v in p {
        c ^= (v.reverse_bits() as u16) << 8;
        for _ in 0..8 {
            c = if c & 0x8000 != 0 {
                (c << 1) ^ poly
            } else {
                c << 1
            };
        }
    }
    c.reverse_bits() ^ xor_out
}

pub fn mb(addr: u8, fc: u8, data: &[u8], break_crc: bool) -> Vec<u8> {
    let mut f = vec![addr, fc];
    f.extend_from_slice(data);
    let mut c = crc_long(&f, 0x8005, 0xFFFF, 0);
    if break_crc {
        c ^= 0x0100;
    }
    f.extend(c.to_le_bytes());
    f
}

pub fn mb_read_req(addr: u8, fc: u8, start: u16, qty: u16) -> Vec<u8> {
    let mut d = start.to_be_bytes().to_vec();
    d.extend(qty.to_be_bytes());
    mb(addr, fc, &d, false)
}

pub fn mb_reg_resp(addr: u8, fc: u8, regs: &[u16]) -> Vec<u8> {
    let mut d = vec![(2 * regs.len()) as u8];
    for r in regs {
        d.extend(r.to_be_bytes());
    }
    mb(addr, fc, &d, false)
}

/// One DNP3 link frame with its CRCs.
pub fn dnp_link(ctrl: u8, dst: u16, src: u16, ud: &[u8], break_block: i32) -> Vec<u8> {
    let mut f = vec![0x05, 0x64, (5 + ud.len()) as u8, ctrl];
    f.extend(dst.to_le_bytes());
    f.extend(src.to_le_bytes());
    let c = crc_long(&f, 0x3D65, 0, 0xFFFF);
    f.extend(c.to_le_bytes());
    for (blk, ch) in ud.chunks(16).enumerate() {
        f.extend_from_slice(ch);
        let mut c = crc_long(ch, 0x3D65, 0, 0xFFFF);
        if blk as i32 == break_block {
            c ^= 1;
        }
        f.extend(c.to_le_bytes());
    }
    f
}

/// An application fragment through the transport layer: segments of at most 249 octets, unconfirmed user data.
pub fn dnp_app(from_master: bool, dst: u16, src: u16, app: &[u8], mut tseq: u8) -> Vec<Vec<u8>> {
    let ctrl = if from_master { 0x80 } else { 0 } | 0x40 | 4;
    let mut out = Vec::new();
    let mut i = 0;
    loop {
        let k = 249.min(app.len() - i);
        let (fir, fin) = (i == 0, i + k >= app.len());
        let mut ud = vec![if fin { 0x80 } else { 0 } | if fir { 0x40 } else { 0 } | (tseq & 0x3F)];
        tseq = tseq.wrapping_add(1);
        ud.extend_from_slice(&app[i..i + k]);
        out.push(dnp_link(ctrl, dst, src, &ud, -1));
        i += k;
        if k == 0 || i >= app.len() {
            break;
        }
    }
    out
}

/// Async framing to bits: start, 8 data bits LSB first, parity (0 none, 1 even, 2 odd), stop.
pub fn uart_bits(b: &[u8], parity: i32) -> Vec<u8> {
    let mut o = Vec::new();
    for &v in b {
        o.push(0);
        let mut ones = 0;
        for i in 0..8 {
            let x = (v >> i) & 1;
            o.push(x);
            ones += x as i32;
        }
        if parity == 1 {
            o.push((ones & 1) as u8);
        }
        if parity == 2 {
            o.push((ones & 1 == 0) as u8);
        }
        o.push(1);
    }
    o
}

/// HDLC: flags, the payload and its FCS LSB first with zero insertion, flags; NRZI optional (a 0 is a change).
pub fn hdlc_bits(payload: &[u8], nrzi: bool) -> Vec<u8> {
    let mut f = payload.to_vec();
    f.extend(crc_long(payload, 0x1021, 0xFFFF, 0xFFFF).to_le_bytes());
    let mut d = Vec::new();
    let flag = |d: &mut Vec<u8>| (0..8).for_each(|i| d.push((0x7Eu8 >> i) & 1));
    for _ in 0..8 {
        flag(&mut d);
    }
    let mut ones = 0;
    for v in f {
        for i in 0..8 {
            let x = (v >> i) & 1;
            d.push(x);
            if x == 1 {
                ones += 1;
                if ones == 5 {
                    d.push(0);
                    ones = 0;
                }
            } else {
                ones = 0;
            }
        }
    }
    for _ in 0..4 {
        flag(&mut d);
    }
    if !nrzi {
        return d;
    }
    let mut lev = 1;
    d.into_iter()
        .map(|x| {
            if x == 0 {
                lev ^= 1;
            }
            lev
        })
        .collect()
}

#[derive(Clone, Copy)]
pub struct Phy {
    /// 0 audio FSK (tones on FM), 1 2-FSK, 2 4-FSK.
    pub kind: i32,
    pub mark_hz: f64,
    pub space_hz: f64,
    pub fm_dev_hz: f64,
    pub twist_db: f64,
    pub bit_rate: f64,
    pub dev_hz: f64,
    pub invert: bool,
    pub bt: f64,
    pub preamble_bits: usize,
    pub tail_bits: usize,
}

impl Phy {
    pub fn afsk(bell: bool) -> Self {
        Phy {
            kind: 0,
            mark_hz: if bell { 1200.0 } else { 1300.0 },
            space_hz: if bell { 2200.0 } else { 2100.0 },
            fm_dev_hz: 3000.0,
            twist_db: 0.0,
            bit_rate: 1200.0,
            dev_hz: 2400.0,
            invert: false,
            bt: 0.5,
            preamble_bits: 48,
            tail_bits: 16,
        }
    }
    pub fn fsk(kind: i32, rate: f64, dev: f64) -> Self {
        Phy {
            kind,
            bit_rate: rate,
            dev_hz: dev,
            preamble_bits: if kind == 2 { 96 } else { 64 },
            ..Phy::afsk(true)
        }
    }
}

#[derive(Clone, Copy)]
pub struct Air {
    pub fs: f64,
    pub offset: f64,
    pub drift: f64,
    pub amp: f64,
    /// Carrier to noise density, dB-Hz (200: no noise).
    pub cn0: f64,
    pub clock_ppm: f64,
    pub continuous: bool,
    pub seed: u64,
}

impl Default for Air {
    fn default() -> Self {
        Air {
            fs: RATE,
            offset: 0.0,
            drift: 0.0,
            amp: 1.0,
            cn0: 200.0,
            clock_ppm: 0.0,
            continuous: false,
            seed: 1,
        }
    }
}

/// Bursts of bits with gaps after each, FM with audio FSK or direct 2-FSK / 4-FSK (Gaussian-like shaping by two boxcars).
pub fn render(
    p: &Phy,
    a: &Air,
    bursts: &[(Vec<u8>, f64)],
    lead: f64,
    tail: f64,
) -> (Vec<C32>, Vec<f64>) {
    let fs = a.fs;
    let rate = p.bit_rate * (1.0 + a.clock_ppm * 1e-6);
    let bps = if p.kind == 2 { 2 } else { 1 };
    let sym_rate = rate / bps as f64;
    let mut f: Vec<f32> = Vec::new();
    let mut on: Vec<bool> = Vec::new();
    let mut ends = Vec::new();
    let idle = |f: &mut Vec<f32>, on: &mut Vec<bool>, sec: f64| {
        let n = (sec * fs) as usize;
        f.extend(std::iter::repeat_n(1e9f32, n));
        on.extend(std::iter::repeat_n(a.continuous, n));
    };
    idle(&mut f, &mut on, lead);
    for (bits, gap) in bursts {
        let mut all: Vec<u8> = Vec::new();
        if p.kind != 0 {
            for i in 0..p.preamble_bits {
                all.push(if p.kind == 1 {
                    (i & 1 == 0) as u8
                } else {
                    (i & 3 != 0) as u8
                });
            }
            all.extend([1; 12]);
        } else {
            all.extend(std::iter::repeat_n(1, p.preamble_bits));
        }
        let pre = all.len();
        all.extend_from_slice(bits);
        all.extend(std::iter::repeat_n(1, p.tail_bits));
        if bps == 2 && all.len() % 2 == 1 {
            all.push(1);
        }
        let n_sym = all.len() / bps;
        let n0 = f.len();
        let n = (n_sym as f64 / sym_rate * fs).ceil() as usize;
        ends.push(n0 as f64 / fs + (pre + bits.len()) as f64 / rate);
        for i in 0..n {
            let k = (n_sym - 1).min((i as f64 / fs * sym_rate) as usize);
            let mut v = if bps == 1 {
                if all[k] == 1 { 1.0 } else { -1.0 }
            } else {
                let (b0, b1) = (all[2 * k], all[2 * k + 1]);
                match (b0, b1) {
                    (0, 1) => 1.0,
                    (0, _) => 1.0 / 3.0,
                    (_, 1) => -1.0,
                    _ => -1.0 / 3.0,
                }
            };
            if p.kind != 0 && p.invert {
                v = -v;
            }
            f.push(v);
            on.push(true);
        }
        idle(&mut f, &mut on, *gap);
    }
    idle(&mut f, &mut on, tail);
    // async idle is all ones: 2-FSK mark, 4-FSK dibit 11 (-3)
    let idle_lev: f32 = if p.kind == 2 { -1.0 } else { 1.0 };
    for v in f.iter_mut() {
        if *v > 1e8 {
            *v = if p.kind == 0 {
                1.0
            } else if p.invert {
                -idle_lev
            } else {
                idle_lev
            };
        }
    }
    let mut fr = vec![0f32; f.len()];
    if p.kind == 0 {
        let mut ph = 0f64;
        let twist = 10f64.powf(p.twist_db / 20.0);
        for i in 0..f.len() {
            let mark = f[i] > 0.0;
            ph += 2.0 * PI * if mark { p.mark_hz } else { p.space_hz } / fs;
            if ph > PI {
                ph -= 2.0 * PI;
            }
            fr[i] = (p.fm_dev_hz * ph.sin() * if mark { 1.0 } else { twist }) as f32;
        }
    } else {
        let sps = fs / sym_rate;
        let lb = ((0.5 / p.bt * 0.5 * sps).round() as i64).max(1);
        let boxf = |inp: &[f32]| -> Vec<f32> {
            let n = inp.len() as i64;
            let h = lb / 2;
            let at = |j: i64| inp[j.clamp(0, n - 1) as usize] as f64;
            let mut acc: f64 = (-h..lb - h).map(at).sum();
            let mut o = vec![0f32; inp.len()];
            for i in 0..n {
                o[i as usize] = (acc / lb as f64) as f32;
                acc += at(i + lb - h) - at(i - h);
            }
            o
        };
        if !f.is_empty() {
            fr = boxf(&boxf(&f));
        }
        for v in fr.iter_mut() {
            *v *= p.dev_hz as f32;
        }
    }
    let sig = if a.cn0 >= 199.0 {
        0.0
    } else {
        a.amp * (fs * 10f64.powf(-a.cn0 / 10.0) / 2.0).sqrt()
    };
    let mut r = Rng::new(a.seed);
    let mut x = vec![C32::default(); f.len()];
    let mut ph = 0f64;
    for i in 0..f.len() {
        let t = i as f64 / fs;
        ph += 2.0 * PI * (a.offset + a.drift * t + fr[i] as f64) / fs;
        if ph > PI {
            ph -= 2.0 * PI;
        } else if ph < -PI {
            ph += 2.0 * PI;
        }
        let c = if on[i] {
            C32::new((a.amp * ph.cos()) as f32, (a.amp * ph.sin()) as f32)
        } else {
            C32::default()
        };
        x[i] = c + if sig > 0.0 {
            r.cnoise(sig)
        } else {
            C32::default()
        };
    }
    (x, ends)
}

pub fn modbus_traffic(n: usize) -> Vec<Vec<u8>> {
    let mut v = Vec::new();
    for k in 0..n / 2 {
        let a = 1 + (k % 3) as u8;
        v.push(mb_read_req(a, 3, 100 + k as u16, 4));
        v.push(mb_reg_resp(
            a,
            3,
            &[
                (k * 10) as u16,
                1000 + k as u16,
                0x7ABC,
                if k & 1 == 1 { 0xFFFF } else { 7 },
            ],
        ));
    }
    v
}

pub fn generator() -> Box<dyn Generator> {
    let frames = modbus_traffic(6);
    let b: Vec<(Vec<u8>, f64)> = frames.iter().map(|f| (uart_bits(f, 1), 0.05)).collect();
    let (x, _) = render(
        &Phy::afsk(true),
        &Air {
            cn0: 70.0,
            ..Default::default()
        },
        &b,
        0.25,
        0.9,
    );
    Box::new(LoopGen::new(ID, x, 0.0, 1))
}
