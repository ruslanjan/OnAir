// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! P25 phase 1 test signal (after core/src/p25/p25_gen.cpp): whole transmissions as C4FM (raised cosine frequency pulses,
//! 600 Hz per level) with silence between them. A control channel stretch (network, RFSS, adjacent site, channel
//! identifier and grant TSBKs), a clear group call, an encrypted group call, a data packet header and an emergency unit to
//! unit call. The voice code words are random bits (no IMBE encoder).

use crate::common::{Fsk4Mod, Rng, rc_taps};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use rusty_air_sdr_p25::golay::{golay18_encode, golay24_encode, hamming10_encode};
use rusty_air_sdr_p25::msg::{
    Crypto, HDU, LC_GROUP, LC_TERM, LC_UNIT, LDU1, LDU2, Lc, PDU, TDU, TDULC, TSBK, Tsbk,
    es_hexbits, hdu_hexbits, lc_hexbits, tsbk_bits,
};
use rusty_air_sdr_p25::{nid, rs, trellis};

/// The frame sync as levels.
pub const SYNC: [i8; 24] = [
    3, 3, 3, 3, 3, -3, 3, 3, -3, -3, 3, 3, -3, -3, -3, -3, 3, -3, 3, -3, -3, -3, -3, -3,
];
pub const NAC: i32 = 0x293;
pub const WACN: u64 = 0xBEE00;
pub const SYSID: u64 = 0x3A1;
pub const RFSS: u64 = 1;
pub const SITE: u64 = 2;
pub const ADJ_SITE: u64 = 3;
pub const CTRL_CH: u64 = 0x1064;
pub const ADJ_CH: u64 = 0x1070;
pub const GRANT_CH: u64 = 0x1072;
pub const IDEN_BASE_HZ: u64 = 851_006_250;
pub const CALL1: (i32, i32) = (1_234_567, 1201);
pub const CALL2: (i32, i32, i32, i32) = (7_654_321, 1300, 0x84, 0x1234);
pub const CALL3: (i32, i32) = (2002, 2003);
pub const LLID: u64 = 2002;

pub fn dibit_sym(d: u8) -> i8 {
    [1, 3, -1, -3][(d & 3) as usize]
}

/// Options of the generator.
#[derive(Clone, Debug)]
pub struct GenOptions {
    pub amp: f32,
    pub ppm: f64,
    pub offset_hz: f64,
    pub seed: u64,
}

impl Default for GenOptions {
    fn default() -> Self {
        GenOptions {
            amp: 0.5,
            ppm: 0.0,
            offset_hz: 0.0,
            seed: 3,
        }
    }
}

pub struct P25Gen {
    modu: Fsk4Mod,
    rng: Rng,
    step: usize,
    /// Only the control channel (TSBK frames back to back, no calls and no gaps), as a P25 trunked system's control
    /// carrier.
    control_only: bool,
}

fn val_bits(v: u64, n: usize, b: &mut Vec<u8>) {
    for i in (0..n).rev() {
        b.push(((v >> i) & 1) as u8);
    }
}

fn to_dibits(b: &[u8]) -> Vec<u8> {
    b.chunks(2)
        .map(|c| (c[0] << 1) | c.get(1).copied().unwrap_or(0))
        .collect()
}

/// Sync, NID and payload dibits with the status symbols put in, padded with nulls to `len` raw dibits (0: the next multiple of 36).
fn frame(nac: i32, duid: i32, payload: &[u8], len: usize, status: u8) -> Vec<Option<i8>> {
    let mut d: Vec<u8> = SYNC
        .iter()
        .map(|&s| match s {
            3 => 1,
            _ => 3,
        })
        .collect();
    let mut nb = [0u8; 64];
    nid::encode(nac, duid, &mut nb);
    d.extend(to_dibits(&nb));
    d.extend_from_slice(payload);
    let mut out = Vec::new();
    let mut p = 0usize;
    for &v in &d {
        if p % 36 == 35 {
            out.push(Some(dibit_sym(status)));
            p += 1;
        }
        out.push(Some(dibit_sym(v)));
        p += 1;
    }
    let len = if len == 0 { p.div_ceil(36) * 36 } else { len };
    while p < len {
        out.push(Some(dibit_sym(if p % 36 == 35 { status } else { 0 })));
        p += 1;
    }
    out
}

/// 24 hexbits (k data and the Reed-Solomon parity) as Hamming (10,6) words: 120 dibits.
fn ldu_hex(data: &[u8], k: usize) -> Vec<u8> {
    let mut s = [0u8; 24];
    s[..k].copy_from_slice(&data[..k]);
    rs::encode(&mut s, 24, k);
    let mut b = Vec::new();
    for &h in &s {
        val_bits(u64::from(hamming10_encode(i32::from(h))), 10, &mut b);
    }
    to_dibits(&b)
}

impl P25Gen {
    pub fn new(opt: GenOptions) -> P25Gen {
        let mut modu = Fsk4Mod::new(rc_taps(10, 4, 0.2), 600.0, opt.amp);
        modu.set_errors(opt.ppm, opt.offset_hz);
        P25Gen {
            modu,
            rng: Rng::new(opt.seed),
            step: 0,
            control_only: false,
        }
    }

    /// A P25 control channel: TSBK frames back to back, no calls and no gaps.
    pub fn control_channel(opt: GenOptions) -> P25Gen {
        P25Gen {
            control_only: true,
            ..P25Gen::new(opt)
        }
    }

    fn silence(&mut self, sec: f64) {
        let n = (sec * 4800.0) as usize;
        self.modu.push(&vec![None; n]);
    }

    fn ldu(&mut self, duid: i32, hex: &[u8]) -> Vec<Option<i8>> {
        let mut p = Vec::new();
        let vc = |p: &mut Vec<u8>, rng: &mut Rng| {
            for _ in 0..72 {
                p.push((rng.bit() << 1) | rng.bit());
            }
        };
        vc(&mut p, &mut self.rng);
        vc(&mut p, &mut self.rng);
        for i in 0..6 {
            p.extend_from_slice(&hex[20 * i..20 * (i + 1)]);
            vc(&mut p, &mut self.rng);
        }
        p.extend(std::iter::repeat_n(0u8, 16));
        vc(&mut p, &mut self.rng);
        frame(NAC, duid, &p, 864, 1)
    }

    fn tsbks(ts: &[(i32, u64)]) -> Vec<Option<i8>> {
        let mut p = Vec::new();
        for (i, &(op, args)) in ts.iter().enumerate() {
            let t = Tsbk {
                last: i + 1 == ts.len(),
                opcode: op,
                args,
                ..Tsbk::default()
            };
            let mut b = [0u8; 96];
            tsbk_bits(&t, &mut b);
            let mut d = [0u8; 98];
            trellis::encode(&b, &mut d);
            p.extend_from_slice(&d);
        }
        frame(NAC, TSBK, &p, 0, 3)
    }

    fn control(&mut self) {
        let id_up = (1u64 << 60) | (100 << 51) | (180 << 42) | (100 << 32) | (IDEN_BASE_HZ / 5);
        let net = (WACN << 36) | (SYSID << 24) | (CTRL_CH << 8) | 0x70;
        let rfss = (SYSID << 40) | (RFSS << 32) | (SITE << 24) | (CTRL_CH << 8) | 0x70;
        let adj = (SYSID << 40) | (RFSS << 32) | (ADJ_SITE << 24) | (ADJ_CH << 8) | 0x70;
        let grant = (GRANT_CH << 40) | ((CALL1.1 as u64) << 24) | CALL1.0 as u64;
        for f in 0..12 {
            let s = if f % 2 == 0 {
                Self::tsbks(&[(0x3B, net), (0x3A, rfss), (0x3D, id_up)])
            } else {
                Self::tsbks(&[(0x3C, adj), (0x00, grant)])
            };
            self.modu.push(&s);
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn voice(
        &mut self,
        src: i32,
        dst: i32,
        group: bool,
        alg: i32,
        key: i32,
        emergency: bool,
        ldus: usize,
    ) {
        let mut cr = Crypto {
            alg_id: alg,
            key_id: key,
            tg: if group { dst } else { 0 },
            ..Crypto::default()
        };
        if alg != 0x80 {
            for (i, m) in cr.mi.iter_mut().enumerate() {
                *m = 0x11 * (i as u8 + 1);
            }
        }
        // header
        let mut h = [0u8; 36];
        let mut h20 = [0u8; 20];
        hdu_hexbits(&cr, &mut h20);
        h[..20].copy_from_slice(&h20);
        rs::encode(&mut h, 36, 20);
        let mut b = Vec::new();
        for &x in &h {
            val_bits(u64::from(golay18_encode(i32::from(x))), 18, &mut b);
        }
        let f = frame(NAC, HDU, &to_dibits(&b), 396, 1);
        self.modu.push(&f);
        let lc = Lc {
            lco: if group { LC_GROUP } else { LC_UNIT },
            svc_opts: (if emergency { 0x80 } else { 0 }) | (if alg != 0x80 { 0x40 } else { 0 }) | 4,
            tg: dst,
            dst,
            src,
            ..Lc::default()
        };
        let mut lch = [0u8; 12];
        lc_hexbits(&lc, &mut lch);
        let mut esh = [0u8; 16];
        es_hexbits(&cr, &mut esh);
        let lcd = ldu_hex(&lch, 12);
        let esd = ldu_hex(&esh, 16);
        for _ in 0..ldus {
            let a = self.ldu(LDU1, &lcd);
            self.modu.push(&a);
            let b = self.ldu(LDU2, &esd);
            self.modu.push(&b);
        }
        let t = Lc {
            lco: LC_TERM,
            dst,
            ..Lc::default()
        };
        let mut th = [0u8; 24];
        let mut t12 = [0u8; 12];
        lc_hexbits(&t, &mut t12);
        th[..12].copy_from_slice(&t12);
        rs::encode(&mut th, 24, 12);
        let mut b = Vec::new();
        for i in 0..12 {
            val_bits(
                u64::from(golay24_encode(
                    (i32::from(th[2 * i]) << 6) | i32::from(th[2 * i + 1]),
                )),
                24,
                &mut b,
            );
        }
        let f = frame(NAC, TDULC, &to_dibits(&b), 216, 1);
        self.modu.push(&f);
        let f = frame(NAC, TDU, &[], 72, 1);
        self.modu.push(&f);
    }

    fn data(&mut self) {
        let mut v = Vec::new();
        val_bits(0x15 | 0x20, 8, &mut v);
        val_bits(0xC4, 8, &mut v);
        val_bits(0, 8, &mut v);
        val_bits(LLID, 24, &mut v);
        val_bits(0x80, 8, &mut v);
        val_bits(0, 24, &mut v);
        let mut b = [0u8; 96];
        b[..80].copy_from_slice(&v[..80]);
        let c = trellis::crc_ccitt(&b[..80]);
        for i in 0..16 {
            b[80 + i] = ((c >> (15 - i)) & 1) as u8;
        }
        let mut d = [0u8; 98];
        trellis::encode(&b, &mut d);
        let f = frame(NAC, PDU, &d, 0, 3);
        self.modu.push(&f);
    }

    fn next(&mut self) {
        if self.control_only {
            self.control();
            return;
        }
        let s = self.step % 5;
        self.step += 1;
        match s {
            0 => self.control(),
            1 => self.voice(CALL1.0, CALL1.1, true, 0x80, 0, false, 5),
            2 => self.voice(CALL2.0, CALL2.1, true, CALL2.2, CALL2.3, false, 4),
            3 => self.data(),
            _ => self.voice(CALL3.0, CALL3.1, false, 0x80, 0, true, 3),
        }
        self.silence(0.2);
    }
}

impl Generator for P25Gen {
    fn mode(&self) -> ModeId {
        super::ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let mut done = 0;
        while done < out.len() {
            while self.modu.queued() < 8192 {
                self.next();
            }
            done += self.modu.read(&mut out[done..]);
        }
    }
}
