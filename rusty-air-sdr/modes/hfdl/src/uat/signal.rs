// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! UAT test signal (C++ `uat_gen.cpp`): downlink payloads (header, state vector, mode status) and uplink frames with
//! FIS-B APDUs built to the DO-282B / DO-358B layout, Reed-Solomon encoded and interleaved, then binary CPFSK at
//! 1.041667 Mbit/s with a modulation index of 0.6 (+-312.5 kHz), Gaussian-smoothed (BT 0.5). Simulated signals only.

use super::demod::*;
use super::rs;
use rusty_air_sdr_core::Complex32;
use std::f64::consts::PI;

const DEV_HZ: f64 = 312_500.0;
const OS: usize = 16;

/// One aircraft as the test signal describes it.
#[derive(Clone, Debug)]
pub struct Aircraft {
    pub address: u32,
    pub qualifier: u8,
    pub callsign: String,
    pub lat: f64,
    pub lon: f64,
    pub alt_ft: i32,
    pub ns_kt: i32,
    pub ew_kt: i32,
    pub vrate_fpm: i32,
    pub nic: u8,
}

fn put_sv(f: &mut [u8], a: &Aircraft) {
    f[0] |= a.qualifier & 7;
    f[1] = (a.address >> 16) as u8;
    f[2] = (a.address >> 8) as u8;
    f[3] = a.address as u8;
    let lat = if a.lat < 0.0 { a.lat + 180.0 } else { a.lat };
    let lon = if a.lon < 0.0 { a.lon + 360.0 } else { a.lon };
    let rl = ((lat * 16_777_216.0 / 360.0).round() as u32) & 0x7F_FFFF;
    let rn = ((lon * 16_777_216.0 / 360.0).round() as u32) & 0xFF_FFFF;
    f[4] = (rl >> 15) as u8;
    f[5] = (rl >> 7) as u8;
    f[6] = ((rl << 1) as u8) | (rn >> 23) as u8;
    f[7] = (rn >> 15) as u8;
    f[8] = (rn >> 7) as u8;
    f[9] = (rn << 1) as u8; // bit 0 clear: barometric altitude
    let ra = (((a.alt_ft + 1000) / 25 + 1).clamp(1, 4095)) as u32;
    f[10] = (ra >> 4) as u8;
    f[11] = ((ra << 4) as u8) | (a.nic & 15);
    let vel = |v: i32| -> u32 {
        let m = (v.unsigned_abs() + 1).min(1023);
        m | if v < 0 { 0x400 } else { 0 }
    };
    let ns = vel(a.ns_kt);
    let ew = vel(a.ew_kt);
    f[12] = ((ns >> 6) & 0x1f) as u8; // subsonic, airborne
    f[13] = (((ns & 0x3f) << 2) | (ew >> 9)) as u8;
    f[14] = (ew >> 1) as u8;
    let vv = {
        let m = ((a.vrate_fpm.unsigned_abs() / 64) + 1).min(511);
        m | if a.vrate_fpm < 0 { 0x200 } else { 0 } | 0x400
    };
    f[15] = (((ew & 1) << 7) | (vv >> 4)) as u8;
    f[16] = ((vv & 15) << 4) as u8 | 0x08; // UTC coupled
}

const BASE40: &[u8; 40] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ  ..";

fn b40(c: u8) -> u16 {
    BASE40
        .iter()
        .position(|&x| x == c.to_ascii_uppercase())
        .unwrap_or(36) as u16
}

/// A basic frame (type 0: header and state vector), 18 bytes.
pub fn basic_payload(a: &Aircraft) -> Vec<u8> {
    let mut f = vec![0u8; SHORT_DATA];
    put_sv(&mut f, a);
    f
}

/// A long frame of type 1 (header, state vector, mode status with the call sign, auxiliary state vector), 34 bytes.
pub fn long_payload(a: &Aircraft) -> Vec<u8> {
    let mut f = vec![0u8; LONG_DATA];
    f[0] = 1 << 3;
    put_sv(&mut f, a);
    let mut cs = [b' '; 8];
    for (i, c) in a.callsign.bytes().take(8).enumerate() {
        cs[i] = c;
    }
    let c: Vec<u16> = cs.iter().map(|&c| b40(c)).collect();
    let w0 = 1600 + c[0] * 40 + c[1]; // emitter category 1 (light)
    let w1 = c[2] * 1600 + c[3] * 40 + c[4];
    let w2 = c[5] * 1600 + c[6] * 40 + c[7];
    f[17..19].copy_from_slice(&w0.to_be_bytes());
    f[19..21].copy_from_slice(&w1.to_be_bytes());
    f[21..23].copy_from_slice(&w2.to_be_bytes());
    f[23] = (2 << 2) | 3; // version 2, SIL 3
    f[24] = 17 << 2;
    f[25] = (9 << 4) | (1 << 1) | 1;
    f[26] = 0x80 | 0x40 | 0x08 | 0x02; // CDTI, ACAS, ATC, call sign
    let ra = (((a.alt_ft + 150 + 1000) / 25 + 1).clamp(1, 4095)) as u32;
    f[29] = (ra >> 4) as u8;
    f[30] = (ra << 4) as u8;
    f
}

/// The 30 or 48 byte codeword of a downlink payload (18 or 34 bytes).
pub fn downlink_codeword(payload: &[u8]) -> Vec<u8> {
    let (code, n) = if payload.len() <= SHORT_DATA {
        (&*rs::SHORT, SHORT_BYTES)
    } else {
        (&*rs::LONG, LONG_BYTES)
    };
    let mut cw = vec![0u8; n];
    let k = n - code.nroots;
    cw[..k.min(payload.len())].copy_from_slice(&payload[..k.min(payload.len())]);
    code.encode(&mut cw);
    cw
}

/// One FIS-B APDU information frame (DO-358B): flags none, time option 0 (hours and minutes).
pub fn fisb_info_frame(product: u16, hours: u8, minutes: u8, payload: &[u8]) -> Vec<u8> {
    let len = 4 + payload.len();
    let mut f = vec![(len >> 1) as u8, ((len & 1) << 7) as u8];
    f.push(((product >> 6) & 0x1f) as u8);
    f.push(((product & 0x3f) << 2) as u8);
    f.push(((hours & 31) << 2) | ((minutes >> 4) & 3));
    f.push((minutes & 15) << 4);
    f.extend_from_slice(payload);
    f
}

/// A 432 byte uplink frame from a ground station at `lat` `lon` in `slot`, with the information frames (cut at 424 bytes).
pub fn uplink_payload(lat: f64, lon: f64, slot: u8, tisb_site: u8, info: &[Vec<u8>]) -> Vec<u8> {
    let mut f = vec![0u8; UPLINK_DATA];
    let la = if lat < 0.0 { lat + 180.0 } else { lat };
    let lo = if lon < 0.0 { lon + 360.0 } else { lon };
    let rl = ((la * 16_777_216.0 / 360.0).round() as u32) & 0x7F_FFFF;
    let rn = ((lo * 16_777_216.0 / 360.0).round() as u32) & 0xFF_FFFF;
    f[0] = (rl >> 15) as u8;
    f[1] = (rl >> 7) as u8;
    f[2] = ((rl << 1) as u8) | (rn >> 23) as u8;
    f[3] = (rn >> 15) as u8;
    f[4] = (rn >> 7) as u8;
    f[5] = ((rn << 1) as u8) | 1;
    f[6] = 0x80 | 0x20 | (slot & 0x1f);
    f[7] = tisb_site << 4;
    let mut p = 8;
    for i in info {
        let n = i.len().min(UPLINK_DATA - p);
        f[p..p + n].copy_from_slice(&i[..n]);
        p += n;
    }
    f
}

/// The interleaved 552 byte codeword of an uplink frame.
pub fn uplink_codeword(payload: &[u8]) -> Vec<u8> {
    let mut out = vec![0u8; UPLINK_BYTES];
    for b in 0..BLOCKS {
        let mut blk = [0u8; BLOCK_BYTES];
        for i in 0..BLOCK_DATA {
            blk[i] = payload.get(b * BLOCK_DATA + i).copied().unwrap_or(0);
        }
        rs::UPLINK.encode(&mut blk);
        for i in 0..BLOCK_BYTES {
            out[i * BLOCKS + b] = blk[i];
        }
    }
    out
}

/// CPFSK of the sync word and the codeword at `fs`, a carrier offset `cfo` and amplitude `amp`; `ppm` stretches time.
pub fn modulate(
    codeword: &[u8],
    uplink: bool,
    fs: f64,
    cfo: f64,
    amp: f32,
    ppm: f64,
) -> Vec<Complex32> {
    let sync = if uplink { UPLINK_SYNC } else { ADSB_SYNC };
    let mut bits: Vec<u8> = (0..SYNC_BITS)
        .map(|i| ((sync >> (35 - i)) & 1) as u8)
        .collect();
    for &c in codeword {
        for b in (0..8).rev() {
            bits.push((c >> b) & 1);
        }
    }
    // Gaussian frequency pulse, BT 0.5, over 3 bits
    let sig = 2f64.ln().sqrt() / (2.0 * PI * 0.5);
    let mut g: Vec<f64> = (0..=3 * OS)
        .map(|k| {
            let t = (k as f64 - 1.5 * OS as f64) / OS as f64;
            (-t * t / (2.0 * sig * sig)).exp()
        })
        .collect();
    let gs: f64 = g.iter().sum();
    g.iter_mut().for_each(|v| *v /= gs);
    let nb = bits.len();
    let nf = (nb + 4) * OS;
    let mut nrz = vec![0f64; nf];
    for (b, &v) in bits.iter().enumerate() {
        for k in 0..OS {
            nrz[(b + 2) * OS + k] = if v != 0 { 1.0 } else { -1.0 };
        }
    }
    let step = 2.0 * PI * DEV_HZ / (BIT_RATE * OS as f64);
    let mut ph = vec![0f64; nf + 1];
    let half = (1.5 * OS as f64) as i64;
    for k in 0..nf {
        let mut f = 0.0;
        for (j, &gj) in g.iter().enumerate() {
            let q = k as i64 + j as i64 - half;
            if q >= 0 && (q as usize) < nf {
                f += gj * nrz[q as usize];
            }
        }
        ph[k + 1] = ph[k] + step * f;
    }
    let br = BIT_RATE * (1.0 + ppm * 1e-6);
    let t0 = 2.0 / br;
    let dur = (nb + 2) as f64 / br;
    let ns = (dur * fs).ceil() as usize;
    let w = 2.0 * PI * cfo / fs;
    (0..ns)
        .map(|i| {
            let pos = (i as f64 / fs + t0) * br * OS as f64;
            let k = (pos as usize).min(nf - 1);
            let fr = pos - k as f64;
            let a = ph[k] * (1.0 - fr) + ph[(k + 1).min(nf)] * fr + w * i as f64;
            Complex32::new((amp as f64 * a.cos()) as f32, (amp as f64 * a.sin()) as f32)
        })
        .collect()
}

/// One transmission of a scene.
#[derive(Clone, Debug)]
pub struct Tx {
    pub time_sec: f64,
    pub uplink: bool,
    /// Data bytes (18, 34 or 432).
    pub payload: Vec<u8>,
    pub cfo: f64,
    pub amp: f32,
}

/// The transmissions added up over `dur` seconds at `fs`.
pub fn scene(fs: f64, dur: f64, txs: &[Tx], ppm: f64) -> Vec<Complex32> {
    let n = (dur * fs) as usize;
    let mut out = vec![Complex32::default(); n];
    for t in txs {
        let cw = if t.uplink {
            uplink_codeword(&t.payload)
        } else {
            downlink_codeword(&t.payload)
        };
        let b = modulate(&cw, t.uplink, fs, t.cfo, t.amp, ppm);
        let s0 = (t.time_sec * fs) as usize;
        for (i, v) in b.iter().enumerate() {
            if s0 + i < n {
                out[s0 + i] += *v;
            }
        }
    }
    out
}

/// The aircraft of the demonstration scene.
pub fn demo_aircraft() -> Vec<Aircraft> {
    vec![
        Aircraft {
            address: 0xA1B2C3,
            qualifier: 0,
            callsign: "N123AB".into(),
            lat: 39.8561,
            lon: -104.6737,
            alt_ft: 8500,
            ns_kt: 80,
            ew_kt: -60,
            vrate_fpm: 640,
            nic: 8,
        },
        Aircraft {
            address: 0xADF00D,
            qualifier: 0,
            callsign: "UAL42".into(),
            lat: 40.1,
            lon: -105.0,
            alt_ft: 17000,
            ns_kt: -200,
            ew_kt: 150,
            vrate_fpm: -1280,
            nic: 9,
        },
        Aircraft {
            address: 0x123456,
            qualifier: 2,
            callsign: String::new(),
            lat: 39.5,
            lon: -104.2,
            alt_ft: 3500,
            ns_kt: 0,
            ew_kt: 100,
            vrate_fpm: 0,
            nic: 6,
        },
    ]
}

pub const DEMO_METAR: &str = "METAR KDEN 081753Z 36010KT 10SM FEW080 M02/M12 A3012";

/// A NEXRAD block for the demonstration uplink.
pub fn demo_nexrad() -> super::fisb::NexradBlock {
    let mut b = super::fisb::NexradBlock {
        product: 63,
        block: 450 * 600 + 319,
        lat_north: 0.0,
        lon_west: 0.0,
        lat_size: 0.0,
        lon_size: 0.0,
        bins: [0; 128],
    };
    for i in 40..70 {
        b.bins[i] = (i % 5) as u8 + 2;
    }
    b
}

/// The uplink of the demonstration scene: a METAR and a NEXRAD block.
pub fn demo_uplink() -> Vec<u8> {
    let nx = super::fisb::nexrad_encode_rle(&demo_nexrad(), 0, false);
    uplink_payload(
        39.86,
        -104.67,
        7,
        3,
        &[
            fisb_info_frame(0, 17, 53, DEMO_METAR.as_bytes()),
            fisb_info_frame(63, 17, 50, &nx),
        ],
    )
}

/// The demonstration scene: each aircraft sends a long and a basic frame, then the ground station an uplink.
pub fn demo_scene(fs: f64) -> Vec<Complex32> {
    let mut txs = Vec::new();
    let mut t = 0.01;
    for (i, a) in demo_aircraft().iter().enumerate() {
        let amp = 0.3 / (1 + i) as f32;
        let cfo = (i as f64 - 1.0) * 1200.0;
        txs.push(Tx {
            time_sec: t,
            uplink: false,
            payload: long_payload(a),
            cfo,
            amp,
        });
        t += 0.01;
        txs.push(Tx {
            time_sec: t,
            uplink: false,
            payload: basic_payload(a),
            cfo,
            amp,
        });
        t += 0.01;
    }
    txs.push(Tx {
        time_sec: t,
        uplink: true,
        payload: demo_uplink(),
        cfo: 500.0,
        amp: 0.3,
    });
    scene(fs, t + 0.02, &txs, 0.0)
}
