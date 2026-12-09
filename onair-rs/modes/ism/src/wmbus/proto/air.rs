// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Air encoding, the channel plan and Wize bodies.

use super::*;

/// Preamble (`pre` pairs of 0 1), sync word, the coded air bytes and a short tail, as chips. `sync` 0 takes the mode's own.
pub fn encode_chips(p: Phy, air: &[u8], pre: usize, sync: u16) -> Vec<u8> {
    let sp = phy_spec(p);
    let sync = if sync == 0 { sp.sync } else { sync };
    let mut c = Vec::with_capacity(2 * pre + 32 + air.len() * 16 + 8);
    for _ in 0..pre {
        c.push(0);
        c.push(1);
    }
    let nrz = |c: &mut Vec<u8>, v: u32, bits: u32| {
        for i in (0..bits).rev() {
            c.push(((v >> i) & 1) as u8);
        }
    };
    nrz(&mut c, sync as u32, 16);
    if p == Phy::C1A {
        nrz(&mut c, 0x54CD, 16); // mode C sends 0x54 then the frame-format byte
    }
    if p == Phy::C1B {
        nrz(&mut c, 0x543D, 16);
    }
    for &b in air {
        match sp.coding {
            Coding::Manchester => {
                for i in (0..8).rev() {
                    let bit = (b >> i) & 1;
                    c.push(bit);
                    c.push(bit ^ 1);
                }
            }
            Coding::ThreeOfSix => {
                nrz(&mut c, encode36(b >> 4) as u32, 6);
                nrz(&mut c, encode36(b & 15) as u32, 6);
            }
            Coding::Nrz => nrz(&mut c, b as u32, 8),
        }
    }
    for _ in 0..4 {
        c.push(0);
        c.push(1);
    }
    c
}

#[derive(Clone, Debug)]
pub struct ChannelDef {
    pub freq_hz: f64,
    /// 100 / 32.8 kchip/s channels (400 kHz working rate) against the narrow ones (48 kHz).
    pub wide: bool,
    pub fs_out: f64,
    pub lpf_hz: f64,
    pub phys: Vec<Phy>,
}

/// The channels that fit in `rate` around `centre` (169 MHz plan below 300 MHz, else 868 MHz).
pub fn channel_plan(centre: f64, rate: f64) -> Vec<ChannelDef> {
    let mut all = Vec::new();
    let ch = |freq_hz, wide, fs_out, lpf_hz, phys: &[Phy]| ChannelDef {
        freq_hz,
        wide,
        fs_out,
        lpf_hz,
        phys: phys.to_vec(),
    };
    let centre = if centre > 0.0 { centre } else { 868.625e6 };
    if centre < 300e6 {
        for i in 0..6 {
            all.push(ch(
                169.40625e6 + 12.5e3 * i as f64,
                false,
                48e3,
                5500.0,
                &[Phy::N1, Phy::N24],
            ));
        }
    } else {
        // 84 kHz channel filter: +-50 kHz deviation and a 17 kHz (20 ppm) carrier error still pass
        all.push(ch(868.300e6, true, 400e3, 84e3, &[Phy::S1]));
        all.push(ch(868.950e6, true, 400e3, 84e3, &[Phy::T1, Phy::C1A]));
        for f in [868.030e6, 868.090e6, 868.150e6] {
            all.push(ch(f, false, 48e3, 20e3, &[Phy::R2]));
        }
    }
    all.into_iter()
        .filter(|c| (c.freq_hz - centre).abs() + if c.wide { 150e3 } else { 12e3 } <= 0.46 * rate)
        .collect()
}

/// A Wize DATA message body (C, M, A, CI 0x20, the PRES-EXCHANGE header, L7 and the trailer).
#[allow(clippy::too_many_arguments)]
pub fn wize_body(
    mfr: u16,
    id4: [u8; 4],
    version: u8,
    typ: u8,
    c: u8,
    key_sel: u8,
    netw_id: u8,
    cpt: u16,
    app: u8,
    l7: &[u8],
    hash_kenc: u32,
    tstamp: u16,
    hash_kmac: u16,
) -> Vec<u8> {
    let mut b = vec![
        c,
        mfr as u8,
        (mfr >> 8) as u8,
        id4[0],
        id4[1],
        id4[2],
        id4[3],
        version,
        typ,
        0x20,
        (1 << 5) | (key_sel & 15),
        netw_id,
        (cpt >> 8) as u8,
        cpt as u8,
        app,
    ];
    b.extend_from_slice(l7);
    b.extend_from_slice(&hash_kenc.to_be_bytes());
    b.extend_from_slice(&tstamp.to_be_bytes());
    b.extend_from_slice(&hash_kmac.to_be_bytes());
    b
}
