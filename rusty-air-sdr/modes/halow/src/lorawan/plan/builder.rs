// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// LoRaWAN regional channel plans (RP002-1.0.x: EU863-870, US902-928, AU915-928, AS923-1..4, EU433) and the MAC layer of a
// PHY payload (TS001 L2 1.0.4 chapters 4 and 5 with the 1.1 additions; DevAddr types of TS002 6.1). Nothing is decrypted and
// no MIC is checked. Port of core/src/lorawan/lorawan_plan.cpp.

use super::*;

// ---------------------------------------------------------------- builders (test signal)

#[derive(Clone, Debug, Default)]
pub struct Build {
    pub mtype: u8,
    pub dev_addr: u32,
    pub adr: bool,
    pub adr_ack_req: bool,
    pub ack: bool,
    pub fpending: bool,
    pub fcnt: u16,
    pub fopts: Vec<u8>,
    pub fport: Option<u8>,
    pub frm: Vec<u8>,
    pub mic: u32,
}

pub fn build(b: &Build) -> Vec<u8> {
    let mut v = vec![(b.mtype & 7) << 5];
    let up = b.mtype == 2 || b.mtype == 4;
    v.extend_from_slice(&b.dev_addr.to_le_bytes());
    let fl = b.fopts.len().min(15);
    v.push(
        (if b.adr { 0x80 } else { 0 })
            | (if up && b.adr_ack_req { 0x40 } else { 0 })
            | (if b.ack { 0x20 } else { 0 })
            | (if !up && b.fpending { 0x10 } else { 0 })
            | fl as u8,
    );
    v.extend_from_slice(&b.fcnt.to_le_bytes());
    v.extend_from_slice(&b.fopts[..fl]);
    if let Some(port) = b.fport {
        v.push(port);
        v.extend_from_slice(&b.frm);
    }
    v.extend_from_slice(&b.mic.to_be_bytes());
    v
}

pub fn build_join_request(join_eui: u64, dev_eui: u64, nonce: u16, mic: u32) -> Vec<u8> {
    let mut v = vec![0u8];
    v.extend_from_slice(&join_eui.to_le_bytes());
    v.extend_from_slice(&dev_eui.to_le_bytes());
    v.extend_from_slice(&nonce.to_le_bytes());
    v.extend_from_slice(&mic.to_be_bytes());
    v
}

pub fn build_join_accept(total: usize, seed: u8) -> Vec<u8> {
    let mut v = vec![0x20u8];
    let mut x = u32::from(seed)
        .wrapping_mul(2_654_435_761)
        .wrapping_add(12345);
    while v.len() < total {
        x = x.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        v.push((x >> 24) as u8);
    }
    v
}

/// Made-up bytes standing for an encrypted payload.
pub fn noise_bytes(n: usize, seed: u32) -> Vec<u8> {
    let mut x = seed.wrapping_mul(2_654_435_761).wrapping_add(1);
    (0..n)
        .map(|_| {
            x = x.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (x >> 24) as u8
        })
        .collect()
}

/// One line of the frame for logs.
pub fn describe(p: &[u8]) -> String {
    let f = parse(p);
    if f.ok {
        format!("{}: {}", MTYPE_NAMES[(f.mtype & 7) as usize], f.summary)
    } else {
        format!("not LoRaWAN ({}): {}", f.why, hex(p))
    }
}
