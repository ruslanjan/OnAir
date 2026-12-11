// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Each frame follows the layout documented in the rtl_433 file (GPL-2.0-or-later, <https://github.com/merbanan/rtl_433>),
// or the other source, named beside its decoder. Port of core/src/ism/ism_gen.cpp.

//! Encoders of the energy and water meters.

use super::*;

/// The pulse train of `Tx::Efergy`.
pub(super) fn enc_efergy(k: i32) -> Train {
    let mut b = [
        0x00,
        0xD2,
        0x04,
        0x50,
        (0x58 + (k % 2)) as u8,
        0x00,
        0x03,
        0,
    ];
    b[7] = b[..7].iter().fold(0u8, |a, &x| a.wrapping_add(x));
    fsk_pwm(&b, 64)
}

/// The pulse train of `Tx::CurrentCost`.
pub(super) fn enc_current_cost(k: i32) -> Train {
    let w0 = 1234 + (k % 2);
    let b = [
        0x07,
        0xA5,
        0x80 | (w0 >> 8) as u8,
        (w0 & 0xff) as u8,
        0,
        0,
        0,
        0,
    ];
    const PAT: [u8; 6] = [0xcc, 0xcc, 0xcc, 0xce, 0x91, 0x5d];
    let mut v = Bitv::new();
    put_bytes(&mut v, &[0xcc]);
    put(&mut v, &PAT, 45);
    mc_pairs(&mut v, &b, 64);
    nrz(&inv(&v), 250.0, true, 500.0)
}

/// The pulse train of `Tx::MbusT`.
pub(super) fn enc_mbus_t(k: i32) -> Train {
    let mut f = [
        0x0F,
        0x44,
        0x2D,
        0x2C,
        0x78,
        0x56,
        0x34,
        0x12,
        0x1B,
        0x16,
        0,
        0,
        0x7A,
        (k & 0xff) as u8,
        0,
        0,
        0,
        0,
        0,
        0,
    ];
    let c = !crc16(&f[..10], 0x3D65, 0);
    f[10] = (c >> 8) as u8;
    f[11] = c as u8;
    let c = !crc16(&f[12..18], 0x3D65, 0);
    f[18] = (c >> 8) as u8;
    f[19] = c as u8;
    let mut v = Bitv::new();
    put_bytes(&mut v, &[0x55, 0x55, 0x55, 0x55, 0x54, 0x3D]);
    put_3of6(&mut v, &f);
    put_str(&mut v, "0101");
    nrz(&v, 10.0, true, 40.0)
}
