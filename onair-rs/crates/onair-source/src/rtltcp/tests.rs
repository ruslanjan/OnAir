// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn greeting_and_commands() {
    let mut h = b"RTL0".to_vec();
    h.extend(5u32.to_be_bytes());
    h.extend(29u32.to_be_bytes());
    let g = Greeting::parse(&h).unwrap();
    assert_eq!(g.magic, "RTL0");
    assert_eq!(g.tuner_name(), "R820T");
    assert_eq!(g.gain_count, 29);
    assert!(Greeting::parse(&h[..11]).is_none());
    assert!(Greeting::parse(b"\0\0\0\0\0\0\0\0\0\0\0\0").is_none());
    assert_eq!(
        command_bytes(cmd::FREQ, 100_000_000),
        [1, 0x05, 0xF5, 0xE1, 0x00]
    );
    assert!((U8_LUT[0] + 0.9953).abs() < 1e-3);
    assert!((U8_LUT[255] - 0.9969).abs() < 1e-3);
    assert_eq!(freq_u32(-5.0), 0);
    assert_eq!(freq_u32(1e12), u32::MAX);
    assert_eq!(freq_u32(f64::NAN), 0);
    assert_eq!(gain_tenths(49.6), 496);
}
