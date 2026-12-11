// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the nRF24 / ESP32 radio window (no board: nothing is sent).

use super::esp32::{Esp32Panel, RADIOS, Saved, parse_hex, tx_result_text};
use super::tests::draw;
use crate::panels::Panel;
use rusty_air_sdr_core::Station;

#[test]
fn hex_and_settings() {
    assert_eq!(parse_hex("E7 e7:01"), Some(vec![0xE7, 0xE7, 0x01]));
    assert_eq!(parse_hex(""), Some(vec![]));
    assert_eq!(parse_hex("E"), None);
    assert_eq!(parse_hex("zz"), None);
    let mut s = Saved::default();
    let p = s.nrf().unwrap();
    assert_eq!((p.addr_width, p.address, p.channel), (5, [0xE7; 5], 2));
    s.nrf_addr = "C2C2C2".into();
    s.nrf_channel = 200;
    let p = s.nrf().unwrap();
    assert_eq!((p.addr_width, &p.address[..3], p.channel), (3, &[0xC2; 3][..], 125));
    s.nrf_addr = "C2".into();
    assert!(s.nrf().is_none());
    assert_eq!(tx_result_text(Some(1)), "no acknowledge");
}

#[test]
fn window_draws_each_radio_without_a_board() {
    let mut p = Esp32Panel::new();
    p.load(r#"{"baud": 921600}"#);
    assert_eq!(p.s.baud, 921_600);
    for (id, _) in RADIOS {
        p.s.radio = id;
        draw(&mut p, &Station::default());
    }
    assert!(!p.listening && !p.armed);
    assert!(p.save().unwrap().contains("921600"));
}
