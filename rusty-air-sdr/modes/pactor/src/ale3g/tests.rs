// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! 3G-ALE: the generator through the receiver.

use super::*;
use crate::testutil::{abuse, feed, lines, samples};

fn signal(snr: f64, cfo: f64, ppm: f64) -> Vec<Complex32> {
    let opt = LoopOpt {
        snr_db: Some(snr),
        cfo_hz: cfo,
        ppm,
        ..default_opt()
    };
    let n = test_burst().len() + (0.6 * FS) as usize;
    samples(&mut Ale3gGen::new(&opt), n)
}

const WANT: [&str; 9] = [
    "LE_Call: group 3 member 17 (address 547) calls member 5 of group 3: analog voice circuit",
    "LE_Handshake: link ",
    "LE_Notification: station group 3 member 5 (address 163): nominal",
    "TM_REQUEST: 547 (member 17, group 3) asks 163 (member 5, group 3) for a traffic link: LDL 64 bytes, priority routine",
    "TM_CONFIRM: 163 (member 5, group 3) confirms to 547 (member 17, group 3): LDL 64 bytes",
    "LDL_DATA: 64-byte packet, only packet of the datagram, 64 bytes: \"ONAIR HF UTILITY TEST SIGNAL 12345 THE QUICK BROWN FOX JUMPS OVE\"",
    "LDL_ACK: bits 11: ACK, datagram complete",
    "TM_TERM: 163 (member 5, group 3) to 547 (member 17, group 3): link terminated, abort",
    "",
];

fn check(snr: f64, cfo: f64, ppm: f64) {
    let x = signal(snr, cfo, ppm);
    let mut rx = Ale3gReceiver::new();
    let l = lines(&feed(&mut rx, &x, 4096).decodes);
    let what = format!("{snr} dB {cfo:+} Hz {ppm:+} ppm");
    assert_eq!(l.len(), 8, "{what}: {l:#?}");
    for (got, want) in l.iter().zip(WANT) {
        assert!(got.starts_with(want), "{what}: {got} / {want}");
    }
}

#[test]
fn all_bursts_with_noise_and_offsets() {
    // SNR in 3 kHz
    check(10.0, 0.0, 0.0);
    check(3.0, 35.0, 50.0);
    check(3.0, -60.0, -50.0);
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let x = signal(8.0, 12.0, 0.0);
    let mut want = None;
    for b in [1usize, 37, 4096] {
        let mut rx = Ale3gReceiver::new();
        let l: Vec<String> = feed(&mut rx, &x, b)
            .decodes
            .iter()
            .map(|d| format!("{} {:?}", d.summary, d.fields))
            .collect();
        assert_eq!(l.len(), 8, "block {b}");
        match &want {
            None => want = Some(l),
            Some(w) => assert_eq!(w, &l, "block {b}"),
        }
    }
}

#[test]
fn noise_and_garbage_do_not_panic() {
    abuse(&mut Ale3gReceiver::new(), FS);
    let mut rng = rusty_air_sdr_mode_hfutil::common::Rng::new(6);
    let noise: Vec<Complex32> = (0..(FS * 8.0) as usize)
        .map(|_| Complex32::new(rng.gauss() as f32, rng.gauss() as f32))
        .collect();
    let l = lines(&feed(&mut Ale3gReceiver::new(), &noise, 4096).decodes);
    assert!(l.is_empty(), "{l:?}");
}

#[test]
fn hdl_datagram_over_bw2() {
    let text: Vec<u8> = (0..600).map(|i| b"HDL DATAGRAM TEST "[i % 18]).collect();
    let pk = [
        traffic::hdl_packet(&text[..233], traffic::seq_first(3)),
        traffic::hdl_packet(&text[233..466], traffic::seq_interior(1)),
        traffic::hdl_packet(&text[466..], traffic::seq_last(134)),
    ];
    let mut x = traffic::gen_bw1(traffic::tm_pdu(0, 2, 99, 77, 3), 0.2, 0.2);
    x.extend(traffic::gen_bw2(&pk, 5, 0.2, 0.2));
    let opt = LoopOpt {
        // one forward transmission carries a quarter of the rate 1/4 code: in effect uncoded 8-PSK, which needs
        // a high SNR (the C++ did not combine the transmissions either)
        snr_db: Some(20.0),
        cfo_hz: 20.0,
        ppm: 10.0,
        ..default_opt()
    };
    let n = x.len() + (0.3 * FS) as usize;
    let s = samples(&mut Ale3gGen(LoopGen::new(x, &opt)), n);
    let l = lines(&feed(&mut Ale3gReceiver::new(), &s, 4096).decodes);
    assert_eq!(l.len(), 6, "{l:#?}");
    assert!(
        l[0].starts_with("TM_REQUEST") && l[0].contains("HDL 3 packets"),
        "{}",
        l[0]
    );
    assert!(
        l[1].starts_with("HDL_DATA: packet 1 (forward transmission 5), first packet"),
        "{}",
        l[1]
    );
    assert!(
        l[3].starts_with("HDL_DATA: packet 3") && l[3].contains("134 bytes"),
        "{}",
        l[3]
    );
    assert!(
        l[4].starts_with("datagram: HDL datagram complete, 3 packets, 600 bytes"),
        "{}",
        l[4]
    );
    assert!(l[5].contains("3 packets, 3 with a good CRC"), "{}", l[5]);
}
