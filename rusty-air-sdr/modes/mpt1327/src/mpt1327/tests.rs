// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::decoder::Decoder;
use super::proto::*;
use super::signal::{MptGen, RATE, SYS, sample_messages};
use super::*;
use crate::testutil::{field_of, run};
use rusty_air_sdr_core::{Complex32, RxOutput};

#[test]
fn check_code() {
    let mut rng = crate::common::Rng::new(1);
    for _ in 0..100 {
        let info = rng.next_u64() & 0xFFFF_FFFF_FFFF;
        let cw = encode(info);
        assert!(valid(cw) && cw >> 16 == info);
        for b in 0..64 {
            assert!(!valid(cw ^ (1 << b)));
            let mut c = cw ^ (1 << b);
            assert!(correct(&mut c) && c == cw);
            for b2 in b + 1..64 {
                assert!(!valid(cw ^ (1 << b) ^ (1 << b2)));
            }
        }
    }
    for sys in [0, 1, 100, 12345, 20001, 32767] {
        let c = make_ccsc(sys);
        assert!(valid(c));
        assert_eq!(decode_ccsc(c), Some(sys as i32));
        assert_eq!(field(c, 33, 16), 0xAAAA);
        // Appendix 3 of the standard gives the same CCS
        let mut info = (0xAAAAu64 << 32) | (0xC4D4u64 << 16) | (u64::from(sys) << 1);
        let mut chk = check_bits(info);
        if chk & 1 == 0 {
            info |= 1;
            chk = check_bits(info);
        }
        let ccs = (((info & 1) as u32) << 15) | ((u32::from(chk) >> 1) ^ 1);
        assert_eq!(field(c, 17, 16), ccs);
    }
}

#[test]
fn address_fields() {
    let m = decode_address(make_gtc(5, 1234, 1, 17, 2003, 2)).unwrap();
    assert_eq!(
        (m.kind.as_str(), m.called, m.channel, m.caller.ident),
        ("GTC", Address::new(5, 1234), 17, 2003)
    );
    assert_eq!(
        decode_address(make_aloha(127, 8191, 3, 15, 7, 31, 15))
            .unwrap()
            .kind,
        "ALHE"
    );
    let m = decode_address(make_ack(9, 33, 6, 77, 1, 3)).unwrap();
    assert_eq!((m.kind.as_str(), m.caller.ident), ("ACKT", 77));
    assert_eq!(decode_address(make_ahy(9, 100, 7, 5)).unwrap().kind, "AHYC");
    let m = decode_address(make_bcast_channel(0, 20001, 513, 0)).unwrap();
    assert_eq!((m.kind.as_str(), m.sys, m.channel), ("BCAST", 20001, 513));
    let m = decode_address(make_bcast_channel(4, 777, 40, 5)).unwrap();
    assert!(m.detail.contains("site 5"), "{}", m.detail);
    assert!(decode_address(make_data(0x123_4567_89AB)).is_none());
    assert_eq!(Address::new(5, 1234).text(), "5/1234");
    assert_eq!(Address::new(-1, 7).text(), "ident 7");
    assert_eq!(Address::default().text(), "-");
    assert_eq!(Address::new(1, 8191).text(), "ALLI");
}

/// FFSK audio at 24 kHz for the bits (bit 1 = 1200 Hz).
fn ffsk(bits: &[u8], invert: bool) -> Vec<f32> {
    let mut out = Vec::new();
    let mut ph = 0f64;
    for &b in bits {
        let f = if (b == 1) != invert { 1200.0 } else { 1800.0 };
        for _ in 0..20 {
            out.push(0.5 * ph.sin() as f32);
            ph += 2.0 * std::f64::consts::PI * f / 24_000.0;
        }
    }
    out
}

fn decode_audio(a: &[f32]) -> (Vec<u64>, Decoder) {
    let mut d = Decoder::new();
    for &x in a {
        d.push(x);
    }
    (d.take_events().iter().map(|e| e.msg.cw).collect(), d)
}

#[test]
fn decoder_on_audio() {
    let msgs = sample_messages();
    let bits = control_channel_bits(SYS, &msgs, 16);
    for inv in [false, true] {
        let mut a = vec![0f32; 2400];
        a.extend(ffsk(&bits, inv));
        a.extend(vec![0f32; 2400]);
        let (got, d) = decode_audio(&a);
        assert_eq!(got, msgs, "inv {inv}");
        assert!(d.st.bad <= 1, "bad {}", d.st.bad); // the silence after the final CCSC
        assert_eq!(d.st.sys, Some(SYS as i32));
    }
    // one bit error in a message is repaired, two are rejected
    let mut b = bits.clone();
    b[16 + 16 + 128 + 10] ^= 1;
    let (got, d) = decode_audio(&ffsk(&b, false));
    assert_eq!(got, msgs);
    assert_eq!(d.st.corrected, 1);
    b[16 + 16 + 128 + 20] ^= 1;
    let (got, _) = decode_audio(&ffsk(&b, false));
    assert_eq!(got.len(), msgs.len() - 1);
}

#[test]
fn tolerant_framing() {
    let msgs = sample_messages();
    let mut b = control_channel_bits(SYS, &msgs, 16);
    // a foreign sync word (French networks)
    let alt = 0x35A9u16;
    let mut i = 0;
    while i + 16 <= b.len() {
        let w = b[i..i + 16]
            .iter()
            .fold(0u16, |w, &x| (w << 1) | u16::from(x));
        if w == SYNC {
            for k in 0..16 {
                b[i + k] = ((alt >> (15 - k)) & 1) as u8;
            }
            i += 16;
        } else {
            i += 1;
        }
    }
    let a = ffsk(&b, false);
    let mut d = Decoder::new();
    d.set_mode(decoder::SyncMode::Standard);
    a.iter().for_each(|&x| d.push(x));
    assert!(d.take_events().is_empty());
    d.set_mode(decoder::SyncMode::Tolerant);
    d.reset();
    a.iter().for_each(|&x| d.push(x));
    assert!(d.take_events().len() >= msgs.len() - 1);
}

fn check(dec: &[rusty_air_sdr_core::Decode], loops: usize) {
    let s: Vec<&str> = dec.iter().map(|d| d.summary.as_str()).collect();
    let gtc = dec
        .iter()
        .filter(|d| {
            field_of(d, "type") == "GTC"
                && field_of(d, "called") == "5/1234"
                && field_of(d, "caller") == "ident 2003"
                && field_of(d, "channel") == "17"
        })
        .count();
    assert!(gtc >= loops, "{gtc} GTC: {s:#?}");
    assert!(
        dec.iter().any(|d| field_of(d, "type") == "BCAST"
            && field_of(d, "sys") == "20001"
            && field_of(d, "channel") == "3"),
        "{s:#?}"
    );
    assert!(
        dec.iter()
            .any(|d| field_of(d, "type") == "ACKX" && field_of(d, "called") == "ALLI"),
        "{s:#?}"
    );
    // nothing that was not sent
    let sent: Vec<String> = sample_messages()
        .iter()
        .map(|c| format!("{c:016X}"))
        .collect();
    for d in dec {
        assert!(sent.iter().any(|c| c == field_of(d, "codeword")), "{s:#?}");
    }
}

/// One loop of the test signal is about 0.3 + 1.0 s; 6 s gives 4 whole loops.
const SECS: f64 = 6.0;

#[test]
fn generator_through_receiver() {
    for (snr, cfo, ppm) in [
        (30.0, 0.0, 0.0),
        (8.0, 800.0, 0.0),
        (12.0, -900.0, 150.0),
        (14.0, 300.0, -150.0),
    ] {
        let mut g = MptGen::new(ID, snr, cfo, ppm);
        let mut r = rx::MptRx::new();
        let d = run(&mut g, &mut r, RATE, SECS, 4096);
        check(&d, 4);
        assert!(r.status().locked && r.status().text.contains("20001"));
    }
}

#[test]
fn channel_plan_gives_frequency() {
    let mut g = MptGen::new(ID, 30.0, 0.0, 0.0);
    let mut r = rx::MptRx::new();
    r.set_tuning(170.0e6, 0.0);
    r.set_param("control_channel", "3").unwrap();
    r.set_param("spacing_hz", "12500").unwrap();
    let d = run(&mut g, &mut r, RATE, 2.0, 4096);
    assert!(
        d.iter()
            .any(|d| field_of(d, "channel") == "17" && field_of(d, "freq_hz") == "170175000")
    );
    assert!(r.set_param("sync", "bogus").is_err());
    assert!(r.set_param("nope", "1").is_err());
}

#[test]
fn block_sizes_agree() {
    let mut res = Vec::new();
    for b in [1, 37, 4096] {
        let mut g = MptGen::new(ID, 15.0, 400.0, 0.0);
        let mut r = rx::MptRx::new();
        let d: Vec<String> = run(&mut g, &mut r, RATE, 3.0, b)
            .into_iter()
            .map(|d| d.summary)
            .collect();
        res.push(d);
    }
    assert!(!res[0].is_empty());
    assert_eq!(res[0], res[1]);
    assert_eq!(res[0], res[2]);
}

#[test]
fn junk_does_not_panic() {
    let mut r = rx::MptRx::new();
    let mut out = RxOutput::default();
    r.process(&[], &mut out);
    let mut rng = crate::common::Rng::new(3);
    let v: Vec<Complex32> = (0..240_000)
        .map(|_| Complex32::new(rng.gauss(), rng.gauss()))
        .collect();
    r.process(&v, &mut out);
    assert!(out.decodes.is_empty());
    r.process(&[Complex32::new(f32::NAN, f32::INFINITY); 500], &mut out);
    r.process(&[Complex32::new(1e30, -1e30); 500], &mut out);
    r.process(&[Complex32::new(0.0, 0.0); 5000], &mut out);
    let _ = r.status();
    r.reset();
}
